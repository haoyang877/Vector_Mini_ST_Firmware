#include "app_hardware_check.h"
#include "board_config.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_system.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 单文件并行采集硬件自检：静态 8 项在单一 100ms 窗口同步采样，保留相电阻与正反转双传感器验证。 */
#define HW_STATIC_SAMPLES (FOC_FREQ / 10U)
#define HW_ROTOR_COUNTS 2097152
#define HW_TWO_PI_F 6.28318530718f

enum
{
    STAGE_IDLE,
    STAGE_STATIC,
    STAGE_ARMED,
    STAGE_DRIVING,
    STAGE_DONE,
    STAGE_ABORTED,
    STAGE_RESISTANCE
};

enum
{
    RESULT_UNTESTED,
    RESULT_PASS,
    RESULT_FAIL,
    RESULT_ABSENT
};

enum
{
    ITEM_IA,
    ITEM_IB,
    ITEM_IC,
    ITEM_IBUS,
    ITEM_VBUS,
    ITEM_NTC,
    ITEM_ROTOR_STATIC,
    ITEM_HALL_STATIC,
    ITEM_ROTOR_DRIVE,
    ITEM_HALL_DRIVE
};

/* 硬件自检默认门限（源自 shared/protocol/hardware_check_limits.h）。 */
#define HW_PHASE_RMS_MAX 10.0f
#define HW_BUS_RMS_MAX 50.0f
#define HW_HALL_RMS_MAX 10.0f
#define HW_BUS_MIN_V 27.0f
#define HW_BUS_MAX_V 29.0f
#define HW_TEMP_MIN_C 0.0f
#define HW_TEMP_MAX_C 60.0f
#define HW_TEMP_MAX_AGE_MS 30U
#define HW_ROTOR_STATIC_MAX 58
#define HW_HALL_RAW_MIN 95U
#define HW_HALL_RAW_MAX 4000U

/* ---------- 1. 静态噪声（锚点方差）与角度单调行程统计 ---------- */
/* 以首样本作零点锚点做 float32 累加，消除大偏置下 sum(x^2) 灾难性消减。 */
static void accumulate_noise(HardwareCheckNoiseWindow *window, float centered_q4, bool first_sample)
{
    if (first_sample)
    {
        window->anchor = centered_q4;
    }
    float delta = centered_q4 - window->anchor;
    window->sum += delta;
    window->squares += delta * delta;
}

static bool
noise_passes(const HardwareCheckNoiseWindow *window, float rms_limit_counts, bool check_bias)
{
    float average = window->sum / (float)HW_STATIC_SAMPLES;
    float rms_counts =
        0.25f * sqrtf(fmaxf(0.0f, window->squares / (float)HW_STATIC_SAMPLES - average * average));
    return rms_counts < rms_limit_counts &&
           (!check_bias ||
            fabsf(0.25f * (window->anchor + average)) < (float)CHECK_DEFAULT_CURRENT_BIAS_COUNTS);
}

static void track_angle(HardwareCheckAngleTrack *track, float angle_turns)
{
    if (!isfinite(angle_turns))
    {
        return;
    }
    if (track->samples != 0U)
    {
        float delta_turns = angle_turns - track->last_turns;
        delta_turns += delta_turns > 0.5f ? -1.0f : (delta_turns < -0.5f ? 1.0f : 0.0f);
        track->travel_turns += delta_turns;
        track->backward_turns =
            fmaxf(track->backward_turns, track->max_turns - track->travel_turns);
        track->forward_turns = fmaxf(track->forward_turns, track->travel_turns - track->min_turns);
        track->min_turns = fminf(track->min_turns, track->travel_turns);
        track->max_turns = fmaxf(track->max_turns, track->travel_turns);
    }
    ++track->samples;
    track->last_turns = angle_turns;
}

static float hall_turns(HardwareCheckState *state, uint16_t sin_counts, uint16_t cos_counts)
{
    LinearHall_Update(&state->hall, (float)sin_counts, (float)cos_counts);
    if (!isfinite(state->hall.val.sin_cal) || !isfinite(state->hall.val.cos_cal) ||
        (state->hall.val.sin_cal == 0.0f && state->hall.val.cos_cal == 0.0f))
    {
        return NAN;
    }
    return state->hall.val.angle_rad * (1.0f / HW_TWO_PI_F);
}

bool AppHardwareCheck_IsCapturing(const AppHardwareCheck *check)
{
    return check != NULL && check->capturing;
}

/* ---------- 2. 20 kHz 快环采样捕获（静态 100 ms 并行窗口 + 动态正反转验证） ---------- */
static void capture_static_tick(HardwareCheckState *state,
                                uint32_t encoder_frame,
                                const uint16_t hall_raw_counts[2],
                                uint32_t epoch,
                                bool powered)
{
    static const BspAdcChannel s_current_channels[4] = {BSP_ADC_PHASE_CURRENT_A,
                                                        BSP_ADC_PHASE_CURRENT_B,
                                                        BSP_ADC_PHASE_CURRENT_C,
                                                        BSP_ADC_BUS_CURRENT};
    if (state->static_done)
    {
        return;
    }
    if (powered || epoch != state->base_epoch)
    {
        state->fast_abort = true;
        return;
    }
    bool first_sample = state->static_samples == 0U;
    for (unsigned channel = 0U; channel < 4U; ++channel)
    {
        accumulate_noise(&state->noise[channel],
                         4.0f * BspAdc_ReadRawChannel(s_current_channels[channel]) - 8192.0f,
                         first_sample);
    }
    if (!BspEncoder_FrameValid(encoder_frame))
    {
        state->rotor_static_fail = true;
    }
    if (encoder_frame != 0U)
    {
        state->seen_frame = true;
    }
    int32_t rotor_angle_counts = (int32_t)(encoder_frame >> 11U);
    if (!first_sample)
    {
        int32_t delta_counts = rotor_angle_counts - state->last_rotor;
        delta_counts += delta_counts > HW_ROTOR_COUNTS / 2
                            ? -HW_ROTOR_COUNTS
                            : (delta_counts < -HW_ROTOR_COUNTS / 2 ? HW_ROTOR_COUNTS : 0);
        state->rotor_travel += delta_counts;
        if (state->rotor_travel < state->rotor_min)
        {
            state->rotor_min = state->rotor_travel;
        }
        if (state->rotor_travel > state->rotor_max)
        {
            state->rotor_max = state->rotor_travel;
        }
    }
    state->last_rotor = rotor_angle_counts;
    if (state->hall_installed)
    {
        for (unsigned axis_index = 0U; axis_index < 2U; ++axis_index)
        {
            accumulate_noise(&state->noise[4U + axis_index],
                             4.0f * ((float)hall_raw_counts[axis_index] - 2048.0f),
                             first_sample);
        }
        if (state->hall_calibrated && state->static_samples % (FOC_FREQ / 1000U) == 0U)
        {
            track_angle(&state->hall_rest,
                        hall_turns(state, hall_raw_counts[0], hall_raw_counts[1]));
        }
    }
    if (++state->static_samples >= HW_STATIC_SAMPLES)
    {
        state->static_done = true;
    }
}

/* 追踪 ARMED -> DRIVING 状态与正反两段开环电流激励，要求双方向采样均达 150 ms 后正常停机。 */
static void capture_drive_tick(AppHardwareCheck *check,
                               uint32_t encoder_frame,
                               const uint16_t hall_raw_counts[2],
                               uint32_t epoch,
                               bool powered)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    bool open_loop_current_active = axis->motor.control_mode == MOTOR_CONTROL_OPEN_CURRENT &&
                                    axis->state_machine.motion_lease_active;
    if (check->report.stage == STAGE_ARMED)
    {
        if (!powered)
        {
            return;
        }
        if (!open_loop_current_active)
        {
            state->fast_abort = true;
            return;
        }
        state->driven_epoch = epoch;
        check->report.stage = STAGE_DRIVING;
        state->stage_ms = BspSystem_TimeMs();
    }
    else if (!powered)
    {
        if (state->leg_samples[0] >= FOC_FREQ * 3U / 20U &&
            state->leg_samples[1] >= FOC_FREQ * 3U / 20U &&
            MotorStateMachine_IsStopped(&axis->state_machine))
        {
            state->drive_done = true;
            return;
        }
        if (axis->state_machine.stop_pending && epoch == state->driven_epoch)
        {
            return;
        }
        state->fast_abort = true;
        return;
    }
    else if (axis->state_machine.stop_pending && epoch == state->driven_epoch)
    {
        return;
    }
    else if (!open_loop_current_active || epoch != state->driven_epoch)
    {
        state->fast_abort = true;
        return;
    }

    if (!BspEncoder_FrameValid(encoder_frame))
    {
        check->report.items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        state->fast_abort = true;
        return;
    }
    if (state->hall_installed &&
        (hall_raw_counts[0] < HW_HALL_RAW_MIN || hall_raw_counts[0] > HW_HALL_RAW_MAX ||
         hall_raw_counts[1] < HW_HALL_RAW_MIN || hall_raw_counts[1] > HW_HALL_RAW_MAX))
    {
        check->report.items[ITEM_HALL_DRIVE] = RESULT_FAIL;
        state->fast_abort = true;
        return;
    }
    float frequency_hz = axis->motor.open_loop_frequency_hz;
    int8_t frequency_sign = (int8_t)((frequency_hz > 0.0f) - (frequency_hz < 0.0f));
    if (frequency_sign == 0)
    {
        return;
    }
    if (state->first_sign == 0)
    {
        state->first_sign = frequency_sign;
    }
    else if (frequency_sign != state->first_sign && state->leg == 0U)
    {
        state->leg = 1U;
    }
    else if (state->leg == 1U && frequency_sign == state->first_sign)
    {
        state->fast_abort = true;
        return;
    }
    ++state->leg_samples[state->leg];
    float rotor_turns = (float)(encoder_frame >> 11U) * (1.0f / (float)HW_ROTOR_COUNTS);
    track_angle(&state->legs[state->leg][0],
                axis->configuration.device.encoder.reverse != 0U ? -rotor_turns : rotor_turns);
    if (state->hall_calibrated && state->drive_samples++ % (FOC_FREQ / 1000U) == 0U)
    {
        float hall_position_turns = hall_turns(state, hall_raw_counts[0], hall_raw_counts[1]);
        if (!isfinite(hall_position_turns))
        {
            check->report.items[ITEM_HALL_DRIVE] = RESULT_FAIL;
            state->fast_abort = true;
            return;
        }
        track_angle(&state->legs[state->leg][1], hall_position_turns);
    }
}

void AppHardwareCheck_CaptureFast(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint8_t stage = check->report.stage;
    if (state->fast_abort || state->drive_done)
    {
        return;
    }
    uint32_t encoder_frame = BspEncoder_ReadCompletedFrame();
    float bus_voltage_v = axis->foc.bus_voltage_filtered_v;
    bool supply_ok = bus_voltage_v >= HW_BUS_MIN_V && bus_voltage_v <= HW_BUS_MAX_V;
    if (!supply_ok)
    {
        state->vbus_fail = true;
    }
    uint32_t epoch = axis->state_machine.epoch;
    bool powered = !axis->hardware->power.phases_disabled();
    uint16_t hall_raw_counts[2] = {0U, 0U};
#if BSP_ENABLED_LINEAR_HALL
    if (state->hall_installed)
    {
        uint8_t slot = axis->hall_published_slot;
        hall_raw_counts[0] = axis->hall_samples[slot].sin_counts;
        hall_raw_counts[1] = axis->hall_samples[slot].cos_counts;
    }
#endif
    if (stage == STAGE_STATIC)
    {
        capture_static_tick(state, encoder_frame, hall_raw_counts, epoch, powered);
        return;
    }
    if (!supply_ok || axis->motor.fault_code != MOTOR_FAULT_NONE)
    {
        if (stage == STAGE_DRIVING && !BspEncoder_FrameValid(encoder_frame))
        {
            check->report.items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        }
        state->fast_abort = true;
        return;
    }
    if (stage == STAGE_RESISTANCE)
    {
        return;
    }
    capture_drive_tick(check, encoder_frame, hall_raw_counts, epoch, powered);
}

/* ---------- 3. 前台协议入口（Type 127）与阶段结算 ---------- */

#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

static void stop_owned_epoch(MotorAxis *axis, uint32_t owned_epoch)
{
    if (owned_epoch != 0U && axis->state_machine.epoch == owned_epoch &&
        !MotorStateMachine_IsStopped(&axis->state_machine))
    {
        MotorStateMachine_RequestStop(&axis->state_machine);
    }
}

static void end_check(AppHardwareCheck *check, uint8_t final_stage)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    if (check->report.stage == STAGE_RESISTANCE && final_stage == STAGE_ABORTED &&
        check->resistance.failure == 0U)
    {
        const PhaseResistance *resistance = &axis->calibration.workspace.resistance;
        if (axis->calibration.resistance_epoch == state->resistance_epoch && resistance->done &&
            resistance->report.failure != 0U)
        {
            check->resistance = resistance->report;
        }
        else
        {
            check->resistance.failure = check->report.items[ITEM_VBUS] == RESULT_FAIL ? 7U : 5U;
        }
    }
    check->capturing = false;
    BspSystem_MemoryBarrier();
    axis->state_machine.maintenance_capture = false;
    check->report.stage = final_stage;
    stop_owned_epoch(axis, state->resistance_epoch);
    stop_owned_epoch(axis, state->driven_epoch);
}

void AppHardwareCheck_Init(AppHardwareCheck *check, MotorAxis *axis)
{
    typedef char
        hw_ws_fits[sizeof(HardwareCheckWorkspace) <= sizeof(axis->calibration.storage) ? 1 : -1];
    (void)sizeof(hw_ws_fits);
    check->axis = axis;
    check->state = &((HardwareCheckWorkspace *)(void *)&axis->calibration.storage)->state;
}

static void encode_report(const AppHardwareCheck *check, ProtocolCode code, ProtocolResponse *reply)
{
    Protocol_WriteResult(reply, code, 0U);
    uint8_t *cursor = reply->data + 4U;
    *cursor++ = check->report.stage;
    *cursor++ = check->report.directions;
    memcpy(cursor, check->report.items, 10U);
    cursor += 10U;
    const PhaseResistanceReport *resistance = &check->resistance;
    *cursor++ = resistance->result;
    *cursor++ = resistance->failure;
    *cursor++ = resistance->open_phases;
    *cursor++ = resistance->low_phases;
    *cursor++ = resistance->high_phases;
    *cursor++ = resistance->open_lines;
    memcpy(cursor, resistance->phase_ohm, sizeof(resistance->phase_ohm));
    reply->length = 34U;
}

ProtocolCode AppHardwareCheck_Handle(void *context, uint8_t mode, ProtocolResponse *reply)
{
    AppHardwareCheck *check = context;
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    if (mode == 0U || mode == 4U)
    {
        if (mode == 4U && check->capturing)
        {
            end_check(check, STAGE_ABORTED);
        }
        encode_report(check, PROTOCOL_RESULT_OK, reply);
        return PROTOCOL_RESULT_OK;
    }
    if (mode > 3U)
    {
        return PROTOCOL_RESULT_BAD_FIELD;
    }
    if (check->capturing || axis->state_machine.maintenance_capture ||
        axis->state_machine.calibration_type != MOTOR_CALIBRATION_NONE ||
        !MotorStateMachine_IsStopped(&axis->state_machine) ||
        axis->state_machine.parameters_updating || axis->state_machine.starts_locked)
    {
        return PROTOCOL_RESULT_BUSY;
    }
    memset(state, 0, sizeof(*state));
    memset(&check->report, 0, sizeof(check->report));
    memset(&check->resistance, 0, sizeof(check->resistance));
    check->mode = mode;
    state->base_epoch = axis->state_machine.epoch;
    state->stage_ms = BspSystem_TimeMs();
    state->ntc_window = RESULT_PASS;
    state->hall_installed = MotorAxisPreset_HasLinearHall(axis->configuration.preset);
    if (state->hall_installed)
    {
        memcpy(&state->hall, &axis->linear_hall, offsetof(LinearHall, val));
        state->hall_calibrated =
            state->hall.calibration_success &&
            (state->hall.lut_status & LINEAR_HALL_LUT_OK) != 0U &&
            LinearHall_CoefficientsInRange(state->hall.sin_off_counts, state->hall.sin_amp) &&
            LinearHall_CoefficientsInRange(state->hall.cos_off_counts, state->hall.cos_amp);
    }
    else if (axis->configuration.preset != NULL)
    {
        check->report.items[ITEM_HALL_STATIC] = RESULT_ABSENT;
        check->report.items[ITEM_HALL_DRIVE] = RESULT_ABSENT;
    }
    check->report.stage = STAGE_STATIC;
    BspSystem_MemoryBarrier();
    axis->state_machine.maintenance_capture = true;
    BspSystem_MemoryBarrier();
    check->capturing = true;
    encode_report(check, PROTOCOL_RESULT_ACCEPTED, reply);
    return PROTOCOL_RESULT_ACCEPTED;
}

static uint8_t evaluate_motor_temperature(const MotorAxis *axis)
{
    uint32_t control_mask = BspSystem_EnterControlCritical();
    MotorTemperatureTelemetry temperature = axis->motor_temperature;
    uint32_t now_ms = BspSystem_TimeMs();
    BspSystem_ExitControlCritical(control_mask);
    if (!temperature.valid || !isfinite(temperature.celsius) ||
        now_ms - temperature.sample_ms > HW_TEMP_MAX_AGE_MS)
    {
        return RESULT_FAIL;
    }
    return temperature.celsius >= HW_TEMP_MIN_C && temperature.celsius <= HW_TEMP_MAX_C
               ? RESULT_PASS
               : RESULT_UNTESTED;
}

static void finish_static(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint8_t *items = check->report.items;
    for (unsigned item_index = 0U; item_index <= ITEM_IBUS; ++item_index)
    {
        items[item_index] =
            noise_passes(&state->noise[item_index],
                         item_index == ITEM_IBUS ? HW_BUS_RMS_MAX : HW_PHASE_RMS_MAX,
                         true)
                ? RESULT_PASS
                : RESULT_FAIL;
    }
    items[ITEM_VBUS] = state->vbus_fail ? RESULT_FAIL : RESULT_PASS;
    items[ITEM_NTC] = state->ntc_window == RESULT_PASS ? RESULT_PASS : RESULT_FAIL;
    int32_t rotor_span_counts = state->rotor_max - state->rotor_min;
    items[ITEM_ROTOR_STATIC] =
        !state->rotor_static_fail && state->seen_frame && rotor_span_counts <= HW_ROTOR_STATIC_MAX
            ? RESULT_PASS
            : RESULT_FAIL;
    state->jitter_turns[0] = (float)(rotor_span_counts + 2) * (1.0f / (float)HW_ROTOR_COUNTS);
    if (state->hall_installed)
    {
        items[ITEM_HALL_STATIC] = noise_passes(&state->noise[4], HW_HALL_RMS_MAX, false) &&
                                          noise_passes(&state->noise[5], HW_HALL_RMS_MAX, false)
                                      ? RESULT_PASS
                                      : RESULT_FAIL;
        state->jitter_turns[1] =
            state->hall_rest.max_turns - state->hall_rest.min_turns +
            2.0f / (HW_TWO_PI_F * fmaxf(1.0f, fminf(state->hall.sin_amp, state->hall.cos_amp)));
    }
    else
    {
        items[ITEM_HALL_STATIC] =
            axis->configuration.preset != NULL ? RESULT_ABSENT : RESULT_UNTESTED;
    }

    bool all_static_passed = true;
    for (unsigned item_index = 0U; item_index <= ITEM_HALL_STATIC; ++item_index)
    {
        if (items[item_index] != RESULT_PASS && items[item_index] != RESULT_ABSENT)
        {
            all_static_passed = false;
        }
    }
    if (check->mode == 1U || !all_static_passed)
    {
        end_check(check,
                  check->mode == 1U && state->ntc_window != RESULT_UNTESTED ? STAGE_DONE
                                                                            : STAGE_ABORTED);
        return;
    }
    if (check->mode == 3U)
    {
        check->resistance.nominal_ohm = axis->configuration.model.motor_phase_resistance_ohm;
        if (MotorStateMachine_RequestCalibration(
                &axis->state_machine, MOTOR_CALIBRATION_PHASE_RESISTANCE) != MOTOR_CONTROL_ACCEPTED)
        {
            check->resistance.failure = 8U;
            end_check(check, STAGE_ABORTED);
            return;
        }
        state->resistance_epoch = axis->state_machine.epoch;
        check->report.stage = STAGE_RESISTANCE;
    }
    else
    {
        check->report.stage = STAGE_ARMED;
    }
    state->stage_ms = BspSystem_TimeMs();
}

static void finish_drive(AppHardwareCheck *check)
{
    const HardwareCheckState *state = check->state;
    for (unsigned sensor = 0U; sensor < 2U; ++sensor)
    {
        uint8_t *item = &check->report.items[ITEM_ROTOR_DRIVE + sensor];
        if (*item == RESULT_ABSENT || (sensor == 1U && !state->hall_calibrated))
        {
            continue;
        }
        uint8_t leg_directions[2] = {0U, 0U};
        float jitter_margin_turns = state->jitter_turns[sensor];
        for (unsigned leg = 0U; leg < 2U; ++leg)
        {
            const HardwareCheckAngleTrack *track = &state->legs[leg][sensor];
            uint8_t direction = track->samples < 3U ? 0U
                                : fabsf(track->travel_turns) <= jitter_margin_turns
                                    ? 3U
                                    : (track->travel_turns > 0.0f ? 1U : 2U);
            leg_directions[leg] = direction;
            check->report.directions |= (uint8_t)(direction << (4U * sensor + 2U * leg));
            unsigned expected_direction = (state->first_sign > 0) != (leg != 0U) ? 1U : 2U;
            float reverse_turns = direction == 1U ? track->backward_turns : track->forward_turns;
            if (direction == 0U || direction == 3U ||
                (sensor == 0U && direction != expected_direction) ||
                reverse_turns >
                    fmaxf(2.0f * jitter_margin_turns, 0.25f * fabsf(track->travel_turns)))
            {
                *item = RESULT_FAIL;
            }
        }
        if (*item != RESULT_FAIL)
        {
            *item = leg_directions[0] != leg_directions[1] ? RESULT_PASS : RESULT_FAIL;
        }
    }
    end_check(check, STAGE_DONE);
}

void AppHardwareCheck_Process(AppHardwareCheck *check)
{
    static const uint16_t s_stage_timeouts_ms[7] = {
        8000U, 500U, 3000U, 8000U, 8000U, 8000U, 25000U};
    if (!check->capturing)
    {
        return;
    }
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint8_t stage = check->report.stage;
    uint32_t timeout_ms = stage < 7U ? s_stage_timeouts_ms[stage] : 8000U;
    if (state->fast_abort || BspSystem_TimeMs() - state->stage_ms > timeout_ms)
    {
        if (state->vbus_fail)
        {
            check->report.items[ITEM_VBUS] = RESULT_FAIL;
        }
        end_check(check, STAGE_ABORTED);
        return;
    }
    uint8_t temperature_result = evaluate_motor_temperature(axis);
    if (temperature_result != RESULT_PASS)
    {
        if (state->ntc_window != RESULT_FAIL)
        {
            state->ntc_window = temperature_result;
        }
        if (stage != STAGE_STATIC)
        {
            check->report.items[ITEM_NTC] = temperature_result;
            end_check(check, STAGE_ABORTED);
            return;
        }
    }
    if (stage == STAGE_STATIC && state->static_done)
    {
        finish_static(check);
    }
    else if (stage == STAGE_DRIVING && state->drive_done)
    {
        finish_drive(check);
    }
    else if (stage == STAGE_RESISTANCE && MotorStateMachine_IsStopped(&axis->state_machine))
    {
        if (axis->calibration.resistance_epoch == state->resistance_epoch)
        {
            check->resistance = axis->calibration.workspace.resistance.report;
        }
        if (axis->state_machine.calibration_result_epoch != state->resistance_epoch ||
            axis->state_machine.calibration_result != MOTOR_CALIBRATION_RESULT_COMPLETED)
        {
            check->resistance.failure = 5U;
        }
        if (check->resistance.result != 1U || check->resistance.failure != 0U)
        {
            end_check(check, STAGE_ABORTED);
        }
        else
        {
            state->base_epoch = axis->state_machine.epoch;
            check->report.stage = STAGE_ARMED;
            state->stage_ms = BspSystem_TimeMs();
        }
    }
}
