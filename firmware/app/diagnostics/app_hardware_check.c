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
static void accumulate_noise(HardwareCheckNoiseWindow *w, float centered_q4, bool first)
{
    if (first)
    {
        w->anchor = centered_q4;
    }
    float x = centered_q4 - w->anchor;
    w->sum += x;
    w->squares += x * x;
}

static bool noise_passes(const HardwareCheckNoiseWindow *w, float rms_limit, bool check_bias)
{
    float avg = w->sum / (float)HW_STATIC_SAMPLES;
    float rms = 0.25f * sqrtf(fmaxf(0.0f, w->squares / (float)HW_STATIC_SAMPLES - avg * avg));
    return rms < rms_limit && (!check_bias || fabsf(0.25f * (w->anchor + avg)) <
                                                  (float)CHECK_DEFAULT_CURRENT_BIAS_COUNTS);
}

static void track_angle(HardwareCheckAngleTrack *t, float turns)
{
    if (!isfinite(turns))
    {
        return;
    }
    if (t->samples != 0U)
    {
        float d = turns - t->last_turns;
        d += d > 0.5f ? -1.0f : (d < -0.5f ? 1.0f : 0.0f);
        t->travel_turns += d;
        t->backward_turns = fmaxf(t->backward_turns, t->max_turns - t->travel_turns);
        t->forward_turns = fmaxf(t->forward_turns, t->travel_turns - t->min_turns);
        t->min_turns = fminf(t->min_turns, t->travel_turns);
        t->max_turns = fmaxf(t->max_turns, t->travel_turns);
    }
    ++t->samples;
    t->last_turns = turns;
}

static float hall_turns(HardwareCheckState *s, uint16_t sin_raw, uint16_t cos_raw)
{
    LinearHall_Update(&s->hall, (float)sin_raw, (float)cos_raw);
    if (!isfinite(s->hall.val.sin_cal) || !isfinite(s->hall.val.cos_cal) ||
        (s->hall.val.sin_cal == 0.0f && s->hall.val.cos_cal == 0.0f))
    {
        return NAN;
    }
    return s->hall.val.angle_rad * (1.0f / HW_TWO_PI_F);
}

bool AppHardwareCheck_IsCapturing(const AppHardwareCheck *check)
{
    return check != NULL && check->capturing;
}

/* ---------- 2. 20 kHz 快环采样捕获（静态 100 ms 并行窗口 + 动态正反转验证） ---------- */
static void capture_static_tick(
    HardwareCheckState *s, uint32_t frame, const uint16_t hall_raw[2], uint32_t epoch, bool powered)
{
    static const BspAdcChannel s_cur_ch[4] = {BSP_ADC_PHASE_CURRENT_A,
                                              BSP_ADC_PHASE_CURRENT_B,
                                              BSP_ADC_PHASE_CURRENT_C,
                                              BSP_ADC_BUS_CURRENT};
    if (s->static_done)
    {
        return;
    }
    if (powered || epoch != s->base_epoch)
    {
        s->fast_abort = true;
        return;
    }
    bool first = s->static_samples == 0U;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        accumulate_noise(&s->noise[i], 4.0f * BspAdc_ReadRawChannel(s_cur_ch[i]) - 8192.0f, first);
    }
    if (!BspEncoder_FrameValid(frame))
    {
        s->rotor_static_fail = true;
    }
    if (frame != 0U)
    {
        s->seen_frame = true;
    }
    int32_t angle = (int32_t)(frame >> 11U);
    if (!first)
    {
        int32_t delta = angle - s->last_rotor;
        delta += delta > HW_ROTOR_COUNTS / 2 ? -HW_ROTOR_COUNTS
                                             : (delta < -HW_ROTOR_COUNTS / 2 ? HW_ROTOR_COUNTS : 0);
        s->rotor_travel += delta;
        if (s->rotor_travel < s->rotor_min)
        {
            s->rotor_min = s->rotor_travel;
        }
        if (s->rotor_travel > s->rotor_max)
        {
            s->rotor_max = s->rotor_travel;
        }
    }
    s->last_rotor = angle;
    if (s->hall_installed)
    {
        for (unsigned i = 0U; i < 2U; ++i)
        {
            accumulate_noise(&s->noise[4U + i], 4.0f * ((float)hall_raw[i] - 2048.0f), first);
        }
        if (s->hall_calibrated && s->static_samples % (FOC_FREQ / 1000U) == 0U)
        {
            track_angle(&s->hall_rest, hall_turns(s, hall_raw[0], hall_raw[1]));
        }
    }
    if (++s->static_samples >= HW_STATIC_SAMPLES)
    {
        s->static_done = true;
    }
}

/* 追踪 ARMED -> DRIVING 状态与正反两段开环电流激励，要求双方向采样均达 150 ms 后正常停机。 */
static void capture_drive_tick(AppHardwareCheck *check,
                               uint32_t frame,
                               const uint16_t hall_raw[2],
                               uint32_t epoch,
                               bool powered)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *s = check->state;
    bool open_cur = axis->motor.control_mode == MOTOR_CONTROL_OPEN_CURRENT &&
                    axis->state_machine.motion_lease_active;
    if (check->report.stage == STAGE_ARMED)
    {
        if (!powered)
        {
            return;
        }
        if (!open_cur)
        {
            s->fast_abort = true;
            return;
        }
        s->driven_epoch = epoch;
        check->report.stage = STAGE_DRIVING;
        s->stage_ms = BspSystem_TimeMs();
    }
    else if (!powered)
    {
        if (s->leg_samples[0] >= FOC_FREQ * 3U / 20U && s->leg_samples[1] >= FOC_FREQ * 3U / 20U &&
            MotorStateMachine_IsStopped(&axis->state_machine))
        {
            s->drive_done = true;
            return;
        }
        if (axis->state_machine.stop_pending && epoch == s->driven_epoch)
        {
            return;
        }
        s->fast_abort = true;
        return;
    }
    else if (axis->state_machine.stop_pending && epoch == s->driven_epoch)
    {
        return;
    }
    else if (!open_cur || epoch != s->driven_epoch)
    {
        s->fast_abort = true;
        return;
    }

    if (!BspEncoder_FrameValid(frame))
    {
        check->report.items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        s->fast_abort = true;
        return;
    }
    if (s->hall_installed && (hall_raw[0] < HW_HALL_RAW_MIN || hall_raw[0] > HW_HALL_RAW_MAX ||
                              hall_raw[1] < HW_HALL_RAW_MIN || hall_raw[1] > HW_HALL_RAW_MAX))
    {
        check->report.items[ITEM_HALL_DRIVE] = RESULT_FAIL;
        s->fast_abort = true;
        return;
    }
    float freq = axis->motor.open_loop_frequency_hz;
    int8_t sign = (int8_t)((freq > 0.0f) - (freq < 0.0f));
    if (sign == 0)
    {
        return;
    }
    if (s->first_sign == 0)
    {
        s->first_sign = sign;
    }
    else if (sign != s->first_sign && s->leg == 0U)
    {
        s->leg = 1U;
    }
    else if (s->leg == 1U && sign == s->first_sign)
    {
        s->fast_abort = true;
        return;
    }
    ++s->leg_samples[s->leg];
    float rotor = (float)(frame >> 11U) * (1.0f / (float)HW_ROTOR_COUNTS);
    track_angle(&s->legs[s->leg][0],
                axis->configuration.device.encoder.reverse != 0U ? -rotor : rotor);
    if (s->hall_calibrated && s->drive_samples++ % (FOC_FREQ / 1000U) == 0U)
    {
        float hall = hall_turns(s, hall_raw[0], hall_raw[1]);
        if (!isfinite(hall))
        {
            check->report.items[ITEM_HALL_DRIVE] = RESULT_FAIL;
            s->fast_abort = true;
            return;
        }
        track_angle(&s->legs[s->leg][1], hall);
    }
}

void AppHardwareCheck_CaptureFast(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *s = check->state;
    uint8_t stage = check->report.stage;
    if (s->fast_abort || s->drive_done)
    {
        return;
    }
    uint32_t frame = BspEncoder_ReadCompletedFrame();
    float vbus = axis->foc.bus_voltage_filtered_v;
    bool supply_ok = vbus >= HW_BUS_MIN_V && vbus <= HW_BUS_MAX_V;
    if (!supply_ok)
    {
        s->vbus_fail = true;
    }
    uint32_t epoch = axis->state_machine.epoch;
    bool powered = !axis->hardware->power.phases_disabled();
    uint16_t hall_raw[2] = {0U, 0U};
#if BSP_ENABLED_LINEAR_HALL
    if (s->hall_installed)
    {
        uint8_t slot = axis->hall_published_slot;
        hall_raw[0] = axis->hall_samples[slot].sin_counts;
        hall_raw[1] = axis->hall_samples[slot].cos_counts;
    }
#endif
    if (stage == STAGE_STATIC)
    {
        capture_static_tick(s, frame, hall_raw, epoch, powered);
        return;
    }
    if (!supply_ok || axis->motor.fault_code != MOTOR_FAULT_NONE)
    {
        if (stage == STAGE_DRIVING && !BspEncoder_FrameValid(frame))
        {
            check->report.items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        }
        s->fast_abort = true;
        return;
    }
    if (stage == STAGE_RESISTANCE)
    {
        return;
    }
    capture_drive_tick(check, frame, hall_raw, epoch, powered);
}

/* ---------- 3. 前台协议入口（Type 127）与阶段结算 ---------- */

#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

static void stop_owned_epoch(MotorAxis *axis, uint32_t owned)
{
    if (owned != 0U && axis->state_machine.epoch == owned &&
        !MotorStateMachine_IsStopped(&axis->state_machine))
    {
        MotorStateMachine_RequestStop(&axis->state_machine);
    }
}

static void end_check(AppHardwareCheck *check, uint8_t stage)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *s = check->state;
    if (check->report.stage == STAGE_RESISTANCE && stage == STAGE_ABORTED &&
        check->resistance.failure == 0U)
    {
        const PhaseResistance *r = &axis->calibration.workspace.resistance;
        if (axis->calibration.resistance_epoch == s->resistance_epoch && r->done &&
            r->report.failure != 0U)
        {
            check->resistance = r->report;
        }
        else
        {
            check->resistance.failure = check->report.items[ITEM_VBUS] == RESULT_FAIL ? 7U : 5U;
        }
    }
    check->capturing = false;
    BspSystem_MemoryBarrier();
    axis->state_machine.maintenance_capture = false;
    check->report.stage = stage;
    stop_owned_epoch(axis, s->resistance_epoch);
    stop_owned_epoch(axis, s->driven_epoch);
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
    uint8_t *p = reply->data + 4U;
    *p++ = check->report.stage;
    *p++ = check->report.directions;
    memcpy(p, check->report.items, 10U);
    p += 10U;
    const PhaseResistanceReport *r = &check->resistance;
    *p++ = r->result;
    *p++ = r->failure;
    *p++ = r->open_phases;
    *p++ = r->low_phases;
    *p++ = r->high_phases;
    *p++ = r->open_lines;
    memcpy(p, r->phase_ohm, sizeof(r->phase_ohm));
    reply->length = 34U;
}

ProtocolCode AppHardwareCheck_Handle(void *context, uint8_t mode, ProtocolResponse *reply)
{
    AppHardwareCheck *check = context;
    MotorAxis *axis = check->axis;
    HardwareCheckState *s = check->state;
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
    memset(s, 0, sizeof(*s));
    memset(&check->report, 0, sizeof(check->report));
    memset(&check->resistance, 0, sizeof(check->resistance));
    check->mode = mode;
    s->base_epoch = axis->state_machine.epoch;
    s->stage_ms = BspSystem_TimeMs();
    s->ntc_window = RESULT_PASS;
    s->hall_installed = MotorAxisPreset_HasLinearHall(axis->configuration.preset);
    if (s->hall_installed)
    {
        memcpy(&s->hall, &axis->linear_hall, offsetof(LinearHall, val));
        s->hall_calibrated =
            s->hall.calibration_success && (s->hall.lut_status & LINEAR_HALL_LUT_OK) != 0U &&
            LinearHall_CoefficientsInRange(s->hall.sin_off_counts, s->hall.sin_amp) &&
            LinearHall_CoefficientsInRange(s->hall.cos_off_counts, s->hall.cos_amp);
    }
    else if (axis->configuration.preset != NULL)
    {
        check->report.items[ITEM_HALL_STATIC] = check->report.items[ITEM_HALL_DRIVE] =
            RESULT_ABSENT;
    }
    check->report.stage = STAGE_STATIC;
    BspSystem_MemoryBarrier();
    axis->state_machine.maintenance_capture = true;
    BspSystem_MemoryBarrier();
    check->capturing = true;
    encode_report(check, PROTOCOL_RESULT_ACCEPTED, reply);
    return PROTOCOL_RESULT_ACCEPTED;
}

static uint8_t check_ntc(const MotorAxis *axis)
{
    uint32_t mask = BspSystem_EnterControlCritical();
    MotorTemperatureTelemetry t = axis->motor_temperature;
    uint32_t now = BspSystem_TimeMs();
    BspSystem_ExitControlCritical(mask);
    if (!t.valid || !isfinite(t.celsius) || now - t.sample_ms > HW_TEMP_MAX_AGE_MS)
    {
        return RESULT_FAIL;
    }
    return t.celsius >= HW_TEMP_MIN_C && t.celsius <= HW_TEMP_MAX_C ? RESULT_PASS : RESULT_UNTESTED;
}

static void finish_static(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *s = check->state;
    uint8_t *items = check->report.items;
    for (unsigned i = 0U; i <= ITEM_IBUS; ++i)
    {
        items[i] =
            noise_passes(&s->noise[i], i == ITEM_IBUS ? HW_BUS_RMS_MAX : HW_PHASE_RMS_MAX, true)
                ? RESULT_PASS
                : RESULT_FAIL;
    }
    items[ITEM_VBUS] = s->vbus_fail ? RESULT_FAIL : RESULT_PASS;
    items[ITEM_NTC] = s->ntc_window == RESULT_PASS ? RESULT_PASS : RESULT_FAIL;
    int32_t span = s->rotor_max - s->rotor_min;
    items[ITEM_ROTOR_STATIC] = !s->rotor_static_fail && s->seen_frame && span <= HW_ROTOR_STATIC_MAX
                                   ? RESULT_PASS
                                   : RESULT_FAIL;
    s->jitter_turns[0] = (float)(span + 2) * (1.0f / (float)HW_ROTOR_COUNTS);
    if (s->hall_installed)
    {
        items[ITEM_HALL_STATIC] = noise_passes(&s->noise[4], HW_HALL_RMS_MAX, false) &&
                                          noise_passes(&s->noise[5], HW_HALL_RMS_MAX, false)
                                      ? RESULT_PASS
                                      : RESULT_FAIL;
        s->jitter_turns[1] =
            s->hall_rest.max_turns - s->hall_rest.min_turns +
            2.0f / (HW_TWO_PI_F * fmaxf(1.0f, fminf(s->hall.sin_amp, s->hall.cos_amp)));
    }
    else
    {
        items[ITEM_HALL_STATIC] =
            axis->configuration.preset != NULL ? RESULT_ABSENT : RESULT_UNTESTED;
    }

    bool all_ok = true;
    for (unsigned i = 0U; i <= ITEM_HALL_STATIC; ++i)
    {
        if (items[i] != RESULT_PASS && items[i] != RESULT_ABSENT)
        {
            all_ok = false;
        }
    }
    if (check->mode == 1U || !all_ok)
    {
        end_check(check,
                  check->mode == 1U && s->ntc_window != RESULT_UNTESTED ? STAGE_DONE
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
        s->resistance_epoch = axis->state_machine.epoch;
        check->report.stage = STAGE_RESISTANCE;
    }
    else
    {
        check->report.stage = STAGE_ARMED;
    }
    s->stage_ms = BspSystem_TimeMs();
}

static void finish_drive(AppHardwareCheck *check)
{
    const HardwareCheckState *s = check->state;
    for (unsigned sensor = 0U; sensor < 2U; ++sensor)
    {
        uint8_t *item = &check->report.items[ITEM_ROTOR_DRIVE + sensor];
        if (*item == RESULT_ABSENT || (sensor == 1U && !s->hall_calibrated))
        {
            continue;
        }
        uint8_t dirs[2] = {0U, 0U};
        float margin = s->jitter_turns[sensor];
        for (unsigned leg = 0U; leg < 2U; ++leg)
        {
            const HardwareCheckAngleTrack *t = &s->legs[leg][sensor];
            uint8_t d = t->samples < 3U                    ? 0U
                        : fabsf(t->travel_turns) <= margin ? 3U
                                                           : (t->travel_turns > 0.0f ? 1U : 2U);
            dirs[leg] = d;
            check->report.directions |= (uint8_t)(d << (4U * sensor + 2U * leg));
            unsigned expected = (s->first_sign > 0) != (leg != 0U) ? 1U : 2U;
            float rev = d == 1U ? t->backward_turns : t->forward_turns;
            if (d == 0U || d == 3U || (sensor == 0U && d != expected) ||
                rev > fmaxf(2.0f * margin, 0.25f * fabsf(t->travel_turns)))
            {
                *item = RESULT_FAIL;
            }
        }
        if (*item != RESULT_FAIL)
        {
            *item = dirs[0] != dirs[1] ? RESULT_PASS : RESULT_FAIL;
        }
    }
    end_check(check, STAGE_DONE);
}

void AppHardwareCheck_Process(AppHardwareCheck *check)
{
    static const uint16_t s_timeouts[7] = {8000U, 500U, 3000U, 8000U, 8000U, 8000U, 25000U};
    if (!check->capturing)
    {
        return;
    }
    MotorAxis *axis = check->axis;
    HardwareCheckState *s = check->state;
    uint8_t stage = check->report.stage;
    uint32_t timeout = stage < 7U ? s_timeouts[stage] : 8000U;
    if (s->fast_abort || BspSystem_TimeMs() - s->stage_ms > timeout)
    {
        if (s->vbus_fail)
        {
            check->report.items[ITEM_VBUS] = RESULT_FAIL;
        }
        end_check(check, STAGE_ABORTED);
        return;
    }
    uint8_t ntc = check_ntc(axis);
    if (ntc != RESULT_PASS)
    {
        if (s->ntc_window != RESULT_FAIL)
        {
            s->ntc_window = ntc;
        }
        if (stage != STAGE_STATIC)
        {
            check->report.items[ITEM_NTC] = ntc;
            end_check(check, STAGE_ABORTED);
            return;
        }
    }
    if (stage == STAGE_STATIC && s->static_done)
    {
        finish_static(check);
    }
    else if (stage == STAGE_DRIVING && s->drive_done)
    {
        finish_drive(check);
    }
    else if (stage == STAGE_RESISTANCE && MotorStateMachine_IsStopped(&axis->state_machine))
    {
        if (axis->calibration.resistance_epoch == s->resistance_epoch)
        {
            check->resistance = axis->calibration.workspace.resistance.report;
        }
        if (axis->state_machine.calibration_result_epoch != s->resistance_epoch ||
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
            s->base_epoch = axis->state_machine.epoch;
            check->report.stage = STAGE_ARMED;
            s->stage_ms = BspSystem_TimeMs();
        }
    }
}
