#include "app_hardware_check.h"
#include "board_config.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_system.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 单位：三相与母线均用 1/4 ADC cnt；角轨迹用机械圈，时间用 DWT 核心周期。 */
#define STATIC_SAMPLES (FOC_FREQ / 10U)
#define QUEUE_SIZE HARDWARE_CHECK_QUEUE_SIZE
#define ROTOR_COUNTS 2097152
#define TWO_PI_F 6.28318530718f
#define PERIOD_CYCLES (AT32_CORE_HZ / FOC_FREQ)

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

static const uint16_t s_default_limits[CHECK_LIMIT_COUNT] = CHECK_LIMIT_DEFAULTS;

static void freeze_measurements(AppHardwareCheck *check);
static void complete_static_item(AppHardwareCheck *check);

bool AppHardwareCheck_IsCapturing(const AppHardwareCheck *check)
{
    return check != NULL && check->capturing;
}

void AppHardwareCheck_CaptureFast(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint32_t write = check->write_index;
    if (write - check->read_index >= QUEUE_SIZE)
    {
        check->overrun = true;
        return;
    }
    HardwareCheckSample value = {0};
    HardwareCheckSample *sample = &value;
    sample->cycles = BspSystem_CycleCount();
    sample->frame = BspEncoder_ReadCompletedFrame();
    sample->voltage_v = axis->foc.bus_voltage_filtered_v;
    sample->epoch = axis->state_machine.epoch;
    sample->powered = !axis->hardware->power.phases_disabled();
    sample->open_current = axis->motor.control_mode == MOTOR_CONTROL_OPEN_CURRENT &&
                           axis->state_machine.motion_lease_active;
    sample->frequency_hz = axis->motor.open_loop_frequency_hz;
    sample->fault = axis->motor.fault_code != MOTOR_FAULT_NONE;
    sample->stopping = axis->state_machine.stop_pending;
    sample->stopped = !sample->powered && sample->epoch != state->base_epoch &&
                      MotorStateMachine_IsStopped(&axis->state_machine);
    if (state->hall_installed)
    {
        uint8_t slot = axis->hall_published_slot;
        sample->hall[0] = axis->hall_samples[slot].sin_counts;
        sample->hall[1] = axis->hall_samples[slot].cos_counts;
    }
    if (!sample->powered)
    {
        sample->current_q4[0] = (uint16_t)(4.0f * BspAdc_ReadRawChannel(BSP_ADC_PHASE_CURRENT_A));
        sample->current_q4[1] = (uint16_t)(4.0f * BspAdc_ReadRawChannel(BSP_ADC_PHASE_CURRENT_B));
        sample->current_q4[2] = (uint16_t)(4.0f * BspAdc_ReadRawChannel(BSP_ADC_PHASE_CURRENT_C));
        sample->current_q4[3] = (uint16_t)(4.0f * BspAdc_ReadRawChannel(BSP_ADC_BUS_CURRENT));
    }
    BspSystem_MemoryBarrier();
    axis->calibration.storage.hardware_check.queue[write % QUEUE_SIZE] = value;
    BspSystem_MemoryBarrier();
    check->write_index = write + 1U;
}

/* ADC 采集入口沿用原优化选项，前台硬件检测使用空间优先。 */
#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

static void request_stop_for_epoch(MotorAxis *axis, uint32_t owned_epoch)
{
    if (owned_epoch != 0U && axis->state_machine.epoch == owned_epoch &&
        !MotorStateMachine_IsStopped(&axis->state_machine))
    {
        MotorStateMachine_RequestStop(&axis->state_machine);
    }
}

static void end_check(AppHardwareCheck *check, uint8_t stage)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    if (check->report.stage == STAGE_RESISTANCE && stage == STAGE_ABORTED &&
        check->resistance.failure == 0U)
    {
        const PhaseResistance *resistance = &axis->calibration.workspace.resistance;
        /* 供电异常可能与 ADC 完成本轮辨识同拍，优先保留本轮专用失败原因。 */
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
    freeze_measurements(check);
    BspSystem_MemoryBarrier();
    axis->state_machine.maintenance_capture = false;
    check->report.stage = stage;
    request_stop_for_epoch(axis, state->resistance_epoch);
    request_stop_for_epoch(axis, state->driven_epoch);
}

static ProtocolCode start_request(AppHardwareCheck *check,
                                  uint8_t mode,
                                  uint16_t sequence,
                                  uint32_t expected_run,
                                  ProtocolHardwareReport *report)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    if (mode == 0U)
    {
        *report = check->report;
        return PROTOCOL_RESULT_OK;
    }
    if (check->report.run_id != 0U && expected_run == check->previous_run &&
        sequence == check->start_sequence && mode == check->mode)
    {
        *report = check->report;
        return PROTOCOL_RESULT_ACCEPTED;
    }
    if (expected_run != check->report.run_id || expected_run == UINT32_MAX)
    {
        return PROTOCOL_RESULT_DENIED;
    }
    if (check->capturing || axis->state_machine.maintenance_capture ||
        axis->state_machine.calibration_type != MOTOR_CALIBRATION_NONE ||
        !MotorStateMachine_IsStopped(&axis->state_machine) ||
        axis->state_machine.parameters_updating || axis->state_machine.starts_locked ||
        axis->state_machine.epoch_exhausted)
    {
        return PROTOCOL_RESULT_BUSY;
    }
    memset(state, 0, sizeof(*state));
    memset(&check->report, 0, sizeof(check->report));
    memset(&check->resistance, 0, sizeof(check->resistance));
    memset(&check->measurements, 0, sizeof(check->measurements));
    check->report.run_id = expected_run + 1U;
    check->previous_run = expected_run;
    check->start_sequence = sequence;
    check->mode = mode;
    state->base_epoch = axis->state_machine.epoch;
    state->revision = axis->parameters.revision;
    state->stage_ms = BspSystem_TimeMs();
    check->report.stage = STAGE_STATIC;
    state->ntc_window = RESULT_PASS;
    state->min_v = INFINITY;
    state->max_v = -INFINITY;
    state->minimum_temperature_c = INFINITY;
    state->maximum_temperature_c = -INFINITY;
    state->hall_min[0] = state->hall_min[1] = UINT16_MAX;
    state->hall_installed = MotorAxisPreset_HasLinearHall(axis->configuration.preset);
    if (state->hall_installed)
    {
        /* 配置与 LUT 仅在停机前台更新。外环独占的 val 由本工作区每次重新计算。 */
        memcpy(&state->hall, &axis->linear_hall, offsetof(LinearHall, val));
        state->hall_calibrated =
            state->hall.calibration_success &&
            (state->hall.lut_status & LINEAR_HALL_LUT_OK) != 0U &&
            LinearHall_CoefficientsInRange(state->hall.sin_off_counts, state->hall.sin_amp) &&
            LinearHall_CoefficientsInRange(state->hall.cos_off_counts, state->hall.cos_amp);
    }
    else if (axis->configuration.preset != NULL)
    {
        check->report.items[ITEM_HALL_STATIC] = check->report.items[ITEM_HALL_DRIVE] =
            RESULT_ABSENT;
    }
    check->read_index = check->write_index;
    check->overrun = false;
    BspSystem_MemoryBarrier();
    axis->state_machine.maintenance_capture = true;
    BspSystem_MemoryBarrier();
    check->capturing = true;
    *report = check->report;
    return PROTOCOL_RESULT_ACCEPTED;
}

static ProtocolCode handle_request(void *context,
                                   uint8_t mode,
                                   uint16_t sequence,
                                   uint32_t expected_run,
                                   ProtocolHardwareReport *report)
{
    AppHardwareCheck *check = context;
    if (mode != 0U && check->limits_revision != 0U && expected_run == check->previous_run &&
        sequence == check->start_sequence)
    {
        return PROTOCOL_RESULT_DENIED;
    }
    ProtocolCode code = start_request(check, mode, sequence, expected_run, report);
    if (mode != 0U && code == PROTOCOL_RESULT_ACCEPTED)
    {
        memcpy(check->limits, s_default_limits, sizeof(check->limits));
        check->limits_revision = 0U;
    }
    return code;
}

static void classify_resistance(AppHardwareCheck *check)
{
    /* 电流/电压/稳定性等测量失败不重判；这里只应用本轮阻值合格范围。 */
    PhaseResistanceReport *resistance = &check->resistance;
    if (check->limits_revision == 0U || resistance->open_lines != 0U ||
        (resistance->valid & 7U) != 7U || (resistance->failure != 0U && resistance->failure != 10U))
    {
        return;
    }
    resistance->low_phases = resistance->high_phases = 0U;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        float scaled = 1000.0f * resistance->phase_ohm[i];
        if (scaled < (float)check->limits[CHECK_RESISTANCE_MIN_PERMILLE] * resistance->nominal_ohm)
        {
            resistance->low_phases |= (uint8_t)(1U << i);
        }
        if (scaled > (float)check->limits[CHECK_RESISTANCE_MAX_PERMILLE] * resistance->nominal_ohm)
        {
            resistance->high_phases |= (uint8_t)(1U << i);
        }
    }
    resistance->result =
        resistance->low_phases != 0U ? 3U : (resistance->high_phases == 0U ? 1U : 0U);
    resistance->failure = resistance->high_phases != 0U ? 10U : 0U;
}

static ProtocolCode start_configured(void *context,
                                     uint8_t mode,
                                     uint16_t sequence,
                                     uint32_t expected_run,
                                     uint32_t revision,
                                     const uint16_t limits[16],
                                     ProtocolHardwareReport *report)
{
    static const uint16_t s_minimums[CHECK_LIMIT_COUNT] = CHECK_LIMIT_MINIMUMS;
    static const uint16_t s_maximums[CHECK_LIMIT_COUNT] = CHECK_LIMIT_MAXIMUMS;
    AppHardwareCheck *check = context;
    for (unsigned i = 0U; i < CHECK_LIMIT_COUNT; ++i)
    {
        if (limits[i] < s_minimums[i] || limits[i] > s_maximums[i])
        {
            return PROTOCOL_RESULT_BAD_FIELD;
        }
    }
    if (revision == 0U || limits[CHECK_BUS_MIN_MV] >= limits[CHECK_BUS_MAX_MV] ||
        limits[CHECK_TEMPERATURE_MIN_OFFSET_DECI_C] >=
            limits[CHECK_TEMPERATURE_MAX_OFFSET_DECI_C] ||
        limits[CHECK_HALL_RAW_MIN] >= limits[CHECK_HALL_RAW_MAX] ||
        limits[CHECK_RESISTANCE_MIN_PERMILLE] >= limits[CHECK_RESISTANCE_MAX_PERMILLE])
    {
        return PROTOCOL_RESULT_BAD_FIELD;
    }
    if (check->report.run_id != 0U && expected_run == check->previous_run &&
        sequence == check->start_sequence)
    {
        if (revision != check->limits_revision ||
            memcmp(limits, check->limits, sizeof(check->limits)) != 0)
        {
            return PROTOCOL_RESULT_DENIED;
        }
    }
    ProtocolCode code = start_request(check, mode, sequence, expected_run, report);
    if (code == PROTOCOL_RESULT_ACCEPTED)
    {
        memcpy(check->limits, limits, sizeof(check->limits));
        check->limits_revision = revision;
    }
    return code;
}

/* 只有同一主站受理的模式 10、同一 127 启动序号才将本检查绑定到运动代际。 */
static void observe_start(void *context, uint8_t mode, uint16_t sequence)
{
    AppHardwareCheck *check = context;
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    if (check->report.stage == STAGE_ARMED && mode == 10U && sequence == check->start_sequence &&
        axis->state_machine.epoch == state->base_epoch + 1U)
    {
        state->driven_epoch = axis->state_machine.epoch;
    }
}

/* 仅在采集停止后读取；所有数值来自当前轮，读取不改变检测判据和统计。 */
static void
read_noise(const HardwareCheckNoiseWindow *noise, uint32_t samples, float *mean, float *rms)
{
    int64_t n = samples;
    int64_t sum = noise->sum;
    int64_t variance = n * noise->squares - sum * sum;
    *mean = 2048.0f + (float)sum / (4.0f * (float)n);
    *rms = sqrtf((float)variance) / (4.0f * (float)n);
}

static void freeze_measurement(AppHardwareCheck *check, uint8_t item)
{
    const HardwareCheckState *state = check->state;
    float *values = check->measurements.values[item];
    uint32_t samples = 0U;
    uint8_t valid = 0U;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        values[i] = NAN;
    }
    if (item <= ITEM_IBUS || item == ITEM_HALL_STATIC)
    {
        samples = state->static_samples;
        if (state->static_samples != 0U && (item <= ITEM_IBUS || state->hall_installed))
        {
            unsigned channel = item <= ITEM_IBUS ? item : 4U;
            read_noise(&state->noise[channel], state->static_samples, &values[0], &values[1]);
            if (item == ITEM_HALL_STATIC)
            {
                read_noise(&state->noise[5], state->static_samples, &values[2], &values[3]);
            }
        }
    }
    else if (item == ITEM_VBUS && state->voltage_samples != 0U)
    {
        samples = state->voltage_samples;
        values[0] = state->min_v;
        values[1] = state->max_v;
        values[2] = (float)state->voltage_outside_samples;
        values[3] = (float)state->voltage_invalid_samples;
    }
    else if (item == ITEM_NTC && state->temperature_samples != 0U)
    {
        samples = state->temperature_samples;
        values[0] = state->temperature_c;
        values[1] = state->minimum_temperature_c;
        values[2] = state->maximum_temperature_c;
    }
    else if (item == ITEM_ROTOR_STATIC && state->static_samples != 0U && state->seen_frame)
    {
        samples = state->static_samples;
        values[0] = (float)(state->rotor_max - state->rotor_min) * 360.0f / ROTOR_COUNTS;
    }
    else if (item == ITEM_ROTOR_DRIVE || (item == ITEM_HALL_DRIVE && state->hall_calibrated))
    {
        for (unsigned leg = 0U; leg < 2U; ++leg)
        {
            const HardwareCheckAngleTrack *track = &state->legs[leg][item - ITEM_ROTOR_DRIVE];
            samples += track->samples;
            if (track->samples != 0U)
            {
                values[leg] = track->travel_turns * 360.0f;
            }
            uint32_t windows = track->forward_windows + track->backward_windows;
            if (windows != 0U)
            {
                uint32_t agreed =
                    track->travel_turns > 0.0f ? track->forward_windows : track->backward_windows;
                values[leg + 2U] = (float)agreed / (float)windows;
            }
        }
    }
    else if (item == 10U && state->hall_installed && state->hall_min[0] != UINT16_MAX)
    {
        samples = state->drive_samples;
        values[0] = (float)state->hall_min[0];
        values[1] = (float)state->hall_max[0];
        values[2] = (float)state->hall_min[1];
        values[3] = (float)state->hall_max[1];
    }
    for (unsigned i = 0U; i < 4U; ++i)
    {
        if (isfinite(values[i]))
        {
            valid |= (uint8_t)(1U << i);
        }
        else
        {
            values[i] = 0.0f;
        }
    }
    check->measurements.samples[item] = samples;
    check->measurements.valid[item] = valid;
}

static void freeze_measurements(AppHardwareCheck *check)
{
    for (uint8_t item = 0U; item < 11U; ++item)
    {
        if (item > ITEM_HALL_STATIC || item == check->state->static_item)
        {
            freeze_measurement(check, item);
        }
    }
}

static ProtocolCode read_measurement(void *context,
                                     uint8_t item,
                                     uint32_t expected_run,
                                     ProtocolHardwareMeasurement *measurement)
{
    const AppHardwareCheck *check = context;
    if (item > 10U)
    {
        return PROTOCOL_RESULT_BAD_FIELD;
    }
    if (expected_run == 0U || expected_run != check->report.run_id)
    {
        return PROTOCOL_RESULT_DENIED;
    }
    if (check->capturing && (item >= check->state->static_item || item > ITEM_HALL_STATIC))
    {
        return PROTOCOL_RESULT_BUSY;
    }
    measurement->run_id = expected_run;
    measurement->samples = check->measurements.samples[item];
    measurement->valid = check->measurements.valid[item];
    memcpy(measurement->values, check->measurements.values[item], sizeof(measurement->values));
    return PROTOCOL_RESULT_OK;
}

static ProtocolCode
read_resistance(void *context, uint32_t expected_run, ProtocolHardwareResistance *measurement)
{
    const AppHardwareCheck *check = context;
    if (check->capturing || expected_run == 0U || expected_run != check->report.run_id ||
        check->mode != 3U)
    {
        return PROTOCOL_RESULT_DENIED;
    }
    const PhaseResistanceReport *result = &check->resistance;
    *measurement = (ProtocolHardwareResistance){.run_id = expected_run,
                                                .result = result->result,
                                                .open_phases = result->open_phases,
                                                .low_phases = result->low_phases,
                                                .high_phases = result->high_phases,
                                                .open_lines = result->open_lines,
                                                .failure = result->failure,
                                                .valid = result->valid};
    measurement->values[0] = result->nominal_ohm;
    for (unsigned i = 0U; i < 3U; ++i)
    {
        measurement->values[1U + i] = result->phase_ohm[i];
        measurement->values[4U + i] = result->line_ohm[i];
    }
    return PROTOCOL_RESULT_OK;
}

ProtocolHardwareCheck AppHardwareCheck_Bind(AppHardwareCheck *check, MotorAxis *axis)
{
    check->axis = axis;
    check->state = &axis->calibration.storage.hardware_check.state;
    memcpy(check->limits, s_default_limits, sizeof(check->limits));
    return (ProtocolHardwareCheck){.context = check,
                                   .handle = handle_request,
                                   .start_configured = start_configured,
                                   .started = observe_start,
                                   .measure = read_measurement,
                                   .resistance = read_resistance};
}

static void accumulate(HardwareCheckNoiseWindow *window, int32_t centered_q4)
{
    window->sum += centered_q4;
    window->squares += centered_q4 * centered_q4;
}

static bool noise_passes(const AppHardwareCheck *check,
                         HardwareCheckNoiseWindow *window,
                         int32_t rms_limit_counts,
                         bool check_bias)
{
    int64_t n = STATIC_SAMPLES;
    int64_t sum = window->sum;
    int64_t variance = n * window->squares - sum * sum;
    window->mean_counts = 2048.0f + (float)sum / (4.0f * (float)n);
    window->rms_counts = sqrtf((float)variance) / (4.0f * (float)n);
    int64_t rms_limit_q4 = 4 * n * rms_limit_counts;
    int64_t bias_limit_q4 = 4 * n * check->limits[CHECK_CURRENT_BIAS_COUNTS];
    return variance < rms_limit_q4 * rms_limit_q4 &&
           (!check_bias || (sum > -bias_limit_q4 && sum < bias_limit_q4));
}

static float hall_turns(HardwareCheckState *state, const HardwareCheckSample *sample)
{
    LinearHall *hall = &state->hall;
    LinearHall_Update(hall, sample->hall[0], sample->hall[1]);
    if (!isfinite(hall->val.sin_cal) || !isfinite(hall->val.cos_cal) ||
        (hall->val.sin_cal == 0.0f && hall->val.cos_cal == 0.0f))
    {
        return NAN;
    }
    return hall->val.angle_rad / TWO_PI_F;
}

/* 单圈角用相邻最短差展开；记录两种方向的最大逆行量，避免把返回原位误作静止。 */
static void track_angle(HardwareCheckAngleTrack *track, float turns, uint32_t cycles)
{
    if (!isfinite(turns))
    {
        return;
    }
    if (track->samples == 0U)
    {
        track->first_cycles = cycles;
    }
    else
    {
        float delta = turns - track->last_turns;
        if (delta > 0.5f)
        {
            delta -= 1.0f;
        }
        else if (delta < -0.5f)
        {
            delta += 1.0f;
        }
        track->travel_turns += delta;
        track->backward_turns =
            fmaxf(track->backward_turns, track->max_turns - track->travel_turns);
        track->forward_turns = fmaxf(track->forward_turns, track->travel_turns - track->min_turns);
        track->min_turns = fminf(track->min_turns, track->travel_turns);
        track->max_turns = fmaxf(track->max_turns, track->travel_turns);
    }
    ++track->samples;
    track->last_turns = turns;
    track->last_cycles = cycles;
}

/* 原码先跨零展开，再用完整 50ms 均值更新趋势；返回 -1 无效、0 待窗、1 新趋势点。
 * 原始单拍增量不再用作动态失败条件，raw 中仍保留原始轨迹供诊断。 */
static int track_trend(HardwareCheckAngleWindow *window,
                       HardwareCheckAngleTrack *trend,
                       float turns,
                       uint32_t cycles,
                       float static_margin)
{
    if (!isfinite(turns))
    {
        return -1;
    }
    track_angle(&window->raw, turns, cycles);
    if (window->samples == 0U)
    {
        window->first_cycles = cycles;
    }
    ++window->samples;
    window->mean_turns += (window->raw.travel_turns - window->mean_turns) / (float)window->samples;
    if (cycles - window->first_cycles < AT32_CORE_HZ / 20U)
    {
        return 0;
    }
    float previous = trend->travel_turns;
    track_angle(trend, window->mean_turns, cycles);
    float delta = trend->travel_turns - previous;
    if (delta > static_margin)
    {
        ++trend->forward_windows;
    }
    else if (delta < -static_margin)
    {
        ++trend->backward_windows;
    }
    window->mean_turns = 0.0f;
    window->samples = 0U;
    return 1;
}

static void static_sample(AppHardwareCheck *check, const HardwareCheckSample *sample)
{
    HardwareCheckState *state = check->state;
    unsigned item = state->static_item;
    if (item <= ITEM_IBUS)
    {
        accumulate(&state->noise[item], (int32_t)sample->current_q4[item] - 8192);
    }
    else if (item == ITEM_ROTOR_STATIC)
    {
        int32_t angle = (int32_t)(sample->frame >> 11U);
        if (!BspEncoder_FrameValid(sample->frame))
        {
            check->report.items[ITEM_ROTOR_STATIC] = RESULT_FAIL;
        }
        if (sample->frame != 0U)
        {
            state->seen_frame = true;
        }
        if (state->static_samples != 0U)
        {
            int32_t delta = angle - state->last_rotor;
            if (delta > ROTOR_COUNTS / 2)
            {
                delta -= ROTOR_COUNTS;
            }
            else if (delta < -ROTOR_COUNTS / 2)
            {
                delta += ROTOR_COUNTS;
            }
            state->rotor_travel += delta;
            if (state->rotor_travel < state->rotor_min)
            {
                state->rotor_min = state->rotor_travel;
            }
            if (state->rotor_travel > state->rotor_max)
            {
                state->rotor_max = state->rotor_travel;
            }
        }
        state->last_rotor = angle;
    }
    else if (item == ITEM_HALL_STATIC && state->hall_installed)
    {
        for (unsigned i = 0U; i < 2U; ++i)
        {
            accumulate(&state->noise[4U + i], 4 * ((int32_t)sample->hall[i] - 2048));
        }
        if (state->hall_calibrated && state->static_samples % (FOC_FREQ / 1000U) == 0U)
        {
            track_angle(&state->hall_rest, hall_turns(state, sample), sample->cycles);
        }
    }
    ++state->static_samples;
}

static uint8_t temperature_result(AppHardwareCheck *check)
{
    const MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint32_t saved = BspSystem_EnterControlCritical();
    MotorTemperatureTelemetry temperature = axis->motor_temperature;
    uint32_t now = BspSystem_TimeMs();
    BspSystem_ExitControlCritical(saved);
    state->temperature_c = temperature.celsius;
    if (isfinite(temperature.celsius))
    {
        state->minimum_temperature_c = fminf(state->minimum_temperature_c, temperature.celsius);
        state->maximum_temperature_c = fmaxf(state->maximum_temperature_c, temperature.celsius);
        ++state->temperature_samples;
    }
    if (!temperature.valid || !isfinite(temperature.celsius) ||
        now - temperature.sample_ms > check->limits[CHECK_TEMPERATURE_MAX_AGE_MS])
    {
        return RESULT_FAIL;
    }
    return temperature.celsius >=
                       (float)check->limits[CHECK_TEMPERATURE_MIN_OFFSET_DECI_C] / 10.0f - 100.0f &&
                   temperature.celsius <=
                       (float)check->limits[CHECK_TEMPERATURE_MAX_OFFSET_DECI_C] / 10.0f - 100.0f
               ? RESULT_PASS
               : RESULT_UNTESTED;
}

static void finish_static(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint8_t *items = check->report.items;
    if (check->mode == 1U || items[ITEM_NTC] != RESULT_PASS)
    {
        end_check(check,
                  items[ITEM_NTC] == RESULT_UNTESTED || check->mode != 1U ? STAGE_ABORTED
                                                                          : STAGE_DONE);
        return;
    }
    for (unsigned i = ITEM_IA; i <= ITEM_HALL_STATIC; ++i)
    {
        if (items[i] != RESULT_PASS && items[i] != RESULT_ABSENT)
        {
            end_check(check, STAGE_ABORTED);
            return;
        }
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

/* 完成一项即冻结本项；异常不截断后续关相检查，动力准入仍统一核对全部结果。 */
static void complete_static_item(AppHardwareCheck *check)
{
    const MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    unsigned item = state->static_item;
    uint8_t result = RESULT_PASS;
    if (item <= ITEM_IBUS)
    {
        result =
            noise_passes(
                check,
                &state->noise[item],
                check->limits[item == ITEM_IBUS ? CHECK_BUS_RMS_COUNTS : CHECK_PHASE_RMS_COUNTS],
                true)
                ? RESULT_PASS
                : RESULT_FAIL;
    }
    else if (item == ITEM_VBUS)
    {
        result = state->voltage_outside_samples == 0U ? RESULT_PASS : RESULT_FAIL;
    }
    else if (item == ITEM_NTC)
    {
        result = state->ntc_window == RESULT_PASS ? RESULT_PASS : RESULT_FAIL;
    }
    else if (item == ITEM_ROTOR_STATIC)
    {
        int32_t span = state->rotor_max - state->rotor_min;
        result = check->report.items[item] != RESULT_FAIL && state->seen_frame &&
                         span <= check->limits[CHECK_ROTOR_STATIC_MAX_COUNTS]
                     ? RESULT_PASS
                     : RESULT_FAIL;
        state->jitter_turns[0] = (float)(span + 2) / ROTOR_COUNTS;
    }
    else if (state->hall_installed)
    {
        result =
            noise_passes(check, &state->noise[4], check->limits[CHECK_HALL_RMS_COUNTS], false) &&
                    noise_passes(
                        check, &state->noise[5], check->limits[CHECK_HALL_RMS_COUNTS], false)
                ? RESULT_PASS
                : RESULT_FAIL;
        state->jitter_turns[1] =
            state->hall_rest.max_turns - state->hall_rest.min_turns +
            2.0f / (TWO_PI_F * fmaxf(1.0f, fminf(state->hall.sin_amp, state->hall.cos_amp)));
    }
    else
    {
        result = axis->configuration.preset != NULL ? RESULT_ABSENT : RESULT_UNTESTED;
    }
    if (state->static_timing_fault)
    {
        result = RESULT_FAIL;
    }
    check->report.items[item] = result;
    freeze_measurement(check, (uint8_t)item);
    ++state->static_item;
    state->static_samples = 0U;
    state->static_timing_fault = false;
    state->stage_ms = BspSystem_TimeMs();
    if (state->static_item == ITEM_HALL_STATIC && !state->hall_installed)
    {
        check->report.items[ITEM_HALL_STATIC] =
            axis->configuration.preset != NULL ? RESULT_ABSENT : RESULT_UNTESTED;
        ++state->static_item;
    }
    if (state->static_item > ITEM_HALL_STATIC)
    {
        finish_static(check);
    }
}

static uint8_t measure_direction(const HardwareCheckAngleTrack *angle, float margin)
{
    if (angle->samples < 3U)
    {
        return 0U;
    }
    if (fabsf(angle->travel_turns) <= margin)
    {
        return 3U;
    }
    return angle->travel_turns > 0.0f ? 1U : 2U;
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
        uint8_t directions[2];
        for (unsigned leg = 0U; leg < 2U; ++leg)
        {
            const HardwareCheckAngleTrack *track = &state->legs[leg][sensor];
            float margin = state->jitter_turns[sensor];
            directions[leg] = measure_direction(track, margin);
            check->report.directions |= (uint8_t)(directions[leg] << (4U * sensor + 2U * leg));
            uint32_t forward = track->forward_windows;
            uint32_t backward = track->backward_windows;
            uint32_t agreed = directions[leg] == 1U ? forward : backward;
            unsigned expected = (state->first_sign > 0) != (leg != 0U) ? 1U : 2U;
            if (sensor == 0U && directions[leg] != 0U && directions[leg] != 3U &&
                directions[leg] != expected)
            {
                *item = RESULT_FAIL;
            }
            uint32_t windows = forward + backward;
            bool insufficient =
                sensor == 1U ? agreed * 1000U <= windows * check->limits[CHECK_HALL_TREND_PERMILLE]
                             : agreed * 3000U < windows * check->limits[CHECK_MOTOR_TREND_PER_3000];
            if (directions[leg] != 0U && directions[leg] != 3U && insufficient)
            {
                *item = RESULT_FAIL;
            }
        }
        if (*item != RESULT_FAIL && directions[0] != 0U && directions[1] != 0U)
        {
            if (directions[0] != 3U && directions[1] != 3U)
            {
                *item = directions[0] != directions[1] ? RESULT_PASS : RESULT_FAIL;
            }
        }
    }
    /* 电机角必须与三相开环命令同向；霍尔只验证自身趋势，不作安装方向关联验收。 */
    end_check(check, STAGE_DONE);
}

/* 预转至少 500ms，且连续两个 50ms 窗口的机械速度幅值均在目标的 ±20% 内，
 * 才开始本段轨迹验证。
 * 安装方向由后续独立旋向判定处理；未稳定只等待，不累计动态通过证据。 */
static bool rotation_settled(HardwareCheckState *state,
                             float rotor,
                             uint32_t cycles,
                             float frequency_hz,
                             unsigned pole_pairs)
{
    HardwareCheckAngleTrack *warmup = &state->warmup;
    track_angle(warmup, rotor, cycles);
    uint32_t elapsed = cycles - warmup->first_cycles;
    if (elapsed < AT32_CORE_HZ / 20U)
    {
        return false;
    }
    float expected =
        fabsf(frequency_hz) * (float)elapsed / ((float)AT32_CORE_HZ * (float)pole_pairs);
    if (fabsf(fabsf(warmup->travel_turns) - expected) <= 0.2f * expected)
    {
        ++state->stable_windows;
    }
    else
    {
        state->stable_windows = 0U;
    }
    memset(warmup, 0, sizeof(*warmup));
    return state->stable_windows >= 2U && cycles - state->warmup_begin_cycles >= AT32_CORE_HZ / 2U;
}

static void drive_sample(AppHardwareCheck *check, const HardwareCheckSample *sample)
{
    const MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint8_t *items = check->report.items;
    bool invalid_sample = false;
    if (!BspEncoder_FrameValid(sample->frame))
    {
        items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        invalid_sample = true;
    }
    if (state->hall_installed)
    {
        for (unsigned i = 0U; i < 2U; ++i)
        {
            uint16_t raw = sample->hall[i];
            if (raw < state->hall_min[i])
            {
                state->hall_min[i] = raw;
            }
            if (raw > state->hall_max[i])
            {
                state->hall_max[i] = raw;
            }
            if (raw < check->limits[CHECK_HALL_RAW_MIN] || raw > check->limits[CHECK_HALL_RAW_MAX])
            {
                items[ITEM_HALL_DRIVE] = RESULT_FAIL;
                invalid_sample = true;
            }
        }
    }
    if (invalid_sample)
    {
        end_check(check, STAGE_ABORTED);
        return;
    }
    int sign = (sample->frequency_hz > 0.0f) - (sample->frequency_hz < 0.0f);
    bool hall_tick = state->drive_samples++ % (FOC_FREQ / 1000U) == 0U;
    float rotor = (float)(sample->frame >> 11U) / ROTOR_COUNTS;
    if (axis->configuration.device.encoder.reverse != 0U)
    {
        rotor = -rotor;
    }
    float hall = hall_tick && state->hall_calibrated ? hall_turns(state, sample) : NAN;
    if (sign == 0)
    {
        if (state->warmup_frequency_hz != 0.0f)
        {
            memset(state->path, 0, sizeof(state->path));
            memset(state->settle, 0, sizeof(state->settle));
            state->settled_samples = 0U;
        }
        state->warmup_frequency_hz = 0.0f;
        if (state->first_sign == 0)
        {
            return;
        }
    }
    else
    {
        if (state->first_sign == 0)
        {
            state->first_sign = sign;
        }
        if (sign != state->first_sign && state->leg == 0U)
        {
            if (state->settled_samples < FOC_FREQ / 25U)
            {
                end_check(check, STAGE_ABORTED);
                return;
            }
            state->leg = 1U;
        }
        if (state->leg == 1U && sign == state->first_sign)
        {
            end_check(check, STAGE_ABORTED);
            return;
        }
        if (sign == state->first_sign && state->settled_samples != 0U)
        {
            memset(state->settle, 0, sizeof(state->settle));
            state->settled_samples = 0U;
        }
        if (sample->frequency_hz != state->warmup_frequency_hz)
        {
            state->warmup_frequency_hz = sample->frequency_hz;
            memset(&state->warmup, 0, sizeof(state->warmup));
            memset(state->path, 0, sizeof(state->path));
            memset(state->legs[state->leg], 0, sizeof(state->legs[state->leg]));
            state->leg_samples[state->leg] = 0U;
            state->stable_windows = 0U;
            state->rotation_ready = false;
            state->warmup_begin_cycles = sample->cycles;
        }
        if (!state->rotation_ready)
        {
            state->rotation_ready = rotation_settled(state,
                                                     rotor,
                                                     sample->cycles,
                                                     sample->frequency_hz,
                                                     axis->configuration.model.motor_pole_pairs);
            if (!state->rotation_ready)
            {
                return;
            }
        }
    }
    /* 每个传感器独立观察 50ms 均值趋势，不对单拍速度或反向抖动判失败。 */
    HardwareCheckAngleTrack *tracks = sign == 0 ? state->settle : state->legs[state->leg];
    int updated[2] = {
        track_trend(&state->path[0], &tracks[0], rotor, sample->cycles, state->jitter_turns[0]), 0};
    if (hall_tick && state->hall_calibrated)
    {
        updated[1] =
            track_trend(&state->path[1], &tracks[1], hall, sample->cycles, state->jitter_turns[1]);
    }
    for (unsigned sensor = 0U; sensor < 2U; ++sensor)
    {
        if (updated[sensor] < 0)
        {
            items[ITEM_ROTOR_DRIVE + sensor] = RESULT_FAIL;
            end_check(check, STAGE_ABORTED);
            return;
        }
    }
    if (sign == 0)
    {
        if (state->first_sign != 0 && state->leg == 0U)
        {
            if (state->settle[0].max_turns - state->settle[0].min_turns > state->jitter_turns[0])
            {
                memset(state->settle, 0, sizeof(state->settle));
                state->settled_samples = 0U;
            }
            else if (updated[0] == 1 && state->settle[0].samples >= 2U)
            {
                state->settled_samples += FOC_FREQ / 20U;
            }
        }
    }
    else
    {
        ++state->leg_samples[state->leg];
        float speed =
            fabsf(sample->frequency_hz) / (float)axis->configuration.model.motor_pole_pairs;
        for (unsigned sensor = 0U; sensor < 2U; ++sensor)
        {
            if (updated[sensor] != 1)
            {
                continue;
            }
            HardwareCheckAngleTrack *track = &tracks[sensor];
            float margin = state->jitter_turns[sensor];
            float axis_speed =
                sensor == 0U ? speed : speed / axis->configuration.preset->gear_ratio;
            float elapsed_s = (float)(sample->cycles - track->last_progress) / (float)AT32_CORE_HZ;
            if (track->moving && elapsed_s > 0.15f + 8.0f * margin / axis_speed)
            {
                items[ITEM_ROTOR_DRIVE + sensor] = RESULT_FAIL;
            }
            if (track->samples == 1U)
            {
                track->last_progress = sample->cycles;
            }
            else if (fabsf(track->travel_turns - track->progress_turns) > margin)
            {
                /* 同一非零目标下，已经运动的轨迹长时间保持后再次跃进。慢轴按
                   此段速度和静态噪声拓宽观测时间，首次起动延迟单独处理。 */
                track->last_progress = sample->cycles;
                track->progress_turns = track->travel_turns;
                track->moving = true;
            }
        }
    }
    /* 趋势异常只锁存本项失败，继续取得其他项证据；原码/故障等保护仍立即中止。 */
}

static void consume_sample(AppHardwareCheck *check, const HardwareCheckSample *sample)
{
    HardwareCheckState *state = check->state;
    if (state->have_cycles && (sample->cycles - state->last_cycles > PERIOD_CYCLES * 3U / 2U ||
                               sample->cycles == state->last_cycles))
    {
        if (check->report.stage != STAGE_STATIC)
        {
            end_check(check, STAGE_ABORTED);
            return;
        }
        state->static_timing_fault = true;
    }
    state->last_cycles = sample->cycles;
    state->have_cycles = true;
    bool supply_ok = sample->voltage_v >= (float)check->limits[CHECK_BUS_MIN_MV] / 1000.0f &&
                     sample->voltage_v <= (float)check->limits[CHECK_BUS_MAX_MV] / 1000.0f;
    if (check->report.stage != STAGE_STATIC || state->static_item == ITEM_VBUS)
    {
        ++state->voltage_samples;
        state->min_v = fminf(state->min_v, sample->voltage_v);
        state->max_v = fmaxf(state->max_v, sample->voltage_v);
        if (!supply_ok)
        {
            ++state->voltage_outside_samples;
            if (!isfinite(sample->voltage_v))
            {
                ++state->voltage_invalid_samples;
            }
            check->report.items[ITEM_VBUS] = RESULT_FAIL;
        }
    }
    if (check->report.stage == STAGE_STATIC)
    {
        if (sample->powered || sample->epoch != state->base_epoch)
        {
            end_check(check, STAGE_ABORTED);
            return;
        }
        static_sample(check, sample);
        if (state->static_samples == STATIC_SAMPLES)
        {
            complete_static_item(check);
        }
        return;
    }
    if (!supply_ok || sample->fault)
    {
        if (check->report.stage == STAGE_DRIVING && !BspEncoder_FrameValid(sample->frame))
        {
            check->report.items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        }
        end_check(check, STAGE_ABORTED);
        return;
    }
    if (check->report.stage == STAGE_RESISTANCE)
    {
        return;
    }
    if (check->report.stage == STAGE_ARMED && !sample->powered &&
        sample->epoch == state->base_epoch)
    {
        return;
    }
    if (sample->epoch != state->driven_epoch || !sample->powered || !sample->open_current)
    {
        if (check->report.stage == STAGE_ARMED && state->driven_epoch != 0U &&
            sample->epoch == state->driven_epoch && !sample->powered)
        {
            return;
        }
        if (check->report.stage == STAGE_DRIVING && !sample->powered && !sample->fault &&
            state->leg_samples[0] >= FOC_FREQ * 3U / 20U &&
            state->leg_samples[1] >= FOC_FREQ * 3U / 20U && sample->stopped &&
            sample->epoch == state->driven_epoch + 1U)
        {
            finish_drive(check);
        }
        else if (check->report.stage == STAGE_DRIVING && sample->stopping &&
                 sample->epoch == state->driven_epoch)
        {
            return;
        }
        else
        {
            end_check(check, STAGE_ABORTED);
        }
        return;
    }
    if (check->report.stage == STAGE_ARMED)
    {
        check->report.stage = STAGE_DRIVING;
        state->stage_ms = BspSystem_TimeMs();
    }
    drive_sample(check, sample);
}

void AppHardwareCheck_Process(AppHardwareCheck *check)
{
    if (!check->capturing)
    {
        return;
    }
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint32_t now = BspSystem_TimeMs();
    uint8_t stage = check->report.stage;
    uint32_t timeout_ms =
        stage == STAGE_STATIC
            ? 500U
            : (stage == STAGE_ARMED ? 3000U : (stage == STAGE_RESISTANCE ? 25000U : 8000U));
    if (axis->parameters.revision != state->revision ||
        (stage != STAGE_STATIC && (check->overrun || now - state->stage_ms > timeout_ms)))
    {
        end_check(check, STAGE_ABORTED);
        return;
    }
    if (stage == STAGE_STATIC && (check->overrun || now - state->stage_ms > timeout_ms))
    {
        state->static_timing_fault = true;
        check->read_index = check->write_index;
        check->overrun = false;
        state->have_cycles = false;
        complete_static_item(check);
        return;
    }
    uint8_t ntc = RESULT_PASS;
    if (stage != STAGE_STATIC || state->static_item == ITEM_NTC)
    {
        ntc = temperature_result(check);
    }
    if (ntc != RESULT_PASS)
    {
        /* 只在整窗完成后发布正常。无效或过期读数可立即证实故障。 */
        if (state->ntc_window != RESULT_FAIL)
        {
            state->ntc_window = ntc;
        }
        if (stage != STAGE_STATIC || ntc == RESULT_FAIL)
        {
            check->report.items[ITEM_NTC] = ntc;
        }
    }
    if (stage != STAGE_STATIC && ntc != RESULT_PASS)
    {
        end_check(check, STAGE_ABORTED);
        return;
    }
    uint32_t end = check->write_index;
    BspSystem_MemoryBarrier();
    while (check->read_index != end && check->capturing)
    {
        HardwareCheckSample sample =
            axis->calibration.storage.hardware_check.queue[check->read_index % QUEUE_SIZE];
        BspSystem_MemoryBarrier();
        ++check->read_index;
        consume_sample(check, &sample);
    }
    if (check->capturing && check->report.stage == STAGE_RESISTANCE &&
        MotorStateMachine_IsStopped(&axis->state_machine))
    {
        if (axis->calibration.resistance_epoch == state->resistance_epoch)
        {
            check->resistance = axis->calibration.workspace.resistance.report;
            classify_resistance(check);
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
