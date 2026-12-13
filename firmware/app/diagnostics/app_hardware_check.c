#include "app_hardware_check_internal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_system.h"

static const uint16_t s_default_limits[CHECK_LIMIT_COUNT] = CHECK_LIMIT_DEFAULTS;

static void freeze_measurements(AppHardwareCheck *check);

bool AppHardwareCheck_IsCapturing(const AppHardwareCheck *check)
{
    return check != NULL && check->capturing;
}

void AppHardwareCheck_CaptureFast(AppHardwareCheck *check)
{
    static const BspAdcChannel s_current_channels[4] = {
        BSP_ADC_PHASE_CURRENT_A,
        BSP_ADC_PHASE_CURRENT_B,
        BSP_ADC_PHASE_CURRENT_C,
        BSP_ADC_BUS_CURRENT,
    };
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint32_t write = check->write_index;
    if (write - check->read_index >= HARDWARE_CHECK_QUEUE_SIZE)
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
        for (unsigned i = 0U; i < 4U; ++i)
        {
            sample->current_q4[i] = (uint16_t)(4.0f * BspAdc_ReadRawChannel(s_current_channels[i]));
        }
    }
    BspSystem_MemoryBarrier();
    check->workspace->queue[write % HARDWARE_CHECK_QUEUE_SIZE] = value;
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

void AppHardwareCheck_EndCheck(AppHardwareCheck *check, uint8_t stage)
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
    static const uint8_t s_ordered_pairs[][2] = {
        {CHECK_BUS_MIN_MV, CHECK_BUS_MAX_MV},
        {CHECK_TEMPERATURE_MIN_OFFSET_DECI_C, CHECK_TEMPERATURE_MAX_OFFSET_DECI_C},
        {CHECK_HALL_RAW_MIN, CHECK_HALL_RAW_MAX},
        {CHECK_RESISTANCE_MIN_PERMILLE, CHECK_RESISTANCE_MAX_PERMILLE},
    };
    AppHardwareCheck *check = context;
    if (revision == 0U)
    {
        return PROTOCOL_RESULT_BAD_FIELD;
    }
    for (unsigned i = 0U; i < CHECK_LIMIT_COUNT; ++i)
    {
        if (limits[i] < s_minimums[i] || limits[i] > s_maximums[i])
        {
            return PROTOCOL_RESULT_BAD_FIELD;
        }
    }
    for (unsigned i = 0U; i < sizeof(s_ordered_pairs) / sizeof(s_ordered_pairs[0]); ++i)
    {
        if (limits[s_ordered_pairs[i][0]] >= limits[s_ordered_pairs[i][1]])
        {
            return PROTOCOL_RESULT_BAD_FIELD;
        }
    }
    if (check->report.run_id != 0U && expected_run == check->previous_run &&
        sequence == check->start_sequence &&
        (revision != check->limits_revision ||
         memcmp(limits, check->limits, sizeof(check->limits)) != 0))
    {
        return PROTOCOL_RESULT_DENIED;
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
int64_t AppHardwareCheck_ReadNoise(const HardwareCheckNoiseWindow *noise,
                                   uint32_t samples,
                                   float *mean,
                                   float *rms)
{
    int64_t n = samples;
    int64_t sum = noise->sum;
    int64_t variance = n * noise->squares - sum * sum;
    float denom = 4.0f * (float)n;
    *mean = 2048.0f + (float)sum / denom;
    *rms = sqrtf((float)variance) / denom;
    return variance;
}

void AppHardwareCheck_FreezeMeasurement(AppHardwareCheck *check, uint8_t item)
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
            (void)AppHardwareCheck_ReadNoise(
                &state->noise[channel], state->static_samples, &values[0], &values[1]);
            if (item == ITEM_HALL_STATIC)
            {
                (void)AppHardwareCheck_ReadNoise(
                    &state->noise[5], state->static_samples, &values[2], &values[3]);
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
        values[0] =
            (float)(state->rotor_max - state->rotor_min) * 360.0f / HARDWARE_CHECK_ROTOR_COUNTS;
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
            AppHardwareCheck_FreezeMeasurement(check, item);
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
    typedef char hardware_check_workspace_fits
        [sizeof(HardwareCheckWorkspace) <= sizeof(axis->calibration.storage) ? 1 : -1];
    (void)sizeof(hardware_check_workspace_fits);
    check->axis = axis;
    check->workspace = (HardwareCheckWorkspace *)(void *)&axis->calibration.storage;
    check->state = &check->workspace->state;
    memcpy(check->limits, s_default_limits, sizeof(check->limits));
    return (ProtocolHardwareCheck){.context = check,
                                   .handle = handle_request,
                                   .start_configured = start_configured,
                                   .started = observe_start,
                                   .measure = read_measurement,
                                   .resistance = read_resistance};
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

static bool check_supply_window(AppHardwareCheck *check, float voltage_v)
{
    HardwareCheckState *state = check->state;
    bool supply_ok = voltage_v >= (float)check->limits[CHECK_BUS_MIN_MV] / 1000.0f &&
                     voltage_v <= (float)check->limits[CHECK_BUS_MAX_MV] / 1000.0f;
    if (check->report.stage != STAGE_STATIC || state->static_item == ITEM_VBUS)
    {
        ++state->voltage_samples;
        state->min_v = fminf(state->min_v, voltage_v);
        state->max_v = fmaxf(state->max_v, voltage_v);
        if (!supply_ok)
        {
            ++state->voltage_outside_samples;
            if (!isfinite(voltage_v))
            {
                ++state->voltage_invalid_samples;
            }
            check->report.items[ITEM_VBUS] = RESULT_FAIL;
        }
    }
    return supply_ok;
}

static void consume_sample(AppHardwareCheck *check, const HardwareCheckSample *sample)
{
    HardwareCheckState *state = check->state;
    if (state->have_cycles &&
        (sample->cycles - state->last_cycles > HARDWARE_CHECK_PERIOD_CYCLES * 3U / 2U ||
         sample->cycles == state->last_cycles))
    {
        if (check->report.stage != STAGE_STATIC)
        {
            AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
            return;
        }
        state->static_timing_fault = true;
    }
    state->last_cycles = sample->cycles;
    state->have_cycles = true;
    bool supply_ok = check_supply_window(check, sample->voltage_v);
    if (check->report.stage == STAGE_STATIC)
    {
        if (sample->powered || sample->epoch != state->base_epoch)
        {
            AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
            return;
        }
        AppHardwareCheck_StaticSample(check, sample);
        if (state->static_samples == HARDWARE_CHECK_STATIC_SAMPLES)
        {
            AppHardwareCheck_CompleteStaticItem(check);
        }
        return;
    }
    if (!supply_ok || sample->fault)
    {
        if (check->report.stage == STAGE_DRIVING && !BspEncoder_FrameValid(sample->frame))
        {
            check->report.items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        }
        AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
        return;
    }
    if (check->report.stage == STAGE_RESISTANCE ||
        (check->report.stage == STAGE_ARMED && !sample->powered &&
         sample->epoch == state->base_epoch))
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
            AppHardwareCheck_FinishDrive(check);
        }
        else if (check->report.stage != STAGE_DRIVING || !sample->stopping ||
                 sample->epoch != state->driven_epoch)
        {
            AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
        }
        return;
    }
    if (check->report.stage == STAGE_ARMED)
    {
        check->report.stage = STAGE_DRIVING;
        state->stage_ms = BspSystem_TimeMs();
    }
    AppHardwareCheck_DriveSample(check, sample);
}

static void poll_resistance_completion(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    if (!check->capturing || check->report.stage != STAGE_RESISTANCE ||
        !MotorStateMachine_IsStopped(&axis->state_machine))
    {
        return;
    }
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
        AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
    }
    else
    {
        state->base_epoch = axis->state_machine.epoch;
        check->report.stage = STAGE_ARMED;
        state->stage_ms = BspSystem_TimeMs();
    }
}

void AppHardwareCheck_Process(AppHardwareCheck *check)
{
    static const uint16_t s_stage_timeout_ms[] = {
        [STAGE_IDLE] = 8000U,
        [STAGE_STATIC] = 500U,
        [STAGE_ARMED] = 3000U,
        [STAGE_DRIVING] = 8000U,
        [STAGE_DONE] = 8000U,
        [STAGE_ABORTED] = 8000U,
        [STAGE_RESISTANCE] = 25000U,
    };
    if (!check->capturing)
    {
        return;
    }
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint32_t now = BspSystem_TimeMs();
    uint8_t stage = check->report.stage;
    uint32_t timeout_ms = stage < sizeof(s_stage_timeout_ms) / sizeof(s_stage_timeout_ms[0])
                              ? s_stage_timeout_ms[stage]
                              : 8000U;
    if (axis->parameters.revision != state->revision ||
        (stage != STAGE_STATIC && (check->overrun || now - state->stage_ms > timeout_ms)))
    {
        AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
        return;
    }
    if (stage == STAGE_STATIC && (check->overrun || now - state->stage_ms > timeout_ms))
    {
        state->static_timing_fault = true;
        check->read_index = check->write_index;
        check->overrun = false;
        state->have_cycles = false;
        AppHardwareCheck_CompleteStaticItem(check);
        return;
    }
    uint8_t ntc = stage != STAGE_STATIC || state->static_item == ITEM_NTC
                      ? temperature_result(check)
                      : RESULT_PASS;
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
        AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
        return;
    }
    uint32_t end = check->write_index;
    BspSystem_MemoryBarrier();
    while (check->read_index != end && check->capturing)
    {
        HardwareCheckSample sample =
            check->workspace->queue[check->read_index % HARDWARE_CHECK_QUEUE_SIZE];
        BspSystem_MemoryBarrier();
        ++check->read_index;
        consume_sample(check, &sample);
    }
    poll_resistance_completion(check);
}
