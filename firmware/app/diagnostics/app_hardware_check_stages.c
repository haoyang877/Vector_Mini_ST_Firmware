#include "app_hardware_check_internal.h"

#include <math.h>
#include <string.h>
#include "bsp_encoder.h"
#include "bsp_system.h"

/* 静态逐项检查、驱动轨迹跟踪与方向判定均运行于前台，使用空间优先。 */
#if defined(__CC_ARM)
#pragma O2
#pragma Ospace
#endif

typedef enum
{
    DRIVE_PHASE_CONTINUE,
    DRIVE_PHASE_WAIT,
    DRIVE_PHASE_ABORT
} DrivePhaseStatus;

static void accumulate(HardwareCheckNoiseWindow *window, int32_t centered_q4, bool first)
{
    float x = (float)centered_q4;
    if (first)
    {
        window->anchor = x;
    }
    x -= window->anchor;
    window->sum += x;
    window->squares += x * x;
}

static bool noise_passes(const AppHardwareCheck *check,
                         HardwareCheckNoiseWindow *window,
                         int32_t rms_limit_counts,
                         bool check_bias)
{
    float rms = AppHardwareCheck_ReadNoise(
        window, HARDWARE_CHECK_STATIC_SAMPLES, &window->mean_counts, &window->rms_counts);
    float bias = fabsf(window->mean_counts - 2048.0f);
    return rms < (float)rms_limit_counts &&
           (!check_bias || bias < (float)check->limits[CHECK_CURRENT_BIAS_COUNTS]);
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
    return hall->val.angle_rad / HARDWARE_CHECK_TWO_PI_F;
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

void AppHardwareCheck_StaticSample(AppHardwareCheck *check, const HardwareCheckSample *sample)
{
    HardwareCheckState *state = check->state;
    unsigned item = state->static_item;
    if (item <= ITEM_IBUS)
    {
        accumulate(&state->noise[item],
                   (int32_t)sample->current_q4[item] - 8192,
                   state->static_samples == 0U);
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
            if (delta > HARDWARE_CHECK_ROTOR_COUNTS / 2)
            {
                delta -= HARDWARE_CHECK_ROTOR_COUNTS;
            }
            else if (delta < -HARDWARE_CHECK_ROTOR_COUNTS / 2)
            {
                delta += HARDWARE_CHECK_ROTOR_COUNTS;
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
            accumulate(&state->noise[4U + i],
                       4 * ((int32_t)sample->hall[i] - 2048),
                       state->static_samples == 0U);
        }
        if (state->hall_calibrated && state->static_samples % (FOC_FREQ / 1000U) == 0U)
        {
            track_angle(&state->hall_rest, hall_turns(state, sample), sample->cycles);
        }
    }
    ++state->static_samples;
}

static void finish_static(AppHardwareCheck *check)
{
    MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint8_t *items = check->report.items;
    if (check->mode == 1U || items[ITEM_NTC] != RESULT_PASS)
    {
        AppHardwareCheck_EndCheck(
            check,
            items[ITEM_NTC] == RESULT_UNTESTED || check->mode != 1U ? STAGE_ABORTED : STAGE_DONE);
        return;
    }
    for (unsigned i = ITEM_IA; i <= ITEM_HALL_STATIC; ++i)
    {
        if (items[i] != RESULT_PASS && items[i] != RESULT_ABSENT)
        {
            AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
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
            AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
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
void AppHardwareCheck_CompleteStaticItem(AppHardwareCheck *check)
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
        state->jitter_turns[0] = (float)(span + 2) / HARDWARE_CHECK_ROTOR_COUNTS;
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
            2.0f / (HARDWARE_CHECK_TWO_PI_F *
                    fmaxf(1.0f, fminf(state->hall.sin_amp, state->hall.cos_amp)));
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
    AppHardwareCheck_FreezeMeasurement(check, (uint8_t)item);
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

void AppHardwareCheck_FinishDrive(AppHardwareCheck *check)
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
            directions[leg] = measure_direction(track, state->jitter_turns[sensor]);
            check->report.directions |= (uint8_t)(directions[leg] << (4U * sensor + 2U * leg));
            uint32_t forward = track->forward_windows;
            uint32_t backward = track->backward_windows;
            uint32_t agreed = directions[leg] == 1U ? forward : backward;
            unsigned expected = (state->first_sign > 0) != (leg != 0U) ? 1U : 2U;
            uint32_t windows = forward + backward;
            bool insufficient =
                sensor == 1U ? agreed * 1000U <= windows * check->limits[CHECK_HALL_TREND_PERMILLE]
                             : agreed * 3000U < windows * check->limits[CHECK_MOTOR_TREND_PER_3000];
            if (directions[leg] != 0U && directions[leg] != 3U &&
                ((sensor == 0U && directions[leg] != expected) || insufficient))
            {
                *item = RESULT_FAIL;
            }
        }
        if (*item != RESULT_FAIL && directions[0] != 0U && directions[1] != 0U &&
            directions[0] != 3U && directions[1] != 3U)
        {
            *item = directions[0] != directions[1] ? RESULT_PASS : RESULT_FAIL;
        }
    }
    /* 电机角必须与三相开环命令同向；霍尔只验证自身趋势，不作安装方向关联验收。 */
    AppHardwareCheck_EndCheck(check, STAGE_DONE);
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
    state->stable_windows = fabsf(fabsf(warmup->travel_turns) - expected) <= 0.2f * expected
                                ? state->stable_windows + 1U
                                : 0U;
    memset(warmup, 0, sizeof(*warmup));
    return state->stable_windows >= 2U && cycles - state->warmup_begin_cycles >= AT32_CORE_HZ / 2U;
}

static void reset_settle(HardwareCheckState *state)
{
    memset(state->settle, 0, sizeof(state->settle));
    state->settled_samples = 0U;
}

static bool validate_drive_sensors(AppHardwareCheck *check, const HardwareCheckSample *sample)
{
    HardwareCheckState *state = check->state;
    uint8_t *items = check->report.items;
    bool valid = true;
    if (!BspEncoder_FrameValid(sample->frame))
    {
        items[ITEM_ROTOR_DRIVE] = RESULT_FAIL;
        valid = false;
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
                valid = false;
            }
        }
    }
    return valid;
}

static DrivePhaseStatus advance_drive_phase(AppHardwareCheck *check,
                                            const HardwareCheckSample *sample,
                                            int sign,
                                            float rotor)
{
    HardwareCheckState *state = check->state;
    if (sign == 0)
    {
        if (state->warmup_frequency_hz != 0.0f)
        {
            memset(state->path, 0, sizeof(state->path));
            reset_settle(state);
        }
        state->warmup_frequency_hz = 0.0f;
        return state->first_sign == 0 ? DRIVE_PHASE_WAIT : DRIVE_PHASE_CONTINUE;
    }
    if (state->first_sign == 0)
    {
        state->first_sign = sign;
    }
    if (sign != state->first_sign && state->leg == 0U)
    {
        if (state->settled_samples < FOC_FREQ / 25U)
        {
            return DRIVE_PHASE_ABORT;
        }
        state->leg = 1U;
    }
    if (state->leg == 1U && sign == state->first_sign)
    {
        return DRIVE_PHASE_ABORT;
    }
    if (sign == state->first_sign && state->settled_samples != 0U)
    {
        reset_settle(state);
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
                                                 check->axis->configuration.model.motor_pole_pairs);
        if (!state->rotation_ready)
        {
            return DRIVE_PHASE_WAIT;
        }
    }
    return DRIVE_PHASE_CONTINUE;
}

static bool update_drive_tracking(AppHardwareCheck *check,
                                  const HardwareCheckSample *sample,
                                  int sign,
                                  float rotor,
                                  float hall,
                                  bool hall_tick)
{
    const MotorAxis *axis = check->axis;
    HardwareCheckState *state = check->state;
    uint8_t *items = check->report.items;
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
            return false;
        }
    }
    if (sign == 0)
    {
        if (state->first_sign != 0 && state->leg == 0U)
        {
            if (state->settle[0].max_turns - state->settle[0].min_turns > state->jitter_turns[0])
            {
                reset_settle(state);
            }
            else if (updated[0] == 1 && state->settle[0].samples >= 2U)
            {
                state->settled_samples += FOC_FREQ / 20U;
            }
        }
        return true;
    }

    ++state->leg_samples[state->leg];
    float speed = fabsf(sample->frequency_hz) / (float)axis->configuration.model.motor_pole_pairs;
    for (unsigned sensor = 0U; sensor < 2U; ++sensor)
    {
        if (updated[sensor] != 1)
        {
            continue;
        }
        HardwareCheckAngleTrack *track = &tracks[sensor];
        float margin = state->jitter_turns[sensor];
        float axis_speed = sensor == 0U ? speed : speed / axis->configuration.preset->gear_ratio;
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
    return true;
}

void AppHardwareCheck_DriveSample(AppHardwareCheck *check, const HardwareCheckSample *sample)
{
    if (!validate_drive_sensors(check, sample))
    {
        AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
        return;
    }
    HardwareCheckState *state = check->state;
    int sign = (sample->frequency_hz > 0.0f) - (sample->frequency_hz < 0.0f);
    bool hall_tick = state->drive_samples++ % (FOC_FREQ / 1000U) == 0U;
    float rotor = (float)(sample->frame >> 11U) / HARDWARE_CHECK_ROTOR_COUNTS;
    if (check->axis->configuration.device.encoder.reverse != 0U)
    {
        rotor = -rotor;
    }
    float hall = hall_tick && state->hall_calibrated ? hall_turns(state, sample) : NAN;
    DrivePhaseStatus phase = advance_drive_phase(check, sample, sign, rotor);
    if (phase == DRIVE_PHASE_ABORT ||
        (phase == DRIVE_PHASE_CONTINUE &&
         !update_drive_tracking(check, sample, sign, rotor, hall, hall_tick)))
    {
        AppHardwareCheck_EndCheck(check, STAGE_ABORTED);
    }
    /* 趋势异常只锁存本项失败，继续取得其他项证据；原码/故障等保护仍立即中止。 */
}
