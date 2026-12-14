#include "motor_control.h"
#include <float.h>
#include <math.h>
#include <string.h>

#include "application_config.h"
#include "motor_fault.h"
#include "flux_observer.h"
#include "speed_control.h"
#include "axis_config.h"
#include "control_math.h"
#include "position_control.h"
#include "position_otg.h"

/* 控制执行核心独占外环状态；调用方传入配置和运行对象，不反查APP生命周期。
 * 调用顺序、数学与故障发布保持原核心合同，不接管功率使能或参数事务。 */

/* 外环与前台轨迹规划在 AT32 使用空间优先；20 kHz 快环 MotorControl_Step 保持 -Otime。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma push
#pragma O2
#pragma Ospace
#endif

/* 轴记录生效时沿用更严格的机械速度上限。 */
static float position_mode_maximum_speed(const MotorConfiguration *configuration)
{
    float maximum_speed = configuration->application.position_maximum_speed_rad_s;
    if (configuration->application.axis_profile.magic != 0U &&
        maximum_speed > configuration->application.axis_profile.maximum_speed_rad_s)
    {
        maximum_speed = configuration->application.axis_profile.maximum_speed_rad_s;
    }
    return maximum_speed;
}

#define ROLL_HOLD_CONFIRM_TICKS (CASCADE_POSITION_LOOP_FREQ / 20U) /* 50 ms */
#define ROLL_INERTIA_GAIN_A_PER_RAD_S2 (0.57f / 0.55f)

#if MOTOR_POSITION_STOP_SHAPER_ENABLED
/** @brief 延迟参考抽头（权重以 1/16 计，节省只读表尺寸）。 */
typedef struct
{
    uint16_t delay_samples;
    uint8_t weight_16;
} PositionStopShaperTap;

static const PositionStopShaperTap s_yaw_stop_taps[] = {{YAW_STOP_SHAPER_HALF_SAMPLES, 8U},
                                                        {2U * YAW_STOP_SHAPER_HALF_SAMPLES, 4U}};

static const PositionStopShaperTap s_pitch_stop_taps[] = {
    {PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 2U},
    {2U * PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 1U},
    {PITCH_STOP_SHAPER_LOW_HALF_SAMPLES, 2U},
    {PITCH_STOP_SHAPER_LOW_HALF_SAMPLES + PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 4U},
    {PITCH_STOP_SHAPER_LOW_HALF_SAMPLES + 2U * PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 2U},
    {2U * PITCH_STOP_SHAPER_LOW_HALF_SAMPLES, 1U},
    {2U * PITCH_STOP_SHAPER_LOW_HALF_SAMPLES + PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES, 2U},
    {POSITION_STOP_SHAPER_MAX_DELAY_SAMPLES, 1U}};

static const PositionOtgReference *stop_shaper_sample(const PositionStopShaper *shaper,
                                                      unsigned capacity,
                                                      unsigned age,
                                                      const PositionOtgReference *rest)
{
    unsigned index = shaper->write_index;
    return shaper->count >= age ? &shaper->history[(index >= age ? index : index + capacity) - age]
                                : rest;
}

static __attribute__((noinline)) void shape_position_stop(PositionStopShaper *shaper,
                                                          MotorJointType joint,
                                                          bool moving,
                                                          PositionOtgReference *reference)
{
    if (!shaper->armed)
    {
        if (moving || reference->speed_rad_s != 0.0f)
        {
            return;
        }
        shaper->armed = true;
    }
    bool pitch = joint == MOTOR_JOINT_PITCH;
    const PositionStopShaperTap *taps = pitch ? s_pitch_stop_taps : s_yaw_stop_taps;
    unsigned tap_count = pitch ? 8U : 2U;
    unsigned delay_samples = taps[tap_count - 1U].delay_samples;
    unsigned capacity = delay_samples + 1U;
    if (moving)
    {
        shaper->tail_ticks = delay_samples * POSITION_STOP_SHAPER_SAMPLE_TICKS + 1U;
    }
    else if (shaper->tail_ticks == 0U || --shaper->tail_ticks == 0U)
    {
        shaper->rest_position_rad = reference->position_rad;
        shaper->write_index = shaper->count = shaper->sample_phase = 0U;
        return;
    }
    PositionOtgReference raw = *reference;
    PositionOtgReference rest = {shaper->rest_position_rad, 0.0f, 0.0f};
    unsigned phase = shaper->sample_phase;
    float fraction = (float)phase * (1.0f / (float)POSITION_STOP_SHAPER_SAMPLE_TICKS);
    for (unsigned i = 0U; i < tap_count; ++i)
    {
        unsigned delay = taps[i].delay_samples;
        float weight = (float)taps[i].weight_16 * 0.0625f;
        const PositionOtgReference *next = stop_shaper_sample(shaper, capacity, delay, &rest);
        const PositionOtgReference *prev =
            phase == 0U ? next : stop_shaper_sample(shaper, capacity, delay + 1U, &rest);
        const float *raw_p = &raw.position_rad;
        const float *prev_p = &prev->position_rad;
        const float *next_p = &next->position_rad;
        float *out_p = &reference->position_rad;
        for (unsigned axis = 0U; axis < 3U; ++axis)
        {
            out_p[axis] +=
                weight * (prev_p[axis] - raw_p[axis] + fraction * (next_p[axis] - prev_p[axis]));
        }
    }
    if (phase == 0U)
    {
        unsigned index = shaper->write_index;
        shaper->history[index] = raw;
        shaper->write_index = index + 1U == capacity ? 0U : index + 1U;
        if (shaper->count < capacity)
        {
            ++shaper->count;
        }
    }
    shaper->sample_phase = phase + 1U == POSITION_STOP_SHAPER_SAMPLE_TICKS ? 0U : phase + 1U;
}
#endif

/* OUTER_RUNTIME_BEGIN
 * 慢拍外环：位置级联与速度 PI 在外环执行上下文运行，是位置/速度
 * 外环输出的唯一写者；20 kHz 快环只读取 motor_state.iq_target_a。 */

void MotorOuterLoop_RequestReset(MotorOuterLoop *outer)
{
    outer->reset_requested = true;
    outer->ready = false;
}

bool MotorOuterLoop_IsReady(const MotorOuterLoop *outer)
{
    return outer->ready;
}

static __attribute__((noinline)) void fail_outer_loop(MotorOuterLoop *outer, MotorControlState *m)
{
    MotorFault_Report(m, MOTOR_FAULT_INVALID_PARAMETERS);
    m->id_target_a = m->iq_target_a = 0.0f;
    outer->ready = false;
}

static __attribute__((noinline)) void step_position_outer(MotorOuterLoop *outer,
                                                          const MotorConfiguration *configuration,
                                                          MotorControlState *m,
                                                          bool position_speed_pll,
                                                          float position,
                                                          float speed)
{
    const MotorApplicationConfig *app = &configuration->application;
    const MotorAxisPreset *preset = configuration->preset;
    bool is_roll = preset != NULL && preset->joint == MOTOR_JOINT_ROLL;
    PositionOtg *otg = &outer->position_otg;
    float accel_lim = fminf(app->position_acceleration_rad_s2, app->position_deceleration_rad_s2);
    PositionOtgLimits limits = {position_mode_maximum_speed(configuration),
                                accel_lim,
                                accel_lim / POSITION_OTG_ACCEL_RISE_TIME_S};
    bool ok = isfinite(app->position_acceleration_rad_s2) &&
              isfinite(app->position_deceleration_rad_s2) && accel_lim > 0.0f &&
              isfinite(limits.jerk_rad_s3) && isfinite(app->speed_limit_rad_s) &&
              app->speed_limit_rad_s > 0.0f;
    if (ok && !otg->initialized)
    {
        ok = PositionOtg_Reset(otg, (PositionOtgReference){position, speed, 0.0f});
    }
    ok = ok && PositionOtg_SetTarget(otg, m->position_target_rad, limits) &&
         PositionOtg_Sample(otg, CASCADE_POSITION_LOOP_TS_S);
    PositionOtgReference reference = otg->reference;
#if MOTOR_POSITION_STOP_SHAPER_ENABLED
    if (ok && preset != NULL &&
        (preset->joint == MOTOR_JOINT_PITCH || preset->joint == MOTOR_JOINT_YAW))
    {
        shape_position_stop(
            &outer->stop_shaper, preset->joint, otg->has_plan && !otg->finished, &reference);
    }
#endif
    if (!ok || (!m->host_position_unlimited && app->axis_profile.magic != 0U &&
                !MotorAxisProfile_TargetWithinBounds(&app->axis_profile, reference.position_rad)))
    {
        fail_outer_loop(outer, m);
        return;
    }

    float torque_per_amp =
        1.5f * (float)configuration->model.motor_pole_pairs * configuration->model.motor_flux_wb;
    float friction_a = is_roll && torque_per_amp > 0.0f && isfinite(torque_per_amp)
                           ? preset->damper_torque_nm / torque_per_amp
                           : 0.0f;
    float inertia_gain =
        is_roll ? ROLL_INERTIA_GAIN_A_PER_RAD_S2
                : (app->speed_feedforward.enabled && app->speed_feedforward.gain_a_per_rad_s2 > 0.0f
                       ? app->speed_feedforward.gain_a_per_rad_s2
                       : 0.0f);
    outer->cascade_config = (PositionCascadeConfig){
        .update_period_s = CASCADE_POSITION_LOOP_TS_S,
        .hold_confirm_ticks =
            (is_roll && otg->finished && otg->target_rad == m->position_target_rad)
                ? ROLL_HOLD_CONFIRM_TICKS
                : 0U,
        .target_position = reference.position_rad,
        .reference_speed_rad_s = reference.speed_rad_s,
        .reference_acceleration_rad_s2 = reference.acceleration_rad_s2,
        .position_error_window = app->position_error_window_rad,
        .velocity_filter_hz = is_roll
                                  ? ROLL_POSITION_VELOCITY_FILTER_HZ
                                  : (position_speed_pll ? 0.0f : POSITION_SERVO_VELOCITY_FILTER_HZ),
        .maximum_speed = limits.speed_rad_s,
        .speed_limit_rad_s = is_roll ? app->speed_limit_rad_s : limits.speed_rad_s,
        .position_kp = app->cascade_position_kp,
        .position_kd = app->cascade_position_kd,
        .speed_kp = app->speed_kp,
        .speed_ki = app->speed_ki,
        .current_limit_a = app->current_limit_a,
        .friction_current_a = friction_a,
        .inertia_gain_a_per_rad_s2 = inertia_gain};

    PositionCascadeControlOutput output;
    if (!PositionCascade_UpdateControl(
            &outer->cascade, &outer->cascade_config, position, speed, &output) ||
        !isfinite(output.iq_reference))
    {
        fail_outer_loop(outer, m);
        return;
    }
    m->id_target_a = 0.0f;
    m->iq_target_a = fminf(fmaxf(output.iq_reference, -app->current_limit_a), app->current_limit_a);
    m->position_reference_rad = output.position_reference;
    m->speed_ramped_rad_s = output.speed_reference;
    m->position_velocity_filtered_rad_s = output.speed_feedback_rad_s;
    m->position_target_reached = otg->finished && otg->target_rad == m->position_target_rad &&
                                 output.target_reached
#if MOTOR_POSITION_STOP_SHAPER_ENABLED
                                 && outer->stop_shaper.tail_ticks == 0U
#endif
        ;
    m->position_trajectory_speed_rad_s = reference.speed_rad_s;
    m->position_trajectory_acceleration_rad_s2 = reference.acceleration_rad_s2;
    outer->ready = true;
}

/* 外环慢拍：位置级联与速度 PI 直接执行并发布电流参考，契约见 motor_control.h。 */
void MotorOuterLoop_SlowTick(MotorOuterLoop *outer,
                             const MotorConfiguration *configuration,
                             MotorControlState *m,
                             PiController *pi,
                             EncoderState *encoder)
{
    bool active =
        m->control_mode == MOTOR_CONTROL_POSITION || m->control_mode == MOTOR_CONTROL_SPEED;
    if (m->control_mode != outer->mode)
    {
        MotorOuterLoop_RequestReset(outer);
        outer->mode = m->control_mode;
        if (active)
        {
            m->id_target_a = m->iq_target_a = 0.0f;
        }
    }
    if (outer->reset_requested)
    {
        memset(&outer->position_otg, 0, sizeof(outer->position_otg));
#if MOTOR_POSITION_STOP_SHAPER_ENABLED
        outer->stop_shaper.armed = false;
        outer->stop_shaper.tail_ticks = outer->stop_shaper.count = 0U;
#endif
        PositionCascade_Reset(&outer->cascade);
        SpeedFeedforward_Reset(&outer->speed_feedforward);
        outer->reset_requested = false;
    }
    if (!active || m->fault_code != MOTOR_FAULT_NONE)
    {
        SpeedFeedforward_Reset(&outer->speed_feedforward);
        outer->ready = false;
        return;
    }

    const MotorApplicationConfig *app = &configuration->application;
    float position = Encoder_GetMechPos(encoder);
    bool position_speed_pll =
        m->control_mode == MOTOR_CONTROL_POSITION && encoder->speed_pll_hz > 0.0f &&
        (configuration->preset != NULL ? configuration->preset->joint != MOTOR_JOINT_ROLL
                                       : app->axis_profile.magic == 0U);
    float speed = (m->control_mode == MOTOR_CONTROL_SPEED || position_speed_pll)
                      ? Encoder_GetMechVel(encoder)
                      : Encoder_GetMechVelContinuous(encoder);
    bool valid = isfinite(speed) && app->current_limit_a > 0.0f &&
                 (m->control_mode == MOTOR_CONTROL_SPEED
                      ? isfinite(m->speed_target_rad_s)
                      : (m->host_position_unlimited
                             ? (app->axis_profile_valid && isfinite(position) &&
                                isfinite(m->position_target_rad))
                             : MotorAxisProfile_AllowsPosition(&app->axis_profile,
                                                               app->axis_profile_valid,
                                                               position,
                                                               m->position_target_rad)));
    if (!valid)
    {
        fail_outer_loop(outer, m);
        PositionCascade_Reset(&outer->cascade);
        SpeedFeedforward_Reset(&outer->speed_feedforward);
        return;
    }

    if (m->control_mode == MOTOR_CONTROL_POSITION)
    {
        step_position_outer(outer, configuration, m, position_speed_pll, position, speed);
    }
    else
    {
        outer->ready = SpeedControl_UpdateOuter(
            configuration, m, pi, &outer->speed_feedforward, speed, app->current_limit_a);
        if (!outer->ready)
        {
            fail_outer_loop(outer, m);
            SpeedFeedforward_Reset(&outer->speed_feedforward);
        }
    }
}
/* OUTER_RUNTIME_END */

#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma pop
#endif

#if !MOTOR_FIVE_PROTECTIONS_ENABLED
static inline bool roll_phase_overcurrent_tripped(const MotorConfiguration *configuration,
                                                  const FocState *foc,
                                                  MotorControlState *motor)
{
    const MotorAxisPreset *preset = configuration->preset;
    if (motor->control_mode == MOTOR_CONTROL_POSITION && preset != NULL &&
        preset->joint == MOTOR_JOINT_ROLL &&
        (fabsf(foc->phase_current_a.a) > ROLL_POSITION_PHASE_CURRENT_LIMIT_A ||
         fabsf(foc->phase_current_a.b) > ROLL_POSITION_PHASE_CURRENT_LIMIT_A ||
         fabsf(foc->phase_current_a.c) > ROLL_POSITION_PHASE_CURRENT_LIMIT_A))
    {
        if (motor->roll_phase_overlimit_ticks < ROLL_POSITION_PHASE_OVERLIMIT_TICKS)
        {
            ++motor->roll_phase_overlimit_ticks;
        }
        if (motor->roll_phase_overlimit_ticks == ROLL_POSITION_PHASE_OVERLIMIT_TICKS)
        {
            MotorFault_Report(motor, MOTOR_FAULT_OVERCURRENT);
            return true;
        }
    }
    else
    {
        motor->roll_phase_overlimit_ticks = 0U;
    }
    return false;
}
#endif

static inline bool open_loop_inputs_valid(const MotorConfiguration *configuration,
                                          const MotorControlState *motor)
{
    return isfinite(motor->open_loop_frequency_hz) &&
           fabsf(motor->open_loop_frequency_hz) <=
               MotorConfiguration_OpenLoopLimitHz(configuration,
                                                  MOTOR_OPEN_LOOP_MAX_ELECTRICAL_HZ) &&
           isfinite(motor->open_loop_angle_rad) && motor->open_loop_angle_rad >= 0.0f &&
           motor->open_loop_angle_rad < _2PI;
}

/* 模式只选择角度来源、控制律与参考，共用Foc_Step负责所有调制和PWM。 */
MotorTaskResult MotorControl_Step(const MotorConfiguration *configuration,
                                  FocState *foc,
                                  MotorControlState *motor,
                                  EncoderState *encoder,
                                  FluxObserverState *observer)
{
    float phase, velocity;
    float d_reference = motor->id_target_a;
    float q_reference = motor->iq_target_a;
    FocControlLaw law = FOC_CONTROL_CURRENT;
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    if (roll_phase_overcurrent_tripped(configuration, foc, motor))
    {
        return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
    }
#endif
    switch (motor->control_mode)
    {
    case MOTOR_CONTROL_CURRENT:
        if (motor->uses_sensorless_feedback)
        {
            phase = FluxObserver_GetElecPhase(observer);
            velocity = FluxObserver_GetElecVel(observer);
        }
        else
        {
            phase = Encoder_GetElecPhase(encoder);
            velocity = Encoder_GetElecVel(encoder);
        }
        break;
    case MOTOR_CONTROL_SPEED:
    case MOTOR_CONTROL_POSITION:
        phase = Encoder_GetElecPhase(encoder);
        velocity = Encoder_GetElecVel(encoder);
        break;
    case MOTOR_CONTROL_VQ:
        if (!Encoder_IsOnline(encoder))
        {
            MotorFault_Report(motor, MOTOR_FAULT_ENCODER);
            return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
        }
        if ((Encoder_GetCalibrationFlag(&configuration->device.encoder) & ENC_CALIB_ALL) !=
            ENC_CALIB_ALL)
        {
            MotorFault_Report(motor, MOTOR_FAULT_ENCODER_NOT_CALIBRATED);
            return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
        }
        motor->id_target_a = motor->iq_target_a = 0.0f;
        phase = Encoder_GetElecPhase(encoder);
        velocity = Encoder_GetElecVel(encoder);
        d_reference = 0.0f;
        q_reference = motor->vq_target_v;
        law = FOC_CONTROL_ID_VQ;
        break;
    case MOTOR_CONTROL_OPEN_VOLTAGE:
    case MOTOR_CONTROL_OPEN_CURRENT:
        if (!open_loop_inputs_valid(configuration, motor))
        {
            MotorFault_Report(motor, MOTOR_FAULT_INVALID_PARAMETERS);
            return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
        }
        phase = motor->open_loop_angle_rad;
        velocity = _2PI * motor->open_loop_frequency_hz;
        if (motor->control_mode == MOTOR_CONTROL_OPEN_VOLTAGE)
        {
            law = FOC_CONTROL_VOLTAGE;
            d_reference = motor->vd_target_v;
            q_reference = motor->vq_target_v;
        }
        break;
    default:
        return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
    }
    Foc_Step(configuration, foc, motor, law, phase, velocity, d_reference, q_reference);
    if (MotorControlMode_IsOpenLoop(motor->control_mode) && motor->fault_code == MOTOR_FAULT_NONE)
    {
        /* 200Hz上限保证每拍小于一圈；保持正/负频率连续，不做无界归一化。 */
        float next = phase + velocity * FOC_TS_S;
        if (next >= _2PI)
        {
            next -= _2PI;
        }
        if (next < 0.0f)
        {
            next += _2PI;
        }
        motor->open_loop_angle_rad = next;
    }
    return (MotorTaskResult){MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
}
