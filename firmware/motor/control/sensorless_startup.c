#include "sensorless_startup.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "motor_fault.h"
#include "speed_control.h"
#include "pi_controller.h"
#include "application_config.h"
#include "control_math.h"

/* 无感启动序列：对准(ALIGN) → 开环强拖(OPEN_LOOP) → 速度锁定(SPEED_LOCK) → 角度交接(HANDOFF) →
 * 观测器闭环(CLOSED_LOOP)。观测器算法在 flux_observer.{c,h}，本文件仅编排控制流与安全门限。 */

void SensorlessStartup_Reset(SensorlessStartupState *startup)
{
    memset(startup, 0, sizeof(*startup));
    startup->state = SENSORLESS_STARTUP_IDLE;
    startup->direction = 1.0f;
    startup->speed_pi_output_max = 1.0f;
}

/* SENSORLESS_RUNTIME_BEGIN
 * 无感速度任务区：对准→开环→速度锁定→角度交接→闭环，与编码器标定模式共享。
 * 离线测试按本标记切取源码，标记文字不得修改。 */

#define STARTUP_TICKS(sec) ((uint32_t)((sec) * (float)FOC_FREQ))

static const MotorStartupTuning s_default_tuning = {SENSORLESS_ENCODER_CALIB_ALIGN_CURRENT_A,
                                                    SENSORLESS_ENCODER_CALIB_STARTUP_IQ_A,
                                                    SENSORLESS_ENCODER_CALIB_STARTUP_IQ_RAMP_TIME_S,
                                                    0.05f};

static float angle_diff_rad(float target_rad, float source_rad)
{
    float delta_rad = target_rad - source_rad;
    return delta_rad > _PI ? delta_rad - _2PI : (delta_rad < -_PI ? delta_rad + _2PI : delta_rad);
}

static bool observer_usable(const FluxObserverState *observer)
{
    return isfinite(observer->electrical_angle_rad) &&
           isfinite(observer->electrical_velocity_rad_s) &&
           Math_Abs(observer->electrical_velocity_rad_s) <= SENSORLESS_OBSERVER_MAX_ELEC_VEL_RAD_S;
}

static float startup_current_limit_a(const MotorConfiguration *configuration)
{
    float limit_a = configuration->application.current_limit_a;
    return configuration->preset == NULL
               ? limit_a
               : fminf(limit_a, configuration->model.calibration_current_a);
}

static float ramp_fraction(uint32_t ticks, float duration_s)
{
    return Math_Constrain((float)ticks * FOC_TS_S / duration_s, 0.0f, 1.0f);
}

static __attribute__((noinline)) void rotate_dq(
    float d_value, float q_value, float sin_angle, float cos_angle, float *d_out, float *q_out)
{
    *d_out = d_value * cos_angle + q_value * sin_angle;
    *q_out = -d_value * sin_angle + q_value * cos_angle;
}

static void configure_speed_pi(float speed_kp,
                               const SensorlessStartupState *startup,
                               PiController *speed_controller)
{
    PiController_Configure(
        speed_controller, speed_kp, 0.5f, SPEED_LOOP_TS_S, -1.0f, startup->speed_pi_output_max);
}

static float update_speed_loop(const MotorConfiguration *configuration,
                               float speed_kp,
                               MotorControlState *motor,
                               PiController *speed_controller,
                               SensorlessStartupState *startup,
                               float observer_mech_vel_rad_s)
{
    if (++startup->speed_loop_ticks >= SPEED_LOOP_DIVIDER)
    {
        startup->speed_feedback_rad_s += SENSORLESS_SPEED_FEEDBACK_LPF_ALPHA *
                                         (observer_mech_vel_rad_s - startup->speed_feedback_rad_s);
        SpeedControl_UpdateRamp(configuration, motor);
        configure_speed_pi(speed_kp, startup, speed_controller);
        PiController_Run(
            speed_controller, motor->speed_ramped_rad_s, startup->speed_feedback_rad_s);
        startup->speed_loop_ticks = 0U;
    }
    return Math_Constrain(speed_controller->output, -1.0f, startup->speed_pi_output_max) *
           startup_current_limit_a(configuration);
}

static __attribute__((noinline)) void begin_handoff(const MotorConfiguration *configuration,
                                                    float speed_kp,
                                                    MotorControlState *motor,
                                                    PiController *speed_controller,
                                                    FluxObserverState *observer,
                                                    SensorlessStartupState *startup,
                                                    float pole_pairs)
{
    float phase_sin;
    float phase_cos;
    float observer_iq_a;
    startup->handoff_phase_delta_rad =
        angle_diff_rad(startup->open_loop_angle_rad, FluxObserver_GetElecPhase(observer));
    Math_SinCos(startup->handoff_phase_delta_rad, &phase_sin, &phase_cos);
    rotate_dq(motor->id_target_a,
              motor->iq_target_a,
              -phase_sin,
              phase_cos,
              &startup->handoff_id_reference_a,
              &observer_iq_a);
    startup->speed_feedback_rad_s = startup->lock_speed_feedback_rad_s / pole_pairs;
    motor->speed_ramped_rad_s = startup->speed_feedback_rad_s;
    startup->speed_loop_ticks = 0U;
    PiController_Reset(speed_controller);
    configure_speed_pi(speed_kp, startup, speed_controller);
    PiController_TrackOutput(speed_controller,
                             Math_Constrain(observer_iq_a / startup_current_limit_a(configuration),
                                            -1.0f,
                                            startup->speed_pi_output_max));
    startup->state = SENSORLESS_STARTUP_HANDOFF;
    startup->state_ticks = 0U;
}

/* 阶段 2（OPEN_LOOP）：开环电角加速并斜坡抬升 Iq，达到目标电角速度后转入 SPEED_LOCK。 */
static void step_open_loop(const MotorStartupTuning *tuning,
                           float target_elec_vel_rad_s,
                           float startup_id_a,
                           MotorControlState *motor,
                           SensorlessStartupState *startup,
                           float *elec_phase_rad_out,
                           float *elec_vel_rad_s_out)
{
    if (Math_Abs(startup->open_loop_velocity_rad_s) < target_elec_vel_rad_s)
    {
        startup->open_loop_velocity_rad_s = Math_Constrain(
            startup->open_loop_velocity_rad_s +
                startup->direction *
                    (target_elec_vel_rad_s / SENSORLESS_ENCODER_CALIB_STARTUP_RAMP_TIME_S) *
                    FOC_TS_S,
            -target_elec_vel_rad_s,
            target_elec_vel_rad_s);
    }
    float iq_ramp_ratio = ramp_fraction(++startup->open_loop_ticks, tuning->startup_iq_ramp_time_s);
    startup->open_loop_angle_rad = Math_NormalizeAngle(
        startup->open_loop_angle_rad + startup->open_loop_velocity_rad_s * FOC_TS_S);
    motor->id_target_a = startup_id_a;
    motor->iq_target_a =
        startup->direction *
        (SENSORLESS_ENCODER_CALIB_STARTUP_IQ_INITIAL_A +
         (tuning->startup_iq_a - SENSORLESS_ENCODER_CALIB_STARTUP_IQ_INITIAL_A) * iq_ramp_ratio);
    *elec_phase_rad_out = startup->open_loop_angle_rad;
    *elec_vel_rad_s_out = startup->open_loop_velocity_rad_s;
    if (Math_Abs(*elec_vel_rad_s_out) >= target_elec_vel_rad_s)
    {
        startup->state = SENSORLESS_STARTUP_SPEED_LOCK;
        startup->state_ticks = 0U;
        startup->open_loop_ticks = 0U;
        startup->lock_ticks = 0U;
    }
}

/* 阶段 3（SPEED_LOCK）：维持恒速开环强拖，等待磁链观测器速度连续锁稳；超时报无感故障。 */
static bool step_speed_lock(const MotorConfiguration *configuration,
                            const MotorStartupTuning *tuning,
                            float startup_id_a,
                            float pole_pairs,
                            MotorControlState *motor,
                            PiController *speed_controller,
                            FluxObserverState *observer,
                            SensorlessStartupState *startup,
                            float *elec_phase_rad_out,
                            float *elec_vel_rad_s_out)
{
    startup->open_loop_angle_rad = Math_NormalizeAngle(
        startup->open_loop_angle_rad + startup->open_loop_velocity_rad_s * FOC_TS_S);
    startup->state_ticks++;
    motor->id_target_a = startup_id_a;
    motor->iq_target_a = startup->direction * tuning->startup_iq_a;
    *elec_phase_rad_out = startup->open_loop_angle_rad;
    *elec_vel_rad_s_out = startup->open_loop_velocity_rad_s;
    float observer_elec_vel_rad_s = FluxObserver_GetElecVel(observer);
    startup->lock_speed_feedback_rad_s =
        startup->state_ticks == 1U
            ? observer_elec_vel_rad_s
            : startup->lock_speed_feedback_rad_s +
                  SENSORLESS_ENCODER_CALIB_SPEED_LOCK_FILTER_ALPHA *
                      (observer_elec_vel_rad_s - startup->lock_speed_feedback_rad_s);
    bool locked = startup->lock_speed_feedback_rad_s * (*elec_vel_rad_s_out) > 0.0f &&
                  Math_Abs(startup->lock_speed_feedback_rad_s - (*elec_vel_rad_s_out)) <=
                      Math_Abs(*elec_vel_rad_s_out) * SENSORLESS_ENCODER_CALIB_OBSERVER_LOCK_RATIO;
    startup->lock_ticks = locked ? startup->lock_ticks + 1U : 0U;
    if (startup->lock_ticks >= STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_SPEED_LOCK_TIME_S))
    {
        begin_handoff(configuration,
                      tuning->speed_kp,
                      motor,
                      speed_controller,
                      observer,
                      startup,
                      pole_pairs);
        return true;
    }
    return startup->state_ticks < STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_LOCK_TIMEOUT_S);
}

/* 阶段 4（HANDOFF）：线性平滑消去开环角与观测器角偏差，同步旋转 d/q 电流参考与电流环积分防冲击。 */
static void step_handoff(const MotorConfiguration *configuration,
                         const MotorStartupTuning *tuning,
                         float startup_id_a,
                         float pole_pairs,
                         FocState *foc,
                         MotorControlState *motor,
                         PiController *speed_controller,
                         FluxObserverState *observer,
                         SensorlessStartupState *startup,
                         float *elec_phase_rad_out,
                         float *elec_vel_rad_s_out)
{
    startup->open_loop_angle_rad = Math_NormalizeAngle(
        startup->open_loop_angle_rad + startup->open_loop_velocity_rad_s * FOC_TS_S);
    float prev_blend =
        ramp_fraction(startup->state_ticks, SENSORLESS_ENCODER_CALIB_ANGLE_HANDOFF_TIME_S);
    float blend =
        ramp_fraction(++startup->state_ticks, SENSORLESS_ENCODER_CALIB_ANGLE_HANDOFF_TIME_S);
    float phase_offset_rad = (1.0f - blend) * startup->handoff_phase_delta_rad;
    float phase_step_rad = (prev_blend - blend) * startup->handoff_phase_delta_rad;
    float observer_elec_vel_rad_s = FluxObserver_GetElecVel(observer);
    *elec_phase_rad_out =
        Math_NormalizeAngle(FluxObserver_GetElecPhase(observer) + phase_offset_rad);
    *elec_vel_rad_s_out = observer_elec_vel_rad_s + phase_step_rad * (float)FOC_FREQ;
    float observer_iq_a = update_speed_loop(configuration,
                                            tuning->speed_kp,
                                            motor,
                                            speed_controller,
                                            startup,
                                            observer_elec_vel_rad_s / pole_pairs);
    float observer_id_a =
        startup->handoff_id_reference_a + blend * (startup_id_a - startup->handoff_id_reference_a);
    float sin_angle;
    float cos_angle;
    Math_SinCos(phase_offset_rad, &sin_angle, &cos_angle);
    rotate_dq(observer_id_a,
              observer_iq_a,
              sin_angle,
              cos_angle,
              &motor->id_target_a,
              &motor->iq_target_a);
    Math_SinCos(phase_step_rad, &sin_angle, &cos_angle);
    rotate_dq(foc->id_pi.integral_output,
              foc->iq_pi.integral_output,
              sin_angle,
              cos_angle,
              &foc->id_pi.integral_output,
              &foc->iq_pi.integral_output);
    if (blend >= 1.0f)
    {
        startup->state = SENSORLESS_STARTUP_CLOSED_LOOP;
        startup->state_ticks = 0U;
        startup->id_ramp_ticks = 0U;
        startup->loss_ticks = 0U;
    }
}

/* 阶段 5（CLOSED_LOOP）：斜坡退出定子对准 Id，由观测器闭环运行并监测失锁；返回 >0 运行，0 复位，<0 故障。 */
static int step_closed_loop(const MotorConfiguration *configuration,
                            const MotorStartupTuning *tuning,
                            float startup_id_a,
                            float pole_pairs,
                            float direction,
                            FocState *foc,
                            MotorControlState *motor,
                            PiController *speed_controller,
                            FluxObserverState *observer,
                            SensorlessStartupState *startup,
                            float *elec_phase_rad_out,
                            float *elec_vel_rad_s_out)
{
    float observer_elec_vel_rad_s = FluxObserver_GetElecVel(observer);
    if (!observer_usable(observer))
    {
        return -1;
    }
    if (direction * observer_elec_vel_rad_s < 0.0f &&
        Math_Abs(observer_elec_vel_rad_s) < SENSORLESS_ENCODER_CALIB_MIN_ELEC_VEL_RAD_S)
    {
        SensorlessStartup_Reset(startup);
        Foc_ResetCurrent(foc);
        PiController_Reset(speed_controller);
        return 0;
    }
    motor->id_target_a =
        startup_id_a * (1.0f - ramp_fraction(startup->id_ramp_ticks,
                                             SENSORLESS_ENCODER_CALIB_ID_RAMP_DOWN_TIME_S));
    if (startup->id_ramp_ticks < STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_ID_RAMP_DOWN_TIME_S))
    {
        startup->id_ramp_ticks++;
    }
    motor->iq_target_a = update_speed_loop(configuration,
                                           tuning->speed_kp,
                                           motor,
                                           speed_controller,
                                           startup,
                                           observer_elec_vel_rad_s / pole_pairs);
    startup->loss_ticks =
        Math_Abs(observer_elec_vel_rad_s) < SENSORLESS_ENCODER_CALIB_MIN_ELEC_VEL_RAD_S * 0.5f
            ? startup->loss_ticks + 1U
            : 0U;
    if (startup->loss_ticks >= STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_OBSERVER_LOSS_TIME_S))
    {
        return -1;
    }
    *elec_phase_rad_out = FluxObserver_GetElecPhase(observer);
    *elec_vel_rad_s_out = observer_elec_vel_rad_s;
    return 1;
}

void SensorlessStartup_Run(const MotorConfiguration *configuration,
                           FocState *foc,
                           MotorControlState *motor,
                           PiController *controller,
                           FluxObserverState *observer,
                           SensorlessStartupState *startup)
{
    const MotorAxisPreset *preset = configuration->preset;
    const MotorStartupTuning *tuning = preset != NULL ? preset->startup : &s_default_tuning;
    float pole_pairs = (float)configuration->model.motor_pole_pairs;
    float target_elec_vel_rad_s =
        preset != NULL ? preset->calibration_speed_rad_s * (float)preset->electrical->pole_pairs
                       : SENSORLESS_ENCODER_CALIB_TARGET_ELEC_VEL_RAD_S;
    if (pole_pairs <= 0.0f || configuration->model.motor_phase_resistance_ohm <= 0.0f ||
        configuration->model.motor_d_inductance_h <= 0.0f ||
        configuration->model.motor_q_inductance_h <= 0.0f ||
        configuration->model.motor_flux_wb <= 0.0f ||
        configuration->application.current_limit_a <= 0.0f)
    {
        MotorFault_Report(motor, MOTOR_FAULT_INVALID_PARAMETERS);
        return;
    }

    if (Math_Abs(motor->speed_target_rad_s) <= 1e-4f)
    {
        SensorlessStartup_Reset(startup);
        PiController_Reset(controller);
        motor->speed_ramped_rad_s = 0.0f;
        motor->id_target_a = 0.0f;
        motor->iq_target_a = 0.0f;
        Foc_RunCurrent(configuration, foc, motor, 0.0f, 0.0f);
        return;
    }

    float current_limit_a = startup_current_limit_a(configuration);
    float startup_id_a = SENSORLESS_ENCODER_CALIB_STARTUP_ID_A;
    float direction = motor->speed_target_rad_s >= 0.0f ? 1.0f : -1.0f;
    if (Math_Abs(motor->speed_target_rad_s) <
            SENSORLESS_ENCODER_CALIB_MIN_ELEC_VEL_RAD_S / pole_pairs ||
        current_limit_a < SENSORLESS_ENCODER_CALIB_MIN_CURRENT_LIMIT_A ||
        current_limit_a < tuning->align_current_a ||
        tuning->startup_iq_a * tuning->startup_iq_a + startup_id_a * startup_id_a >
            current_limit_a * current_limit_a)
    {
        MotorFault_Report(motor, MOTOR_FAULT_SENSORLESS);
        return;
    }

    if (startup->state == SENSORLESS_STARTUP_IDLE)
    {
        FluxObserver_InitConfigured(observer, configuration);
        Foc_ResetCurrent(foc);
        PiController_Reset(controller);
        startup->state = SENSORLESS_STARTUP_ALIGN;
        startup->state_ticks = 0U;
        startup->direction = direction;
    }

    /* 中途反向与观测器有效性门禁：开环期反向允许软复位重来，锁速/交接期反向或观测器异常直接报故障。 */
    if (startup->state == SENSORLESS_STARTUP_OPEN_LOOP ||
        startup->state == SENSORLESS_STARTUP_SPEED_LOCK ||
        startup->state == SENSORLESS_STARTUP_HANDOFF)
    {
        if (direction != startup->direction)
        {
            if (startup->state == SENSORLESS_STARTUP_OPEN_LOOP)
            {
                SensorlessStartup_Reset(startup);
                return;
            }
            MotorFault_Report(motor, MOTOR_FAULT_SENSORLESS);
            return;
        }
        if (startup->state != SENSORLESS_STARTUP_OPEN_LOOP && !observer_usable(observer))
        {
            MotorFault_Report(motor, MOTOR_FAULT_SENSORLESS);
            return;
        }
    }

    float elec_phase_rad = 0.0f;
    float elec_vel_rad_s = 0.0f;
    switch (startup->state)
    {
    case SENSORLESS_STARTUP_ALIGN:
        motor->id_target_a = tuning->align_current_a *
                             ramp_fraction(startup->state_ticks + 1U,
                                           SENSORLESS_ENCODER_CALIB_ALIGN_CURRENT_RAMP_TIME_S);
        motor->iq_target_a = 0.0f;
        if (++startup->state_ticks >=
            STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_ALIGN_CURRENT_RAMP_TIME_S +
                          SENSORLESS_ENCODER_CALIB_ALIGN_HOLD_TIME_S))
        {
            startup->state = SENSORLESS_STARTUP_OPEN_LOOP;
            startup->open_loop_angle_rad = 0.0f;
            startup->open_loop_velocity_rad_s = 0.0f;
            startup->direction = direction;
            startup->state_ticks = 0U;
            startup->open_loop_ticks = 0U;
            startup->lock_ticks = 0U;
        }
        break;
    case SENSORLESS_STARTUP_OPEN_LOOP:
        step_open_loop(tuning,
                       target_elec_vel_rad_s,
                       startup_id_a,
                       motor,
                       startup,
                       &elec_phase_rad,
                       &elec_vel_rad_s);
        break;
    case SENSORLESS_STARTUP_SPEED_LOCK:
        if (!step_speed_lock(configuration,
                             tuning,
                             startup_id_a,
                             pole_pairs,
                             motor,
                             controller,
                             observer,
                             startup,
                             &elec_phase_rad,
                             &elec_vel_rad_s))
        {
            MotorFault_Report(motor, MOTOR_FAULT_SENSORLESS);
            return;
        }
        break;
    case SENSORLESS_STARTUP_HANDOFF:
        step_handoff(configuration,
                     tuning,
                     startup_id_a,
                     pole_pairs,
                     foc,
                     motor,
                     controller,
                     observer,
                     startup,
                     &elec_phase_rad,
                     &elec_vel_rad_s);
        break;
    case SENSORLESS_STARTUP_CLOSED_LOOP:
    {
        int status = step_closed_loop(configuration,
                                      tuning,
                                      startup_id_a,
                                      pole_pairs,
                                      direction,
                                      foc,
                                      motor,
                                      controller,
                                      observer,
                                      startup,
                                      &elec_phase_rad,
                                      &elec_vel_rad_s);
        if (status <= 0)
        {
            if (status < 0)
            {
                MotorFault_Report(motor, MOTOR_FAULT_SENSORLESS);
            }
            return;
        }
        break;
    }
    default:
        SensorlessStartup_Reset(startup);
        return;
    }

    Foc_RunCurrent(configuration, foc, motor, elec_phase_rad, elec_vel_rad_s);
}

/* SENSORLESS_RUNTIME_END */
