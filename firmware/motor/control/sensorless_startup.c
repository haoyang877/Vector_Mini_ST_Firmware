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

static float angle_diff(float target_rad, float source_rad)
{
    float d = target_rad - source_rad;
    return d > _PI ? d - _2PI : (d < -_PI ? d + _2PI : d);
}

static bool observer_usable(const FluxObserverState *obs)
{
    return isfinite(obs->electrical_angle_rad) && isfinite(obs->electrical_velocity_rad_s) &&
           Math_Abs(obs->electrical_velocity_rad_s) <= SENSORLESS_OBSERVER_MAX_ELEC_VEL_RAD_S;
}

static float startup_current_limit(const MotorConfiguration *configuration)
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

static __attribute__((noinline)) void
rotate_dq(float d, float q, float s, float c, float *d_out, float *q_out)
{
    *d_out = d * c + q * s;
    *q_out = -d * s + q * c;
}

static void configure_speed_pi(float kp, const SensorlessStartupState *s, PiController *pi)
{
    PiController_Configure(pi, kp, 0.5f, SPEED_LOOP_TS_S, -1.0f, s->speed_pi_output_max);
}

static float update_speed_loop(const MotorConfiguration *cfg,
                               float kp,
                               MotorControlState *m,
                               PiController *pi,
                               SensorlessStartupState *s,
                               float obs_mech_vel)
{
    if (++s->speed_loop_ticks >= SPEED_LOOP_DIVIDER)
    {
        s->speed_feedback_rad_s +=
            SENSORLESS_SPEED_FEEDBACK_LPF_ALPHA * (obs_mech_vel - s->speed_feedback_rad_s);
        SpeedControl_UpdateRamp(cfg, m);
        configure_speed_pi(kp, s, pi);
        PiController_Run(pi, m->speed_ramped_rad_s, s->speed_feedback_rad_s);
        s->speed_loop_ticks = 0U;
    }
    return Math_Constrain(pi->output, -1.0f, s->speed_pi_output_max) * startup_current_limit(cfg);
}

static __attribute__((noinline)) void begin_handoff(const MotorConfiguration *cfg,
                                                    float kp,
                                                    MotorControlState *m,
                                                    PiController *pi,
                                                    FluxObserverState *obs,
                                                    SensorlessStartupState *s,
                                                    float pole_pairs)
{
    float ps, pc, obs_iq;
    s->handoff_phase_delta_rad = angle_diff(s->open_loop_angle_rad, FluxObserver_GetElecPhase(obs));
    Math_SinCos(s->handoff_phase_delta_rad, &ps, &pc);
    rotate_dq(m->id_target_a, m->iq_target_a, -ps, pc, &s->handoff_id_reference_a, &obs_iq);
    s->speed_feedback_rad_s = s->lock_speed_feedback_rad_s / pole_pairs;
    m->speed_ramped_rad_s = s->speed_feedback_rad_s;
    s->speed_loop_ticks = 0U;
    PiController_Reset(pi);
    configure_speed_pi(kp, s, pi);
    PiController_TrackOutput(
        pi, Math_Constrain(obs_iq / startup_current_limit(cfg), -1.0f, s->speed_pi_output_max));
    s->state = SENSORLESS_STARTUP_HANDOFF;
    s->state_ticks = 0U;
}

/* 阶段 2（OPEN_LOOP）：开环电角加速并斜坡抬升 Iq，达到目标电角速度后转入 SPEED_LOCK。 */
static void step_open_loop(const MotorStartupTuning *tuning,
                           float target_elec_v,
                           float startup_id,
                           MotorControlState *m,
                           SensorlessStartupState *s,
                           float *phase_out,
                           float *vel_out)
{
    if (Math_Abs(s->open_loop_velocity_rad_s) < target_elec_v)
    {
        s->open_loop_velocity_rad_s = Math_Constrain(
            s->open_loop_velocity_rad_s +
                s->direction * (target_elec_v / SENSORLESS_ENCODER_CALIB_STARTUP_RAMP_TIME_S) *
                    FOC_TS_S,
            -target_elec_v,
            target_elec_v);
    }
    float iq_ratio = ramp_fraction(++s->open_loop_ticks, tuning->startup_iq_ramp_time_s);
    s->open_loop_angle_rad =
        Math_NormalizeAngle(s->open_loop_angle_rad + s->open_loop_velocity_rad_s * FOC_TS_S);
    m->id_target_a = startup_id;
    m->iq_target_a =
        s->direction *
        (SENSORLESS_ENCODER_CALIB_STARTUP_IQ_INITIAL_A +
         (tuning->startup_iq_a - SENSORLESS_ENCODER_CALIB_STARTUP_IQ_INITIAL_A) * iq_ratio);
    *phase_out = s->open_loop_angle_rad;
    *vel_out = s->open_loop_velocity_rad_s;
    if (Math_Abs(*vel_out) >= target_elec_v)
    {
        s->state = SENSORLESS_STARTUP_SPEED_LOCK;
        s->state_ticks = s->open_loop_ticks = s->lock_ticks = 0U;
    }
}

/* 阶段 3（SPEED_LOCK）：维持恒速开环强拖，等待磁链观测器速度连续锁稳；超时报无感故障。 */
static bool step_speed_lock(const MotorConfiguration *cfg,
                            const MotorStartupTuning *tuning,
                            float startup_id,
                            float pole_pairs,
                            MotorControlState *m,
                            PiController *controller,
                            FluxObserverState *obs,
                            SensorlessStartupState *s,
                            float *phase_out,
                            float *vel_out)
{
    s->open_loop_angle_rad =
        Math_NormalizeAngle(s->open_loop_angle_rad + s->open_loop_velocity_rad_s * FOC_TS_S);
    s->state_ticks++;
    m->id_target_a = startup_id;
    m->iq_target_a = s->direction * tuning->startup_iq_a;
    *phase_out = s->open_loop_angle_rad;
    *vel_out = s->open_loop_velocity_rad_s;
    float obs_v = FluxObserver_GetElecVel(obs);
    s->lock_speed_feedback_rad_s =
        s->state_ticks == 1U
            ? obs_v
            : s->lock_speed_feedback_rad_s + SENSORLESS_ENCODER_CALIB_SPEED_LOCK_FILTER_ALPHA *
                                                 (obs_v - s->lock_speed_feedback_rad_s);
    bool locked = s->lock_speed_feedback_rad_s * (*vel_out) > 0.0f &&
                  Math_Abs(s->lock_speed_feedback_rad_s - (*vel_out)) <=
                      Math_Abs(*vel_out) * SENSORLESS_ENCODER_CALIB_OBSERVER_LOCK_RATIO;
    s->lock_ticks = locked ? s->lock_ticks + 1U : 0U;
    if (s->lock_ticks >= STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_SPEED_LOCK_TIME_S))
    {
        begin_handoff(cfg, tuning->speed_kp, m, controller, obs, s, pole_pairs);
        return true;
    }
    return s->state_ticks < STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_LOCK_TIMEOUT_S);
}

/* 阶段 4（HANDOFF）：线性平滑消去开环角与观测器角偏差，同步旋转 d/q 电流参考与电流环积分防冲击。 */
static void step_handoff(const MotorConfiguration *cfg,
                         const MotorStartupTuning *tuning,
                         float startup_id,
                         float pole_pairs,
                         FocState *foc,
                         MotorControlState *m,
                         PiController *controller,
                         FluxObserverState *obs,
                         SensorlessStartupState *s,
                         float *phase_out,
                         float *vel_out)
{
    s->open_loop_angle_rad =
        Math_NormalizeAngle(s->open_loop_angle_rad + s->open_loop_velocity_rad_s * FOC_TS_S);
    float prev_b = ramp_fraction(s->state_ticks, SENSORLESS_ENCODER_CALIB_ANGLE_HANDOFF_TIME_S);
    float b = ramp_fraction(++s->state_ticks, SENSORLESS_ENCODER_CALIB_ANGLE_HANDOFF_TIME_S);
    float offset = (1.0f - b) * s->handoff_phase_delta_rad;
    float step_rad = (prev_b - b) * s->handoff_phase_delta_rad;
    float obs_v = FluxObserver_GetElecVel(obs);
    *phase_out = Math_NormalizeAngle(FluxObserver_GetElecPhase(obs) + offset);
    *vel_out = obs_v + step_rad * (float)FOC_FREQ;
    float obs_iq = update_speed_loop(cfg, tuning->speed_kp, m, controller, s, obs_v / pole_pairs);
    float obs_id = s->handoff_id_reference_a + b * (startup_id - s->handoff_id_reference_a);
    float fs, fc;
    Math_SinCos(offset, &fs, &fc);
    rotate_dq(obs_id, obs_iq, fs, fc, &m->id_target_a, &m->iq_target_a);
    Math_SinCos(step_rad, &fs, &fc);
    rotate_dq(foc->id_pi.integral_output,
              foc->iq_pi.integral_output,
              fs,
              fc,
              &foc->id_pi.integral_output,
              &foc->iq_pi.integral_output);
    if (b >= 1.0f)
    {
        s->state = SENSORLESS_STARTUP_CLOSED_LOOP;
        s->state_ticks = s->id_ramp_ticks = s->loss_ticks = 0U;
    }
}

/* 阶段 5（CLOSED_LOOP）：斜坡退出弱磁/定子对准 Id，由观测器闭环运行并监测失锁；返回 >0 运行，0 复位，<0 故障。 */
static int step_closed_loop(const MotorConfiguration *cfg,
                            const MotorStartupTuning *tuning,
                            float startup_id,
                            float pole_pairs,
                            float dir,
                            FocState *foc,
                            MotorControlState *m,
                            PiController *controller,
                            FluxObserverState *obs,
                            SensorlessStartupState *s,
                            float *phase_out,
                            float *vel_out)
{
    float obs_v = FluxObserver_GetElecVel(obs);
    if (!observer_usable(obs))
    {
        return -1;
    }
    if (dir * obs_v < 0.0f && Math_Abs(obs_v) < SENSORLESS_ENCODER_CALIB_MIN_ELEC_VEL_RAD_S)
    {
        SensorlessStartup_Reset(s);
        Foc_ResetCurrent(foc);
        PiController_Reset(controller);
        return 0;
    }
    m->id_target_a =
        startup_id *
        (1.0f - ramp_fraction(s->id_ramp_ticks, SENSORLESS_ENCODER_CALIB_ID_RAMP_DOWN_TIME_S));
    if (s->id_ramp_ticks < STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_ID_RAMP_DOWN_TIME_S))
    {
        s->id_ramp_ticks++;
    }
    m->iq_target_a = update_speed_loop(cfg, tuning->speed_kp, m, controller, s, obs_v / pole_pairs);
    s->loss_ticks = Math_Abs(obs_v) < SENSORLESS_ENCODER_CALIB_MIN_ELEC_VEL_RAD_S * 0.5f
                        ? s->loss_ticks + 1U
                        : 0U;
    if (s->loss_ticks >= STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_OBSERVER_LOSS_TIME_S))
    {
        return -1;
    }
    *phase_out = FluxObserver_GetElecPhase(obs);
    *vel_out = obs_v;
    return 1;
}

void SensorlessStartup_Run(const MotorConfiguration *configuration,
                           FocState *foc,
                           MotorControlState *m,
                           PiController *controller,
                           FluxObserverState *obs,
                           SensorlessStartupState *s)
{
    const MotorAxisPreset *preset = configuration->preset;
    const MotorStartupTuning *t = preset != NULL ? preset->startup : &s_default_tuning;
    float pole_pairs = (float)configuration->model.motor_pole_pairs;
    float target_elec_v =
        preset != NULL ? preset->calibration_speed_rad_s * (float)preset->electrical->pole_pairs
                       : SENSORLESS_ENCODER_CALIB_TARGET_ELEC_VEL_RAD_S;
    if (pole_pairs <= 0.0f || configuration->model.motor_phase_resistance_ohm <= 0.0f ||
        configuration->model.motor_d_inductance_h <= 0.0f ||
        configuration->model.motor_q_inductance_h <= 0.0f ||
        configuration->model.motor_flux_wb <= 0.0f ||
        configuration->application.current_limit_a <= 0.0f)
    {
        MotorFault_Report(m, MOTOR_FAULT_INVALID_PARAMETERS);
        return;
    }

    if (Math_Abs(m->speed_target_rad_s) <= 1e-4f)
    {
        SensorlessStartup_Reset(s);
        PiController_Reset(controller);
        m->speed_ramped_rad_s = m->id_target_a = m->iq_target_a = 0.0f;
        Foc_RunCurrent(configuration, foc, m, 0.0f, 0.0f);
        return;
    }

    float limit_a = startup_current_limit(configuration);
    float startup_id = SENSORLESS_ENCODER_CALIB_STARTUP_ID_A;
    float dir = m->speed_target_rad_s >= 0.0f ? 1.0f : -1.0f;
    if (Math_Abs(m->speed_target_rad_s) <
            SENSORLESS_ENCODER_CALIB_MIN_ELEC_VEL_RAD_S / pole_pairs ||
        limit_a < SENSORLESS_ENCODER_CALIB_MIN_CURRENT_LIMIT_A || limit_a < t->align_current_a ||
        t->startup_iq_a * t->startup_iq_a + startup_id * startup_id > limit_a * limit_a)
    {
        MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
        return;
    }

    if (s->state == SENSORLESS_STARTUP_IDLE)
    {
        FluxObserver_InitConfigured(obs, configuration);
        Foc_ResetCurrent(foc);
        PiController_Reset(controller);
        s->state = SENSORLESS_STARTUP_ALIGN;
        s->state_ticks = 0U;
        s->direction = dir;
    }

    /* 中途反向与观测器有效性门禁：开环期反向允许软复位重来，锁速/交接期反向或观测器异常直接报故障。 */
    if (s->state == SENSORLESS_STARTUP_OPEN_LOOP || s->state == SENSORLESS_STARTUP_SPEED_LOCK ||
        s->state == SENSORLESS_STARTUP_HANDOFF)
    {
        if (dir != s->direction)
        {
            if (s->state == SENSORLESS_STARTUP_OPEN_LOOP)
            {
                SensorlessStartup_Reset(s);
                return;
            }
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
        if (s->state != SENSORLESS_STARTUP_OPEN_LOOP && !observer_usable(obs))
        {
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
    }

    float phase = 0.0f, vel = 0.0f;
    switch (s->state)
    {
    case SENSORLESS_STARTUP_ALIGN:
        m->id_target_a =
            t->align_current_a *
            ramp_fraction(s->state_ticks + 1U, SENSORLESS_ENCODER_CALIB_ALIGN_CURRENT_RAMP_TIME_S);
        m->iq_target_a = 0.0f;
        if (++s->state_ticks >= STARTUP_TICKS(SENSORLESS_ENCODER_CALIB_ALIGN_CURRENT_RAMP_TIME_S +
                                              SENSORLESS_ENCODER_CALIB_ALIGN_HOLD_TIME_S))
        {
            s->state = SENSORLESS_STARTUP_OPEN_LOOP;
            s->open_loop_angle_rad = s->open_loop_velocity_rad_s = 0.0f;
            s->direction = dir;
            s->state_ticks = s->open_loop_ticks = s->lock_ticks = 0U;
        }
        break;
    case SENSORLESS_STARTUP_OPEN_LOOP:
        step_open_loop(t, target_elec_v, startup_id, m, s, &phase, &vel);
        break;
    case SENSORLESS_STARTUP_SPEED_LOCK:
        if (!step_speed_lock(
                configuration, t, startup_id, pole_pairs, m, controller, obs, s, &phase, &vel))
        {
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
        break;
    case SENSORLESS_STARTUP_HANDOFF:
        step_handoff(
            configuration, t, startup_id, pole_pairs, foc, m, controller, obs, s, &phase, &vel);
        break;
    case SENSORLESS_STARTUP_CLOSED_LOOP:
    {
        int status = step_closed_loop(configuration,
                                      t,
                                      startup_id,
                                      pole_pairs,
                                      dir,
                                      foc,
                                      m,
                                      controller,
                                      obs,
                                      s,
                                      &phase,
                                      &vel);
        if (status <= 0)
        {
            if (status < 0)
            {
                MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            }
            return;
        }
        break;
    }
    default:
        SensorlessStartup_Reset(s);
        return;
    }

    Foc_RunCurrent(configuration, foc, m, phase, vel);
}

/* SENSORLESS_RUNTIME_END */
