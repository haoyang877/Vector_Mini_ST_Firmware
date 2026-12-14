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

const SensorlessStartupConfig SensorlessStartup_EncoderCalibConfig =
    CALIB_STARTUP_CONFIG(SENSORLESS_ENCODER_CALIB_ALIGN_CURRENT_A,
                         SENSORLESS_ENCODER_CALIB_STARTUP_IQ_A,
                         SENSORLESS_ENCODER_CALIB_STARTUP_IQ_RAMP_TIME_S,
                         SENSORLESS_ENCODER_CALIB_TARGET_ELEC_VEL_RAD_S,
                         0.05f,
                         0.5f);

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

static const bool s_encoder_startup_config_valid = true;

static bool sensorless_startup_config_is_valid(const SensorlessStartupConfig *c)
{
    return c != NULL && c->align_current_ramp_time_s > 0.0f && c->align_hold_time_s >= 0.0f &&
           c->align_current_a > 0.0f && c->startup_iq_initial_a >= 0.0f &&
           c->startup_iq_a >= c->startup_iq_initial_a && c->startup_iq_ramp_time_s > 0.0f &&
           c->startup_id_a >= 0.0f && c->minimum_current_limit_a >= 0.0f &&
           c->minimum_electrical_velocity_rad_s > 0.0f &&
           c->target_electrical_velocity_rad_s >= c->minimum_electrical_velocity_rad_s &&
           c->startup_ramp_time_s > 0.0f && c->speed_lock_time_s > 0.0f &&
           c->speed_lock_filter_alpha > 0.0f && c->speed_lock_filter_alpha <= 1.0f &&
           c->observer_lock_ratio > 0.0f && c->angle_handoff_time_s > 0.0f &&
           c->lock_timeout_s >= c->speed_lock_time_s && c->id_ramp_down_time_s > 0.0f &&
           c->observer_loss_time_s > 0.0f && c->speed_kp >= 0.0f && c->speed_ki >= 0.0f;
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

static void rotate_dq(float d, float q, float s, float c, float *d_out, float *q_out)
{
    *d_out = d * c + q * s;
    *q_out = -d * s + q * c;
}

static void configure_speed_pi(const SensorlessStartupConfig *c,
                               const SensorlessStartupState *s,
                               PiController *pi)
{
    PiController_Configure(
        pi, c->speed_kp, c->speed_ki, SPEED_LOOP_TS_S, -1.0f, s->speed_pi_output_max);
}

static float update_speed_loop(const MotorConfiguration *cfg,
                               const SensorlessStartupConfig *c,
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
        configure_speed_pi(c, s, pi);
        PiController_Run(pi, m->speed_ramped_rad_s, s->speed_feedback_rad_s);
        s->speed_loop_ticks = 0U;
    }
    return Math_Constrain(pi->output, -1.0f, s->speed_pi_output_max) * startup_current_limit(cfg);
}

static void begin_handoff(const MotorConfiguration *cfg,
                          const SensorlessStartupConfig *c,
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
    configure_speed_pi(c, s, pi);
    PiController_TrackOutput(
        pi, Math_Constrain(obs_iq / startup_current_limit(cfg), -1.0f, s->speed_pi_output_max));
    s->state = SENSORLESS_STARTUP_HANDOFF;
    s->state_ticks = 0U;
}

void SensorlessStartup_Run(const MotorConfiguration *configuration,
                           FocState *foc,
                           MotorControlState *m,
                           PiController *controller,
                           FluxObserverState *obs,
                           SensorlessStartupState *s,
                           const SensorlessStartupConfig *c)
{
    float pole_pairs = (float)configuration->model.motor_pole_pairs;
    if ((c != &SensorlessStartup_EncoderCalibConfig && !sensorless_startup_config_is_valid(c)) ||
        pole_pairs <= 0.0f || configuration->model.motor_phase_resistance_ohm <= 0.0f ||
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
    float iq_id_sq = c->startup_iq_a * c->startup_iq_a + c->startup_id_a * c->startup_id_a;
    if (Math_Abs(m->speed_target_rad_s) < c->minimum_electrical_velocity_rad_s / pole_pairs ||
        limit_a < c->minimum_current_limit_a || limit_a < c->align_current_a ||
        iq_id_sq > limit_a * limit_a)
    {
        MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
        return;
    }

    float dir = m->speed_target_rad_s >= 0.0f ? 1.0f : -1.0f;
    if (s->state == SENSORLESS_STARTUP_IDLE)
    {
        FluxObserver_InitConfigured(obs, configuration);
        Foc_ResetCurrent(foc);
        PiController_Reset(controller);
        s->state = SENSORLESS_STARTUP_ALIGN;
        s->state_ticks = 0U;
        s->direction = dir;
    }

    float phase = 0.0f, vel = 0.0f;
    switch (s->state)
    {
    case SENSORLESS_STARTUP_ALIGN:
        m->id_target_a =
            c->align_current_a * ramp_fraction(s->state_ticks + 1U, c->align_current_ramp_time_s);
        m->iq_target_a = 0.0f;
        if (++s->state_ticks >=
            (uint32_t)((c->align_current_ramp_time_s + c->align_hold_time_s) / FOC_TS_S))
        {
            s->state = SENSORLESS_STARTUP_OPEN_LOOP;
            s->open_loop_angle_rad = s->open_loop_velocity_rad_s = 0.0f;
            s->direction = dir;
            s->state_ticks = s->open_loop_ticks = s->lock_ticks = 0U;
        }
        break;

    case SENSORLESS_STARTUP_OPEN_LOOP:
    {
        if (dir != s->direction)
        {
            SensorlessStartup_Reset(s);
            return;
        }
        float target_v = c->target_electrical_velocity_rad_s;
        if (Math_Abs(s->open_loop_velocity_rad_s) < target_v)
        {
            s->open_loop_velocity_rad_s +=
                s->direction * (target_v / c->startup_ramp_time_s) * FOC_TS_S;
            if (Math_Abs(s->open_loop_velocity_rad_s) >= target_v)
            {
                s->open_loop_velocity_rad_s = s->direction * target_v;
            }
        }
        float iq_r = ramp_fraction(++s->open_loop_ticks, c->startup_iq_ramp_time_s);
        s->open_loop_angle_rad =
            Math_NormalizeAngle(s->open_loop_angle_rad + s->open_loop_velocity_rad_s * FOC_TS_S);
        m->id_target_a = c->startup_id_a;
        m->iq_target_a = s->direction * (c->startup_iq_initial_a +
                                         (c->startup_iq_a - c->startup_iq_initial_a) * iq_r);
        phase = s->open_loop_angle_rad;
        vel = s->open_loop_velocity_rad_s;
        if (Math_Abs(s->open_loop_velocity_rad_s) >= target_v)
        {
            s->state = SENSORLESS_STARTUP_SPEED_LOCK;
            s->state_ticks = s->open_loop_ticks = s->lock_ticks = 0U;
        }
        break;
    }

    case SENSORLESS_STARTUP_SPEED_LOCK:
    {
        if (dir != s->direction || !observer_usable(obs))
        {
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
        s->open_loop_angle_rad =
            Math_NormalizeAngle(s->open_loop_angle_rad + s->open_loop_velocity_rad_s * FOC_TS_S);
        s->state_ticks++;
        m->id_target_a = c->startup_id_a;
        m->iq_target_a = s->direction * c->startup_iq_a;
        phase = s->open_loop_angle_rad;
        vel = s->open_loop_velocity_rad_s;
        float obs_v = FluxObserver_GetElecVel(obs);
        s->lock_speed_feedback_rad_s =
            s->state_ticks == 1U
                ? obs_v
                : s->lock_speed_feedback_rad_s +
                      c->speed_lock_filter_alpha * (obs_v - s->lock_speed_feedback_rad_s);
        bool locked =
            s->lock_speed_feedback_rad_s * vel > 0.0f &&
            Math_Abs(s->lock_speed_feedback_rad_s - vel) <= Math_Abs(vel) * c->observer_lock_ratio;
        s->lock_ticks = locked ? s->lock_ticks + 1U : 0U;
        if (s->lock_ticks >= (uint32_t)(c->speed_lock_time_s / FOC_TS_S))
        {
            begin_handoff(configuration, c, m, controller, obs, s, pole_pairs);
        }
        else if (s->state_ticks >= (uint32_t)(c->lock_timeout_s / FOC_TS_S))
        {
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
        break;
    }

    case SENSORLESS_STARTUP_HANDOFF:
    {
        if (dir != s->direction || !observer_usable(obs))
        {
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
        s->open_loop_angle_rad =
            Math_NormalizeAngle(s->open_loop_angle_rad + s->open_loop_velocity_rad_s * FOC_TS_S);
        float prev_b = ramp_fraction(s->state_ticks, c->angle_handoff_time_s);
        float b = ramp_fraction(++s->state_ticks, c->angle_handoff_time_s);
        float offset = (1.0f - b) * s->handoff_phase_delta_rad;
        float step_rad = (prev_b - b) * s->handoff_phase_delta_rad;
        float obs_v = FluxObserver_GetElecVel(obs);
        phase = Math_NormalizeAngle(FluxObserver_GetElecPhase(obs) + offset);
        vel = obs_v + step_rad / FOC_TS_S;
        float obs_iq = update_speed_loop(configuration, c, m, controller, s, obs_v / pole_pairs);
        float obs_id =
            s->handoff_id_reference_a + b * (c->startup_id_a - s->handoff_id_reference_a);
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
        break;
    }

    case SENSORLESS_STARTUP_CLOSED_LOOP:
    {
        float obs_v = FluxObserver_GetElecVel(obs);
        if (!observer_usable(obs))
        {
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
        if (dir * obs_v < 0.0f && Math_Abs(obs_v) < c->minimum_electrical_velocity_rad_s)
        {
            SensorlessStartup_Reset(s);
            Foc_ResetCurrent(foc);
            PiController_Reset(controller);
            return;
        }
        m->id_target_a =
            c->startup_id_a * (1.0f - ramp_fraction(s->id_ramp_ticks, c->id_ramp_down_time_s));
        if (s->id_ramp_ticks < (uint32_t)(c->id_ramp_down_time_s / FOC_TS_S))
        {
            s->id_ramp_ticks++;
        }
        m->iq_target_a = update_speed_loop(configuration, c, m, controller, s, obs_v / pole_pairs);
        s->loss_ticks =
            Math_Abs(obs_v) < c->minimum_electrical_velocity_rad_s * 0.5f ? s->loss_ticks + 1U : 0U;
        if (s->loss_ticks >= (uint32_t)(c->observer_loss_time_s / FOC_TS_S))
        {
            MotorFault_Report(m, MOTOR_FAULT_SENSORLESS);
            return;
        }
        phase = FluxObserver_GetElecPhase(obs);
        vel = obs_v;
        break;
    }

    default:
        SensorlessStartup_Reset(s);
        return;
    }

    Foc_RunCurrent(configuration, foc, m, phase, vel);
}

/* SENSORLESS_RUNTIME_END */
