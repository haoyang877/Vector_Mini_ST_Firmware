#include "motion_ctrl.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

#ifndef CFG_ENABLE_MIT_MODE
#define CFG_ENABLE_MIT_MODE 1
#endif

static float joint_torque_to_motor_iq_a(const MotorConfig *cfg, float joint_torque_nm)
{
    float kt = cfg->electrical.torque_constant_nm_per_a;
    float ratio = cfg->mechanics.gear_ratio;
    float dir = (float)cfg->mechanics.output_direction;
    if (kt <= 1e-6f || ratio <= 1e-6f)
    {
        return 0.0f;
    }
    return (joint_torque_nm * dir) / (kt * ratio);
}

static float otg_stop_pos_after_step(float pos_rad,
                                     float vel_rad_s,
                                     float acc_rad_s2,
                                     float next_acc_rad_s2,
                                     float dt_s,
                                     float max_accel_rad_s2,
                                     float max_jerk_rad_s3)
{
    float v1 = vel_rad_s + 0.5f * (acc_rad_s2 + next_acc_rad_s2) * dt_s;
    float p1 = pos_rad + vel_rad_s * dt_s +
               ((1.0f / 3.0f) * acc_rad_s2 + (1.0f / 6.0f) * next_acc_rad_s2) * dt_s * dt_s;
    float t0 = fabsf(next_acc_rad_s2) / max_jerk_rad_s3;
    float v0 = v1 + 0.5f * next_acc_rad_s2 * t0;
    float dp0 = v1 * t0 + (1.0f / 3.0f) * next_acc_rad_s2 * t0 * t0;
    float s = fabsf(v0);
    float tb = s * max_jerk_rad_s3 <= max_accel_rad_s2 * max_accel_rad_s2
                   ? 2.0f * sqrtf(s / max_jerk_rad_s3)
                   : s / max_accel_rad_s2 + max_accel_rad_s2 / max_jerk_rad_s3;
    return p1 + dp0 + 0.5f * v0 * tb;
}

static void step_position_otg(MotionKernelState *motion,
                              float target_pos_rad,
                              float max_speed_rad_s,
                              float max_accel_rad_s2,
                              float max_jerk_rad_s3,
                              float dt_s)
{
    float pos = motion->otg_pos_rad;
    float vel = motion->otg_vel_rad_s;
    float acc = motion->otg_acc_rad_s2;
    float da = max_jerk_rad_s3 * dt_s;

    if (fabsf(target_pos_rad - pos) <= fmaxf(4.0f * da * dt_s * dt_s, 1e-5f) &&
        fabsf(vel) <= da * dt_s + 1e-4f && fabsf(acc) <= da)
    {
        motion->otg_pos_rad = target_pos_rad;
        motion->otg_vel_rad_s = 0.0f;
        motion->otg_acc_rad_s2 = 0.0f;
        motion->otg_target_rad = target_pos_rad;
        return;
    }

    /* 计算本拍同时满足加加速度、加速度与速度上限的可行加速度区间 [a_lo, a_hi] */
    float a_min = fmaxf(-max_accel_rad_s2, acc - da);
    float a_max = fminf(max_accel_rad_s2, acc + da);
    float margin_hi = max_speed_rad_s - vel - 0.5f * acc * dt_s;
    float margin_lo = max_speed_rad_s + vel + 0.5f * acc * dt_s;
    float lim_hi = margin_hi <= 0.0f ? (2.0f * margin_hi / dt_s)
                                     : (sqrtf(2.0f * max_jerk_rad_s3 * margin_hi) - 0.5f * da);
    float lim_lo = margin_lo <= 0.0f ? (2.0f * margin_lo / dt_s)
                                     : (sqrtf(2.0f * max_jerk_rad_s3 * margin_lo) - 0.5f * da);
    float a_hi = MathFast_Clamp(lim_hi, a_min, a_max);
    float a_lo = MathFast_Clamp(-lim_lo, a_min, a_hi);

    /* 精确制动终点预测：端值优先，仅在切换区间 10 次二分，零超调且 O(1) */
    float next_acc = a_hi;
    if (otg_stop_pos_after_step(pos, vel, acc, a_hi, dt_s, max_accel_rad_s2, max_jerk_rad_s3) >=
        target_pos_rad)
    {
        if (otg_stop_pos_after_step(pos, vel, acc, a_lo, dt_s, max_accel_rad_s2, max_jerk_rad_s3) >
            target_pos_rad)
        {
            next_acc = a_lo;
        }
        else
        {
            float lo = a_lo;
            float hi = a_hi;
            for (unsigned iter = 0U; iter < 10U; ++iter)
            {
                float mid = 0.5f * (lo + hi);
                if (otg_stop_pos_after_step(
                        pos, vel, acc, mid, dt_s, max_accel_rad_s2, max_jerk_rad_s3) <
                    target_pos_rad)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid;
                }
            }
            next_acc = 0.5f * (lo + hi);
        }
    }

    float next_vel =
        MathFast_Clamp(vel + 0.5f * (acc + next_acc) * dt_s, -max_speed_rad_s, max_speed_rad_s);
    motion->otg_pos_rad =
        pos + vel * dt_s + ((1.0f / 3.0f) * acc + (1.0f / 6.0f) * next_acc) * dt_s * dt_s;
    motion->otg_vel_rad_s = next_vel;
    motion->otg_acc_rad_s2 = next_acc;
    motion->otg_target_rad = target_pos_rad;
}

static float run_speed_pi(MotionKernelState *motion,
                          const MotorConfig *cfg,
                          float speed_ref_rad_s,
                          float speed_fb_rad_s,
                          float torque_ff_nm,
                          float dt_s,
                          float current_limit_a)
{
    float dir = (float)cfg->mechanics.output_direction;
    float max_accel = cfg->limits.max_accel_rad_s2;
    float accel_step = max_accel * dt_s;

    motion->speed_ramped_rad_s = MathFast_Clamp(speed_ref_rad_s,
                                                motion->speed_ramped_rad_s - accel_step,
                                                motion->speed_ramped_rad_s + accel_step);

    float ref_accel = (motion->speed_ramped_rad_s - motion->prev_speed_ref_rad_s) / dt_s;
    motion->prev_speed_ref_rad_s = motion->speed_ramped_rad_s;

    float err_rad_s = motion->speed_ramped_rad_s - speed_fb_rad_s;
    float ff_a = cfg->tuning.speed_ff_gain_a_per_rad_s2 * ref_accel * dir +
                 joint_torque_to_motor_iq_a(cfg, torque_ff_nm);

    /* 将关节角速度误差按方向映射到电机轴 Iq 参考 */
    float p_term_a = cfg->tuning.speed_kp * err_rad_s * dir;
    float raw_iq_a = p_term_a + motion->speed_integral_a + ff_a;
    float clamped_iq_a = MathFast_Clamp(raw_iq_a, -current_limit_a, current_limit_a);

    if (fabsf(raw_iq_a - clamped_iq_a) < 1e-6f || (raw_iq_a * err_rad_s * dir < 0.0f))
    {
        motion->speed_integral_a =
            MathFast_Clamp(motion->speed_integral_a + cfg->tuning.speed_ki * err_rad_s * dir * dt_s,
                           -current_limit_a,
                           current_limit_a);
    }
    return clamped_iq_a;
}

void MotionCtrl_Reset(MotionKernelState *motion,
                      float current_joint_pos_rad,
                      float current_joint_vel_rad_s)
{
    memset(motion, 0, sizeof(*motion));
    motion->speed_ramped_rad_s = current_joint_vel_rad_s;
    motion->prev_speed_ref_rad_s = current_joint_vel_rad_s;
    motion->otg_pos_rad = current_joint_pos_rad;
    motion->otg_vel_rad_s = current_joint_vel_rad_s;
    motion->otg_target_rad = current_joint_pos_rad;
    motion->otg_initialized = true;
}

float MotionCtrl_StepOuter(MotionKernelState *motion,
                           const MotorConfig *cfg,
                           const AxisCommand *target,
                           const AxisFeedback *fb,
                           float dt_s,
                           float effective_current_limit_a)
{
    float i_lim_a = MathFast_Clamp(effective_current_limit_a, 0.0f, cfg->limits.current_limit_a);

    switch (target->mode)
    {
    case CTRL_MODE_TORQUE:
    {
        float iq_a = joint_torque_to_motor_iq_a(cfg, target->payload.torque.torque_nm);
        return MathFast_Clamp(iq_a, -i_lim_a, i_lim_a);
    }

    case CTRL_MODE_SPEED:
    {
        float spd_ref = MathFast_Clamp(target->payload.speed.speed_rad_s,
                                       -cfg->limits.max_speed_rad_s,
                                       cfg->limits.max_speed_rad_s);
        return run_speed_pi(motion,
                            cfg,
                            spd_ref,
                            fb->joint_vel_rad_s,
                            target->payload.speed.torque_ff_nm,
                            dt_s,
                            i_lim_a);
    }

    case CTRL_MODE_POSITION_OTG:
    {
        if (!motion->otg_initialized)
        {
            MotionCtrl_Reset(motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
        }
        float pos_target = target->payload.position.pos_rad;
        if (cfg->limits.pos_limit_enabled)
        {
            pos_target =
                MathFast_Clamp(pos_target, cfg->limits.pos_min_rad, cfg->limits.pos_max_rad);
        }
        float max_spd = cfg->limits.max_speed_rad_s;
        if (isfinite(target->payload.position.max_speed_rad_s) &&
            target->payload.position.max_speed_rad_s > 0.0f)
        {
            max_spd = fminf(max_spd, target->payload.position.max_speed_rad_s);
        }
        step_position_otg(motion,
                          pos_target,
                          max_spd,
                          cfg->limits.max_accel_rad_s2,
                          cfg->limits.max_jerk_rad_s3,
                          dt_s);

        float pos_err = motion->otg_pos_rad - fb->joint_pos_rad;
        float vel_err = motion->otg_vel_rad_s - fb->joint_vel_rad_s;
        float speed_cmd = MathFast_Clamp(motion->otg_vel_rad_s + cfg->tuning.pos_kp * pos_err +
                                             cfg->tuning.pos_kd * vel_err,
                                         -cfg->limits.max_speed_rad_s,
                                         cfg->limits.max_speed_rad_s);
        motion->speed_ramped_rad_s = speed_cmd;
        return run_speed_pi(motion, cfg, speed_cmd, fb->joint_vel_rad_s, 0.0f, dt_s, i_lim_a);
    }

    case CTRL_MODE_SYNC_POSITION:
    {
        float pos_target = target->payload.position.pos_rad;
        if (cfg->limits.pos_limit_enabled)
        {
            pos_target =
                MathFast_Clamp(pos_target, cfg->limits.pos_min_rad, cfg->limits.pos_max_rad);
        }
        float speed_cmd = MathFast_Clamp(cfg->tuning.pos_kp * (pos_target - fb->joint_pos_rad) -
                                             cfg->tuning.pos_kd * fb->joint_vel_rad_s,
                                         -cfg->limits.max_speed_rad_s,
                                         cfg->limits.max_speed_rad_s);
        motion->speed_ramped_rad_s = speed_cmd;
        return run_speed_pi(motion, cfg, speed_cmd, fb->joint_vel_rad_s, 0.0f, dt_s, i_lim_a);
    }

#if CFG_ENABLE_MIT_MODE
    case CTRL_MODE_MIT_IMPEDANCE:
    {
        float pos_ref = target->payload.mit.pos_rad;
        if (cfg->limits.pos_limit_enabled)
        {
            pos_ref = MathFast_Clamp(pos_ref, cfg->limits.pos_min_rad, cfg->limits.pos_max_rad);
        }
        float kp = MathFast_Clamp(target->payload.mit.kp, 0.0f, cfg->tuning.mit_kp_max);
        float kd = MathFast_Clamp(target->payload.mit.kd, 0.0f, cfg->tuning.mit_kd_max);
        float tau_ff = MathFast_Clamp(target->payload.mit.torque_ff_nm,
                                      -cfg->tuning.mit_tau_max_nm,
                                      cfg->tuning.mit_tau_max_nm);
        float tau_nm = kp * (pos_ref - fb->joint_pos_rad) +
                       kd * (target->payload.mit.vel_rad_s - fb->joint_vel_rad_s) + tau_ff;
        tau_nm = MathFast_Clamp(tau_nm, -cfg->tuning.mit_tau_max_nm, cfg->tuning.mit_tau_max_nm);
        float iq_a = joint_torque_to_motor_iq_a(cfg, tau_nm);
        return MathFast_Clamp(iq_a, -i_lim_a, i_lim_a);
    }
#endif

    default:
        return 0.0f;
    }
}
