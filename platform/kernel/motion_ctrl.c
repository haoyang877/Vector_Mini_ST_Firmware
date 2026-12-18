#include "motion_ctrl.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

#ifndef CFG_ENABLE_MIT_MODE
#define CFG_ENABLE_MIT_MODE 1
#endif

#ifndef CFG_ENABLE_LOAD_NOTCH
#define CFG_ENABLE_LOAD_NOTCH 1
#endif

static float otg_stop_pos_after_step(
    float pos, float vel, float acc, float next_acc, float dt_s, float max_accel, float max_jerk)
{
    float v1 = vel + 0.5f * (acc + next_acc) * dt_s;
    float p1 = pos + vel * dt_s + ((1.0f / 3.0f) * acc + (1.0f / 6.0f) * next_acc) * dt_s * dt_s;
    float t0 = fabsf(next_acc) / max_jerk;
    float v0 = v1 + 0.5f * next_acc * t0;
    float dp0 = v1 * t0 + (1.0f / 3.0f) * next_acc * t0 * t0;
    float s = fabsf(v0);
    float tb = s * max_jerk <= max_accel * max_accel ? 2.0f * sqrtf(s / max_jerk)
                                                     : s / max_accel + max_accel / max_jerk;
    return p1 + dp0 + 0.5f * v0 * tb;
}

static void step_position_otg(MotionKernelState *motion,
                              float target_pos,
                              float max_speed,
                              float max_accel,
                              float max_jerk,
                              float dt_s)
{
    float pos = motion->otg_pos;
    float vel = motion->otg_vel;
    float acc = motion->otg_acc;
    float da = max_jerk * dt_s;

    if (fabsf(target_pos - pos) <= fmaxf(4.0f * da * dt_s * dt_s, 1e-5f) &&
        fabsf(vel) <= da * dt_s + 1e-4f && fabsf(acc) <= da)
    {
        motion->otg_pos = target_pos;
        motion->otg_vel = 0.0f;
        motion->otg_acc = 0.0f;
        motion->otg_target = target_pos;
        return;
    }

    float a_min = fmaxf(-max_accel, acc - da);
    float a_max = fminf(max_accel, acc + da);
    float margin_hi = max_speed - vel - 0.5f * acc * dt_s;
    float margin_lo = max_speed + vel + 0.5f * acc * dt_s;
    float lim_hi = margin_hi <= 0.0f ? (2.0f * margin_hi / dt_s)
                                     : (sqrtf(2.0f * max_jerk * margin_hi) - 0.5f * da);
    float lim_lo = margin_lo <= 0.0f ? (2.0f * margin_lo / dt_s)
                                     : (sqrtf(2.0f * max_jerk * margin_lo) - 0.5f * da);
    float a_hi = MathFast_Clamp(lim_hi, a_min, a_max);
    float a_lo = MathFast_Clamp(-lim_lo, a_min, a_hi);

    float next_acc = a_hi;
    if (otg_stop_pos_after_step(pos, vel, acc, a_hi, dt_s, max_accel, max_jerk) >= target_pos)
    {
        if (otg_stop_pos_after_step(pos, vel, acc, a_lo, dt_s, max_accel, max_jerk) > target_pos)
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
                if (otg_stop_pos_after_step(pos, vel, acc, mid, dt_s, max_accel, max_jerk) <
                    target_pos)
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

    float next_vel = MathFast_Clamp(vel + 0.5f * (acc + next_acc) * dt_s, -max_speed, max_speed);
    motion->otg_pos =
        pos + vel * dt_s + ((1.0f / 3.0f) * acc + (1.0f / 6.0f) * next_acc) * dt_s * dt_s;
    motion->otg_vel = next_vel;
    motion->otg_acc = next_acc;
    motion->otg_target = target_pos;
}

#ifndef CFG_ENABLE_DIRECT_DRIVE_HOLD
#define CFG_ENABLE_DIRECT_DRIVE_HOLD 0
#endif

#if CFG_ENABLE_DIRECT_DRIVE_HOLD
#define DD_DIRECT_GEAR_THRESHOLD 2.0f
#define DD_POS_VEL_LPF_HZ 35.0f
#define DD_HOLD_LOCK_POS_ERR_RAD 0.0010f
#define DD_HOLD_LOCK_VEL_RAD_S 0.03f
#define DD_HOLD_UNLOCK_POS_ERR_RAD 0.0015f
#define DD_HOLD_UNLOCK_VEL_RAD_S 0.08f
#define DD_HOLD_SETTLE_TIME_S 0.050f

static float filter_pos_vel_if_direct_drive(MotionKernelState *motion,
                                            const MotorConfig *cfg,
                                            const LoadModel *load,
                                            float raw_vel,
                                            float dt_s)
{
    if (load->transmission.trans_ratio_rad_per_unit < DD_DIRECT_GEAR_THRESHOLD &&
        cfg->tuning.pos_kd > 0.0f)
    {
        /* 1:1 高阻尼直驱位置环（Roll）沿用现役 35 Hz 测速低通，防止 pos_kd 放大磁编量化噪触发振荡 */
        const float ratio = PLAT_TWO_PI * DD_POS_VEL_LPF_HZ * dt_s;
        const float alpha = ratio / (1.0f + ratio);
        if (!motion->pos_vel_lpf_init)
        {
            motion->pos_vel_lpf = raw_vel;
            motion->pos_vel_lpf_init = true;
        }
        else
        {
            motion->pos_vel_lpf += alpha * (raw_vel - motion->pos_vel_lpf);
        }
        return motion->pos_vel_lpf;
    }
    motion->pos_vel_lpf = raw_vel;
    motion->pos_vel_lpf_init = true;
    return raw_vel;
}

static bool update_direct_drive_hold(
    MotionKernelState *motion, bool otg_finished, float pos_err, float vel_fb, float dt_s)
{
    if (!otg_finished)
    {
        motion->hold_phase = (uint8_t)DD_HOLD_INACTIVE;
        motion->hold_settle_s = 0.0f;
        return false;
    }
    if (motion->hold_phase == (uint8_t)DD_HOLD_LOCKED)
    {
        if (fabsf(pos_err) > DD_HOLD_UNLOCK_POS_ERR_RAD || fabsf(vel_fb) > DD_HOLD_UNLOCK_VEL_RAD_S)
        {
            motion->hold_phase = (uint8_t)DD_HOLD_SETTLING;
            motion->hold_settle_s = 0.0f;
            return false;
        }
        return true;
    }
    motion->hold_phase = (uint8_t)DD_HOLD_SETTLING;
    if (fabsf(pos_err) <= DD_HOLD_LOCK_POS_ERR_RAD && fabsf(vel_fb) <= DD_HOLD_LOCK_VEL_RAD_S)
    {
        motion->hold_settle_s += dt_s;
        if (motion->hold_settle_s >= DD_HOLD_SETTLE_TIME_S)
        {
            motion->hold_phase = (uint8_t)DD_HOLD_LOCKED;
            return true;
        }
    }
    else
    {
        motion->hold_settle_s = 0.0f;
    }
    return false;
}
#else
static inline float filter_pos_vel_if_direct_drive(MotionKernelState *motion,
                                                   const MotorConfig *cfg,
                                                   const LoadModel *load,
                                                   float raw_vel,
                                                   float dt_s)
{
    (void)motion;
    (void)cfg;
    (void)load;
    (void)dt_s;
    return raw_vel;
}

static inline bool update_direct_drive_hold(
    MotionKernelState *motion, bool otg_finished, float pos_err, float vel_fb, float dt_s)
{
    (void)motion;
    (void)otg_finished;
    (void)pos_err;
    (void)vel_fb;
    (void)dt_s;
    return false;
}
#endif

static float run_speed_pi_effort(MotionKernelState *motion,
                                 const MotorConfig *cfg,
                                 const LoadModel *load,
                                 float pos_fb,
                                 float speed_ref,
                                 float ff_vel_ref,
                                 float ref_accel,
                                 bool ramp_speed,
                                 bool freeze_integral,
                                 float speed_fb,
                                 float ext_ff_effort,
                                 float dob_comp_effort,
                                 float dt_s,
                                 float max_output_effort)
{
    if (ramp_speed)
    {
        float accel_step = cfg->limits.max_accel * dt_s;
        motion->speed_ramped = MathFast_Clamp(
            speed_ref, motion->speed_ramped - accel_step, motion->speed_ramped + accel_step);
        ref_accel = (motion->speed_ramped - motion->prev_speed_ref) / dt_s;
        ff_vel_ref = motion->speed_ramped;
    }
    else
    {
        motion->speed_ramped = speed_ref;
    }
    motion->prev_speed_ref = motion->speed_ramped;

    float err = motion->speed_ramped - speed_fb;
    /* 物理负载动力学前馈（仅吃轨迹前馈速度 ff_vel_ref，不吃闭环误差项）+ 外部前馈 + DOB 残差抵消 */
    float ff_effort = LoadModel_ComputeFeedforwardEffort(load, pos_fb, ff_vel_ref, ref_accel) +
                      ext_ff_effort + dob_comp_effort;

    /* 后向欧拉 + Back-Calculation 抗饱和速度 PI；直驱到位 HOLD 态冻结误差积分保留支撑转矩 */
    float p_effort = cfg->tuning.speed_kp * err;
    float int_cand = freeze_integral
                         ? motion->speed_integral_effort
                         : (motion->speed_integral_effort + cfg->tuning.speed_ki * err * dt_s);
    float raw_effort = p_effort + int_cand + ff_effort;
    float clamped = MathFast_Clamp(raw_effort, -max_output_effort, max_output_effort);
    motion->speed_integral_effort =
        MathFast_Clamp(int_cand + 0.5f * (clamped - raw_effort), -max_output_effort, max_output_effort);
    return clamped;
}

void MotionCtrl_Reset(MotionKernelState *motion, float current_pos, float current_vel)
{
    memset(motion, 0, sizeof(*motion));
    motion->speed_ramped = current_vel;
    motion->prev_speed_ref = current_vel;
    motion->otg_pos = current_pos;
    motion->otg_vel = current_vel;
    motion->otg_target = current_pos;
    motion->pos_vel_lpf = current_vel;
    motion->pos_vel_lpf_init = true;
    motion->otg_initialized = true;
}

float MotionCtrl_StepOuter(MotionKernelState *motion,
                           LoadFilterBank *filters,
                           const MotorConfig *cfg,
                           const LoadModel *load,
                           const AxisCommand *target,
                           const AxisFeedback *fb,
                           float dob_comp_effort,
                           float dt_s,
                           float effective_current_limit_a)
{
    float i_lim_a = MathFast_Clamp(effective_current_limit_a, 0.0f, cfg->limits.current_limit_a);
    float kt = cfg->electrical.torque_constant_nm_per_a;
    if (kt <= 1e-6f)
    {
        return 0.0f;
    }

    /* 计算当前输出端允许的广义出力上限（同时受电机电流上限与减速机结构红线双重约束） */
    float max_effort_from_i = i_lim_a * kt * load->transmission.trans_ratio_rad_per_unit *
                              load->transmission.drive_efficiency;
    float max_out_effort = max_effort_from_i;
    if (load->protection.max_output_effort > 0.0f &&
        load->protection.max_output_effort < max_out_effort)
    {
        max_out_effort = load->protection.max_output_effort;
    }

    float effort_cmd = 0.0f;
    switch (target->mode)
    {
    case CTRL_MODE_CURRENT_IQ:
        /* 现役主控模式 1 直接给电机侧 Iq (A)，零传动效率折算误差 */
        return MathFast_Clamp(target->payload.current.iq_a, -i_lim_a, i_lim_a);

    case CTRL_MODE_TORQUE:
        effort_cmd =
            MathFast_Clamp(target->payload.torque.torque_nm, -max_out_effort, max_out_effort);
        break;

    case CTRL_MODE_SPEED:
    {
        float spd_ref = MathFast_Clamp(
            target->payload.speed.speed_rad_s, -cfg->limits.max_speed, cfg->limits.max_speed);
        effort_cmd = run_speed_pi_effort(motion,
                                         cfg,
                                         load,
                                         fb->joint_pos_rad,
                                         spd_ref,
                                         spd_ref,
                                         0.0f,
                                         true,
                                         false,
                                         fb->joint_vel_rad_s,
                                         target->payload.speed.torque_ff_nm,
                                         dob_comp_effort,
                                         dt_s,
                                         max_out_effort);
        break;
    }

    case CTRL_MODE_POSITION_OTG:
    {
        if (!motion->otg_initialized)
        {
            MotionCtrl_Reset(motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
        }
        float pos_target = target->payload.position.pos_rad;
        if (cfg->limits.pos_limit_enabled && !target->payload.position.unlimited)
        {
            pos_target = MathFast_Clamp(pos_target, cfg->limits.pos_min, cfg->limits.pos_max);
        }
        float max_spd = cfg->limits.max_speed;
        if (isfinite(target->payload.position.max_speed_rad_s) &&
            target->payload.position.max_speed_rad_s > 0.0f)
        {
            max_spd = fminf(max_spd, target->payload.position.max_speed_rad_s);
        }
        step_position_otg(
            motion, pos_target, max_spd, cfg->limits.max_accel, cfg->limits.max_jerk, dt_s);

        float pos_err = motion->otg_pos - fb->joint_pos_rad;
        float vel_fb = filter_pos_vel_if_direct_drive(motion, cfg, load, fb->joint_vel_rad_s, dt_s);
        bool otg_finished =
            (motion->otg_pos == pos_target && motion->otg_vel == 0.0f && motion->otg_acc == 0.0f);
        bool freeze_int =
            (load->transmission.trans_ratio_rad_per_unit < 2.0f && cfg->tuning.pos_kd > 0.0f) &&
            update_direct_drive_hold(motion, otg_finished, pos_err, vel_fb, dt_s);
        /* 对齐现役 position_control：otg_vel + Kp*pos_err - Kd*vel_fb，避免 (1+Kd)*otg_vel 过冲 */
        float speed_cmd = MathFast_Clamp(motion->otg_vel + cfg->tuning.pos_kp * pos_err -
                                             cfg->tuning.pos_kd * vel_fb,
                                         -cfg->limits.max_speed,
                                         cfg->limits.max_speed);
        effort_cmd = run_speed_pi_effort(motion,
                                         cfg,
                                         load,
                                         fb->joint_pos_rad,
                                         speed_cmd,
                                         motion->otg_vel,
                                         motion->otg_acc,
                                         false,
                                         freeze_int,
                                         vel_fb,
                                         0.0f,
                                         dob_comp_effort,
                                         dt_s,
                                         max_out_effort);
        break;
    }

    case CTRL_MODE_SYNC_POSITION:
    {
        float pos_target = target->payload.position.pos_rad;
        if (cfg->limits.pos_limit_enabled && !target->payload.position.unlimited)
        {
            pos_target = MathFast_Clamp(pos_target, cfg->limits.pos_min, cfg->limits.pos_max);
        }
        float speed_cmd = MathFast_Clamp(cfg->tuning.pos_kp * (pos_target - fb->joint_pos_rad) -
                                             cfg->tuning.pos_kd * fb->joint_vel_rad_s,
                                         -cfg->limits.max_speed,
                                         cfg->limits.max_speed);
        effort_cmd = run_speed_pi_effort(motion,
                                         cfg,
                                         load,
                                         fb->joint_pos_rad,
                                         speed_cmd,
                                         0.0f,
                                         0.0f,
                                         false,
                                         false,
                                         fb->joint_vel_rad_s,
                                         0.0f,
                                         dob_comp_effort,
                                         dt_s,
                                         max_out_effort);
        break;
    }

#if CFG_ENABLE_MIT_MODE
    case CTRL_MODE_MIT_IMPEDANCE:
    {
        float pos_ref = target->payload.mit.pos_rad;
        if (cfg->limits.pos_limit_enabled)
        {
            pos_ref = MathFast_Clamp(pos_ref, cfg->limits.pos_min, cfg->limits.pos_max);
        }
        float kp = MathFast_Clamp(target->payload.mit.kp, 0.0f, cfg->tuning.mit_kp_max);
        float kd = MathFast_Clamp(target->payload.mit.kd, 0.0f, cfg->tuning.mit_kd_max);
        float eff_ff = MathFast_Clamp(target->payload.mit.torque_ff_nm,
                                      -cfg->tuning.mit_effort_max,
                                      cfg->tuning.mit_effort_max);
        float load_ff = LoadModel_ComputeFeedforwardEffort(
            load, fb->joint_pos_rad, target->payload.mit.vel_rad_s, 0.0f);
        float total = kp * (pos_ref - fb->joint_pos_rad) +
                      kd * (target->payload.mit.vel_rad_s - fb->joint_vel_rad_s) + eff_ff +
                      load_ff + dob_comp_effort;
        effort_cmd = MathFast_Clamp(total,
                                    -fminf(cfg->tuning.mit_effort_max, max_out_effort),
                                    fminf(cfg->tuning.mit_effort_max, max_out_effort));
        break;
    }
#endif

    default:
        return 0.0f;
    }

    /* 广义传动逆变换（区分正驱/反驱效率） → 电机轴 Iq → Biquad 陷波/低通滤波 → 最终电流硬钳位 */
    float motor_tau_nm = LoadModel_OutputEffortToMotorTorque(load, effort_cmd, fb->joint_vel_rad_s);
    float iq_raw_a = motor_tau_nm / kt;
#if CFG_ENABLE_LOAD_NOTCH
    if (filters != NULL)
    {
        iq_raw_a = LoadFilterBank_Step(filters, iq_raw_a);
    }
#else
    (void)filters;
#endif
    return MathFast_Clamp(iq_raw_a, -i_lim_a, i_lim_a);
}

#if CFG_ENABLE_CYCLIC_STREAM
/* 周期 MIT 4 kHz 末端积分、换向制动加速与直驱静稳退流常量 */
#define MIT_BRAKE_REVERSAL_S 0.040f
#define MIT_INTEGRAL_RELEASE_S 0.060f
#define MIT_INTEGRAL_ERROR_CAP_RAD 0.034906585f /* 输出轴 2° */
#define MIT_SETTLED_CREEP_MIN_RAD_S 0.010f      /* 输出轴 0.57°/s */
#define MIT_SETTLED_CREEP_MAX_RAD_S 0.070f      /* 输出轴 4.0°/s */
#define MIT_SETTLED_LEAD_S 0.035f               /* 35 ms 预测冻结防过冲 */
#define MIT_SETTLED_WINDOW_RAD 0.000872665f     /* 输出轴 0.05° 预测窗 */
#define MIT_ROLL_DEADBAND_RAD 0.00215f          /* 直驱轴静稳死区 0.123° */
#define MIT_ROLL_FULL_RAD 0.00279f              /* 直驱轴 0.16° 全权重 */
#define MIT_SETTLED_DEADBAND_RAD 0.00227f       /* 减速轴 0.13° 死区冻结 */
#define MIT_ROLL_UNLOAD_A_S 1.5f                /* 直驱轴静稳退流速率 A/s */
#define MIT_MOTION_SPEED_FULL_RAD_S 0.55f       /* 减速轴低速全权扰动积分上限 */
#define MIT_MOTION_SPEED_ZERO_RAD_S 1.05f       /* 减速轴高速卸载门限 */
#define MIT_MOTION_INTEGRAL_CURRENT_RATIO 0.06f /* 减速轴运动期积分上限 6% 限流 */
#define MIT_MOTION_CLOSING_FREEZE_RAD_S 0.06f   /* 追近超参考 3.4°/s 冻结同向积分 */
#define MIT_ROLL_MOTION_FULL_RAD_S 0.35f        /* 直驱轴减速尾段全权上限 */
#define MIT_ROLL_MOTION_ZERO_RAD_S 0.70f        /* 直驱轴高速卸载门限 */
#define MIT_ROLL_MOTION_CURRENT_RATIO 0.24f     /* 直驱轴减速尾段积分上限 24% 限流 */

void MotionCtrl_BeginOtgBrake(MotionKernelState *motion,
                              float pos_rad,
                              float vel_rad_s,
                              float acc_rad_s2,
                              float max_accel,
                              float max_jerk)
{
    float stop_pos =
        otg_stop_pos_after_step(pos_rad, vel_rad_s, acc_rad_s2, acc_rad_s2, 0.0f, max_accel, max_jerk);
    motion->otg_pos = pos_rad;
    motion->otg_vel = vel_rad_s;
    motion->otg_acc = acc_rad_s2;
    motion->otg_target = isfinite(stop_pos) ? stop_pos : pos_rad;
    motion->otg_initialized = true;
}

bool MotionCtrl_StepOtgBrake(MotionKernelState *motion,
                             float max_speed,
                             float max_accel,
                             float max_jerk,
                             float dt_s)
{
    step_position_otg(motion, motion->otg_target, max_speed, max_accel, max_jerk, dt_s);
    float da = max_jerk * dt_s;
    return fabsf(motion->otg_pos - motion->otg_target) <= fmaxf(4.0f * da * dt_s * dt_s, 1e-4f) &&
           fabsf(motion->otg_vel) <= da * dt_s + 1e-3f && fabsf(motion->otg_acc) <= da + 1e-2f;
}

float MotionCtrl_StepCyclicCascade(MotionKernelState *motion,
                                   LoadFilterBank *filters,
                                   const MotorConfig *cfg,
                                   const LoadModel *load,
                                   float ref_pos_rad,
                                   float ref_vel_rad_s,
                                   float ref_acc_rad_s2,
                                   const AxisFeedback *fb,
                                   float dob_comp_effort,
                                   float dt_s,
                                   float effective_current_limit_a)
{
    float i_lim_a = MathFast_Clamp(effective_current_limit_a, 0.0f, cfg->limits.current_limit_a);
    float kt = cfg->electrical.torque_constant_nm_per_a;
    if (kt <= 1e-6f)
    {
        return 0.0f;
    }
    float max_out_effort = i_lim_a * kt * load->transmission.trans_ratio_rad_per_unit *
                           load->transmission.drive_efficiency;
    if (load->protection.max_output_effort > 0.0f &&
        load->protection.max_output_effort < max_out_effort)
    {
        max_out_effort = load->protection.max_output_effort;
    }
    motion->otg_pos = ref_pos_rad;
    motion->otg_vel = ref_vel_rad_s;
    motion->otg_acc = ref_acc_rad_s2;
    motion->otg_initialized = true;

    float vel_fb = filter_pos_vel_if_direct_drive(motion, cfg, load, fb->joint_vel_rad_s, dt_s);
    float pos_err = ref_pos_rad - fb->joint_pos_rad;
    float speed_cmd = MathFast_Clamp(
        ref_vel_rad_s + cfg->tuning.pos_kp * pos_err - cfg->tuning.pos_kd * vel_fb,
        -cfg->limits.max_speed,
        cfg->limits.max_speed);
    float effort_cmd = run_speed_pi_effort(motion,
                                           cfg,
                                           load,
                                           fb->joint_pos_rad,
                                           speed_cmd,
                                           ref_vel_rad_s,
                                           ref_acc_rad_s2,
                                           false,
                                           false,
                                           vel_fb,
                                           0.0f,
                                           dob_comp_effort,
                                           dt_s,
                                           max_out_effort);
    float motor_tau_nm = LoadModel_OutputEffortToMotorTorque(load, effort_cmd, fb->joint_vel_rad_s);
    float iq_raw_a = motor_tau_nm / kt;
#if CFG_ENABLE_LOAD_NOTCH
    if (filters != NULL)
    {
        iq_raw_a = LoadFilterBank_Step(filters, iq_raw_a);
    }
#else
    (void)filters;
#endif
    return MathFast_Clamp(iq_raw_a, -i_lim_a, i_lim_a);
}

static float mit_terminal_current(CyclicMitCtrl *mit,
                                  float base_a,
                                  float err_out_rad,
                                  float out_vel_rad_s,
                                  float out_vel_lpf_rad_s,
                                  float previous_a,
                                  float slew_a,
                                  float current_limit_a,
                                  bool geared,
                                  float out_dir_sign,
                                  float dt_s)
{
    const float limit_a =
        mit->integral_limit_a < current_limit_a ? mit->integral_limit_a : current_limit_a;
    const float max_release_a = limit_a * (dt_s / MIT_INTEGRAL_RELEASE_S);
    const float release_a = slew_a < max_release_a ? slew_a : max_release_a;
    float integral_a = MathFast_Clamp(mit->integral_a, -limit_a, limit_a);
    float weight = 0.0f;
    float clamp_a = limit_a;
    const float err_motor_sign = err_out_rad * out_dir_sign;

    if (!mit->settled)
    {
        const float ref_out = fabsf(mit->ref_vel_rad_s);
        const float v_full = geared ? MIT_MOTION_SPEED_FULL_RAD_S : MIT_ROLL_MOTION_FULL_RAD_S;
        const float v_zero = geared ? MIT_MOTION_SPEED_ZERO_RAD_S : MIT_ROLL_MOTION_ZERO_RAD_S;
        float motion_lim =
            (geared ? MIT_MOTION_INTEGRAL_CURRENT_RATIO : MIT_ROLL_MOTION_CURRENT_RATIO) *
            current_limit_a;
        if (motion_lim > limit_a)
        {
            motion_lim = limit_a;
        }
        if (ref_out < v_zero)
        {
            weight = ref_out <= v_full ? 1.0f : (v_zero - ref_out) / (v_zero - v_full);
        }
        if (weight <= 0.0f)
        {
            integral_a -= MathFast_Clamp(integral_a, -release_a, release_a);
        }
        else if (fabsf(integral_a) > motion_lim)
        {
            const float excess = integral_a - MathFast_Clamp(integral_a, -motion_lim, motion_lim);
            integral_a -= MathFast_Clamp(excess, -release_a, release_a);
            weight = 0.0f;
        }
        else
        {
            clamp_a = motion_lim;
            if (err_out_rad != 0.0f && integral_a * err_motor_sign >= 0.0f)
            {
                const float dir = err_out_rad > 0.0f ? 1.0f : -1.0f;
                const float rel_close = dir * (out_vel_lpf_rad_s - mit->ref_vel_rad_s);
                if (rel_close > MIT_MOTION_CLOSING_FREEZE_RAD_S)
                {
                    weight = 0.0f;
                }
            }
        }
    }
    else
    {
        const float err_out = fabsf(err_out_rad);
        const float deadband = geared ? MIT_SETTLED_DEADBAND_RAD : MIT_ROLL_DEADBAND_RAD;
        if (err_out > deadband)
        {
            const float sign_err = err_out_rad >= 0.0f ? 1.0f : -1.0f;
            const float c_lpf = sign_err * out_vel_lpf_rad_s;
            const float c_raw = 0.5f * sign_err * out_vel_rad_s;
            float closing = c_lpf > c_raw ? c_lpf : c_raw;
            if (closing < 0.0f)
            {
                closing = 0.0f;
            }
            if (closing <= MIT_SETTLED_CREEP_MIN_RAD_S)
            {
                weight = 1.0f;
            }
            else if (closing < MIT_SETTLED_CREEP_MAX_RAD_S &&
                     (err_out - MIT_SETTLED_LEAD_S * closing) > MIT_SETTLED_WINDOW_RAD)
            {
                weight = (MIT_SETTLED_CREEP_MAX_RAD_S - closing) *
                         (1.0f / (MIT_SETTLED_CREEP_MAX_RAD_S - MIT_SETTLED_CREEP_MIN_RAD_S));
            }
            if (!geared && err_out < MIT_ROLL_FULL_RAD)
            {
                weight *= (err_out - MIT_ROLL_DEADBAND_RAD) *
                          (1.0f / (MIT_ROLL_FULL_RAD - MIT_ROLL_DEADBAND_RAD));
            }
        }
        else if (!geared && fabsf(out_vel_lpf_rad_s) <= MIT_SETTLED_CREEP_MIN_RAD_S &&
                 integral_a * previous_a > 0.0f)
        {
            const float unload_a =
                MIT_ROLL_UNLOAD_A_S * dt_s *
                (0.35f + 0.65f * (1.0f - err_out * (1.0f / MIT_ROLL_DEADBAND_RAD)));
            const float step_a = unload_a < slew_a ? unload_a : slew_a;
            integral_a -= MathFast_Clamp(integral_a, -step_a, step_a);
        }
    }

    if (weight > 0.0f)
    {
        if ((!mit->settled || geared) && integral_a * err_motor_sign < 0.0f)
        {
            weight *= 4.0f;
        }
        const float step_a =
            weight * mit->ki_a_per_out_rad_s * dt_s *
            MathFast_Clamp(err_out_rad, -MIT_INTEGRAL_ERROR_CAP_RAD, MIT_INTEGRAL_ERROR_CAP_RAD);
        if (step_a != 0.0f)
        {
            const float dir = step_a > 0.0f ? 1.0f : -1.0f;
            const float bound_a =
                MathFast_Clamp(previous_a + dir * slew_a, -current_limit_a, current_limit_a);
            const float remaining_a = dir * (bound_a - (base_a + integral_a));
            if (remaining_a > 0.0f)
            {
                integral_a += dir * MathFast_Clamp(dir * step_a, 0.0f, remaining_a);
                integral_a = MathFast_Clamp(integral_a, -clamp_a, clamp_a);
            }
        }
    }
    mit->integral_a = integral_a;
    return integral_a;
}

float MotionCtrl_StepCyclicMit(CyclicMitCtrl *mit,
                               MotionKernelState *motion,
                               const MotorConfig *cfg,
                               const LoadModel *load,
                               const AxisFeedback *fb,
                               float prev_iq_a,
                               float dt_s,
                               float effective_current_limit_a)
{
    const float current_limit_a =
        MathFast_Clamp(effective_current_limit_a, 0.0f, cfg->limits.current_limit_a);
    const float gear = load->transmission.trans_ratio_rad_per_unit >= 1.0f
                           ? load->transmission.trans_ratio_rad_per_unit
                           : 1.0f;
    const float out_dir = (load->transmission.output_direction < 0) ? -1.0f : 1.0f;
    const bool geared = gear >= 2.0f;
    const float damping_vel = geared ? fb->joint_vel_rad_s : mit->out_vel_lpf_rad_s;
    const float err_out_rad = mit->ref_pos_rad - fb->joint_pos_rad;
    const float base_a = (mit->kp_nm_per_rad * err_out_rad +
                          mit->kd_nm_per_rad_s * (mit->ref_vel_rad_s - damping_vel) +
                          mit->ref_ff_nm) *
                         mit->iq_per_nm;
    float requested_a = base_a + (mit->terminal_integral ? mit->integral_a : 0.0f);
    float slew_a = mit->slew_a_per_tick;

    /* 制动/换向期自动放宽斜率至 40 ms 全程反转，防止旧驱动力矩在换向瞬间继续加速 */
    if (fabsf(fb->joint_vel_rad_s) > MIT_SETTLED_CREEP_MIN_RAD_S &&
        (requested_a - prev_iq_a) * fb->rotor_vel_rad_s < 0.0f)
    {
        slew_a = fmaxf(slew_a, current_limit_a * (2.0f * dt_s / MIT_BRAKE_REVERSAL_S));
    }
    if (mit->terminal_integral)
    {
        requested_a = base_a + mit_terminal_current(mit,
                                                    base_a,
                                                    err_out_rad,
                                                    fb->joint_vel_rad_s,
                                                    mit->out_vel_lpf_rad_s,
                                                    prev_iq_a,
                                                    slew_a,
                                                    current_limit_a,
                                                    geared,
                                                    out_dir,
                                                    dt_s);
    }

    float iq_out_a = MathFast_Clamp(
        MathFast_Clamp(requested_a, prev_iq_a - slew_a, prev_iq_a + slew_a),
        -current_limit_a,
        current_limit_a);

    /* 同步跟踪外环状态，使 15 ms 缺流或显式 DISARM 交还普通位置环时零转矩跳变 */
    float kt = cfg->electrical.torque_constant_nm_per_a;
    float tracked_effort = iq_out_a * kt * gear * out_dir * load->transmission.drive_efficiency;
    motion->speed_integral_effort = tracked_effort;
    motion->speed_ramped = mit->ref_vel_rad_s;
    motion->prev_speed_ref = mit->ref_vel_rad_s;
    motion->otg_pos = mit->ref_pos_rad;
    motion->otg_vel = mit->ref_vel_rad_s;
    motion->otg_acc = 0.0f;
    motion->otg_target = mit->ref_pos_rad;
    motion->pos_vel_lpf = fb->joint_vel_rad_s;
    motion->pos_vel_lpf_init = true;
    motion->hold_phase = (uint8_t)DD_HOLD_INACTIVE;
    motion->hold_settle_s = 0.0f;
    motion->otg_initialized = true;
    return iq_out_a;
}
#endif
