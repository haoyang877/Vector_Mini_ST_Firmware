#include "motion_ctrl.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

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

#if CFG_ENABLE_DIRECT_DRIVE_HOLD
#define DD_POS_VEL_LPF_HZ 35.0f
#define DD_HOLD_LOCK_POS_ERR_RAD 0.0010f
#define DD_HOLD_LOCK_VEL_RAD_S 0.03f
#define DD_HOLD_UNLOCK_POS_ERR_RAD 0.0015f
#define DD_HOLD_UNLOCK_VEL_RAD_S 0.08f
#define DD_HOLD_SETTLE_TIME_S 0.050f

static inline bool use_direct_drive_damping_policy(const MotorConfig *cfg, const LoadModel *load)
{
    return LoadModel_IsDirectDrive(load) && cfg->tuning.pos_kd > 0.0f;
}

static float filter_pos_vel_if_direct_drive(MotionKernelState *motion,
                                            const MotorConfig *cfg,
                                            const LoadModel *load,
                                            float raw_vel,
                                            float dt_s)
{
    if (use_direct_drive_damping_policy(cfg, load))
    {
        /* 1:1 高阻尼直驱位置环沿用 35 Hz 测速低通，防止 pos_kd 放大磁编量化噪触发振荡 */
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

static bool update_direct_drive_hold(MotionKernelState *motion,
                                     const MotorConfig *cfg,
                                     const LoadModel *load,
                                     bool otg_finished,
                                     float pos_err,
                                     float vel_fb,
                                     float dt_s)
{
    if (!use_direct_drive_damping_policy(cfg, load))
    {
        return false;
    }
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

static inline bool update_direct_drive_hold(MotionKernelState *motion,
                                            const MotorConfig *cfg,
                                            const LoadModel *load,
                                            bool otg_finished,
                                            float pos_err,
                                            float vel_fb,
                                            float dt_s)
{
    (void)motion;
    (void)cfg;
    (void)load;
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

    /* 条件积分抗饱和速度 PI：饱和时仅冻结同向积分（绝不因加速前馈/P 项短时饱和把积分器反向抽负）；
     * 直驱到位 HOLD 态冻结误差积分保留静稳支撑转矩。 */
    float p_effort = cfg->tuning.speed_kp * err;
    float raw_pre = p_effort + motion->speed_integral_effort + ff_effort;
    bool sat_hi = (raw_pre > max_output_effort);
    bool sat_lo = (raw_pre < -max_output_effort);
    if (!freeze_integral && ((!sat_hi && !sat_lo) || (sat_hi && err < 0.0f) || (sat_lo && err > 0.0f)))
    {
        motion->speed_integral_effort = MathFast_Clamp(
            motion->speed_integral_effort + cfg->tuning.speed_ki * err * dt_s,
            -max_output_effort,
            max_output_effort);
    }
    return MathFast_Clamp(
        p_effort + motion->speed_integral_effort + ff_effort, -max_output_effort, max_output_effort);
}

#if CFG_ENABLE_MIT_MODE
static inline float compute_mit_effort(const MotorConfig *cfg,
                                       const LoadModel *load,
                                       const AxisCommand *target,
                                       const AxisFeedback *fb,
                                       float dob_comp_effort,
                                       float max_out_effort)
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
                  kd * (target->payload.mit.vel_rad_s - fb->joint_vel_rad_s) + eff_ff + load_ff +
                  dob_comp_effort;
    float lim = fminf(cfg->tuning.mit_effort_max, max_out_effort);
    return MathFast_Clamp(total, -lim, lim);
}
#else
static inline float compute_mit_effort(const MotorConfig *cfg,
                                       const LoadModel *load,
                                       const AxisCommand *target,
                                       const AxisFeedback *fb,
                                       float dob_comp_effort,
                                       float max_out_effort)
{
    (void)cfg;
    (void)load;
    (void)target;
    (void)fb;
    (void)dob_comp_effort;
    (void)max_out_effort;
    return 0.0f;
}
#endif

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
            update_direct_drive_hold(motion, cfg, load, otg_finished, pos_err, vel_fb, dt_s);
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

    case CTRL_MODE_MIT_IMPEDANCE:
        if (!CFG_ENABLE_MIT_MODE)
        {
            return 0.0f;
        }
        effort_cmd = compute_mit_effort(cfg, load, target, fb, dob_comp_effort, max_out_effort);
        break;

    default:
        return 0.0f;
    }

    /* 广义传动逆变换（区分正驱/反驱效率） → 电机轴 Iq → Biquad 陷波/低通滤波 → 最终电流硬钳位 */
    float motor_tau_nm = LoadModel_OutputEffortToMotorTorque(load, effort_cmd, fb->joint_vel_rad_s);
    float iq_raw_a = motor_tau_nm / kt;
    if (filters != NULL)
    {
        iq_raw_a = LoadFilterBank_Step(filters, iq_raw_a);
    }
    return MathFast_Clamp(iq_raw_a, -i_lim_a, i_lim_a);
}

#if CFG_ENABLE_CYCLIC_STREAM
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
    if (filters != NULL)
    {
        iq_raw_a = LoadFilterBank_Step(filters, iq_raw_a);
    }
    return MathFast_Clamp(iq_raw_a, -i_lim_a, i_lim_a);
}

void MotionCtrl_SyncFromExternalEffort(MotionKernelState *motion,
                                       float tracked_effort_nm,
                                       float ref_pos_rad,
                                       float ref_vel_rad_s,
                                       float fb_vel_rad_s)
{
    if (motion == NULL)
    {
        return;
    }
    motion->speed_integral_effort = tracked_effort_nm;
    motion->speed_ramped = ref_vel_rad_s;
    motion->prev_speed_ref = ref_vel_rad_s;
    motion->otg_pos = ref_pos_rad;
    motion->otg_vel = ref_vel_rad_s;
    motion->otg_acc = 0.0f;
    motion->otg_target = ref_pos_rad;
    motion->pos_vel_lpf = fb_vel_rad_s;
    motion->pos_vel_lpf_init = true;
    motion->hold_phase = (uint8_t)DD_HOLD_INACTIVE;
    motion->hold_settle_s = 0.0f;
    motion->otg_initialized = true;
}
#endif
