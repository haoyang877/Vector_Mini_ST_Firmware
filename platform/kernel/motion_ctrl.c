#include "motion_internal.h"
#include "math_fast.h"

#include <math.h>
#include <string.h>

/*
 * 广义输出空间运动控制内核：
 * - 统一处理力矩、速度 PI、位置串级（含直驱 HOLD 防积风）与 MIT 阻抗，
 *   经广义传动逆变换与 Biquad 陷波滤波输出三重硬钳位后的电机轴 Iq 参考；
 * - 三阶 Jerk-Limited S 曲线轨迹规划与缺流制动已独立解耦至 motion_otg.c。
 */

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

static float compute_output_effort_limit(const LoadModel *load, float i_lim_a, float kt)
{
    /* 输出端广义出力上限同时受电机电流上限与减速机结构红线双重约束 */
    float max_out =
        i_lim_a * kt * load->transmission.trans_ratio_rad_per_unit * load->transmission.drive_efficiency;
    if (load->protection.max_output_effort > 0.0f && load->protection.max_output_effort < max_out)
    {
        max_out = load->protection.max_output_effort;
    }
    return max_out;
}

static float effort_to_filtered_iq(LoadFilterBank *filters,
                                   const LoadModel *load,
                                   float effort_cmd,
                                   float joint_vel_rad_s,
                                   float kt,
                                   float i_lim_a)
{
    /* 广义传动逆变换（区分正驱/反驱效率）→ 电机轴 Iq → Biquad 陷波/低通滤波 → 最终电流硬钳位 */
    float motor_tau_nm = LoadModel_OutputEffortToMotorTorque(load, effort_cmd, joint_vel_rad_s);
    float iq_raw_a = motor_tau_nm / kt;
    if (filters != NULL)
    {
        iq_raw_a = LoadFilterBank_Step(filters, iq_raw_a);
    }
    return MathFast_Clamp(iq_raw_a, -i_lim_a, i_lim_a);
}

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

    float speed_pi_ref = motion->speed_ramped;
    float beta = cfg->tuning.speed_ref_weight;
    if (ramp_speed && beta < 0.999f && cfg->tuning.speed_ki > 1e-6f && cfg->tuning.speed_kp > 1e-6f)
    {
        /* 2-DOF 速度环等效参考预滤波：R_eff(s) = (b*Kp*s + Ki)/(Kp*s + Ki) * R(s)
         * 消除标准 PI 闭环零点过冲，同时 100% 保持抗负载突加扰动刚度，且无高速积分偏置饱和。 */
        float tau_z = cfg->tuning.speed_kp / cfg->tuning.speed_ki;
        motion->speed_ref_lpf +=
            (dt_s / (tau_z + dt_s)) * (motion->speed_ramped - motion->speed_ref_lpf);
        speed_pi_ref = beta * motion->speed_ramped + (1.0f - beta) * motion->speed_ref_lpf;
        ff_vel_ref = speed_pi_ref;
        ref_accel = 0.0f;
    }
    else
    {
        motion->speed_ref_lpf = motion->speed_ramped;
    }

    float err = speed_pi_ref - speed_fb;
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

static float clamp_pos_target(const MotorConfig *cfg, float pos_target, bool unlimited)
{
    if (cfg->limits.pos_limit_enabled && !unlimited)
    {
        return MathFast_Clamp(pos_target, cfg->limits.pos_min, cfg->limits.pos_max);
    }
    return pos_target;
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
    motion->speed_ref_lpf = current_vel;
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
    float max_out_effort = compute_output_effort_limit(load, i_lim_a, kt);

    float effort_cmd = 0.0f;
    bool run_pi = false;
    float pi_spd_ref = 0.0f;
    float pi_ff_vel = 0.0f;
    float pi_ff_acc = 0.0f;
    float pi_vel_fb = fb->joint_vel_rad_s;
    float pi_ext_ff = 0.0f;
    bool pi_ramp = false;
    bool pi_freeze = false;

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
        pi_spd_ref = MathFast_Clamp(
            target->payload.speed.speed_rad_s, -cfg->limits.max_speed, cfg->limits.max_speed);
        pi_ff_vel = pi_spd_ref;
        pi_ext_ff = target->payload.speed.torque_ff_nm;
        pi_ramp = true;
        run_pi = true;
        break;

    case CTRL_MODE_POSITION_OTG:
    case CTRL_MODE_SYNC_POSITION:
    {
        float pos_target = clamp_pos_target(
            cfg, target->payload.position.pos_rad, target->payload.position.unlimited);
        float pos_ref = pos_target;
        if (target->mode == CTRL_MODE_POSITION_OTG)
        {
            if (!motion->otg_initialized)
            {
                MotionCtrl_Reset(motion, fb->joint_pos_rad, fb->joint_vel_rad_s);
            }
            float max_spd = cfg->limits.max_speed;
            if (isfinite(target->payload.position.max_speed_rad_s) &&
                target->payload.position.max_speed_rad_s > 0.0f)
            {
                max_spd = fminf(max_spd, target->payload.position.max_speed_rad_s);
            }
            MotionOtg_Step(
                motion, pos_target, max_spd, cfg->limits.max_accel, cfg->limits.max_jerk, dt_s);
            pos_ref = motion->otg_pos;
            pi_ff_vel = motion->otg_vel;
            pi_ff_acc = motion->otg_acc;
            pi_vel_fb = filter_pos_vel_if_direct_drive(motion, cfg, load, fb->joint_vel_rad_s, dt_s);
            bool otg_finished = (motion->otg_pos == pos_target && motion->otg_vel == 0.0f &&
                                 motion->otg_acc == 0.0f);
            pi_freeze = update_direct_drive_hold(
                motion, cfg, load, otg_finished, pos_ref - fb->joint_pos_rad, pi_vel_fb, dt_s);
        }
        /* 对齐现役 position_control：ff_vel + Kp*(pos_ref-pos_fb) - Kd*vel_fb，避免 (1+Kd)*ff_vel 过冲 */
        pi_spd_ref = MathFast_Clamp(pi_ff_vel + cfg->tuning.pos_kp * (pos_ref - fb->joint_pos_rad) -
                                        cfg->tuning.pos_kd * pi_vel_fb,
                                    -cfg->limits.max_speed,
                                    cfg->limits.max_speed);
        run_pi = true;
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

    if (run_pi)
    {
        effort_cmd = run_speed_pi_effort(motion,
                                         cfg,
                                         load,
                                         fb->joint_pos_rad,
                                         pi_spd_ref,
                                         pi_ff_vel,
                                         pi_ff_acc,
                                         pi_ramp,
                                         pi_freeze,
                                         pi_vel_fb,
                                         pi_ext_ff,
                                         dob_comp_effort,
                                         dt_s,
                                         max_out_effort);
    }

    return effort_to_filtered_iq(filters, load, effort_cmd, fb->joint_vel_rad_s, kt, i_lim_a);
}

#if CFG_ENABLE_CYCLIC_STREAM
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
    float max_out_effort = compute_output_effort_limit(load, i_lim_a, kt);
    motion->otg_pos = ref_pos_rad;
    motion->otg_vel = ref_vel_rad_s;
    motion->otg_acc = ref_acc_rad_s2;
    motion->otg_initialized = true;

    float vel_fb = filter_pos_vel_if_direct_drive(motion, cfg, load, fb->joint_vel_rad_s, dt_s);
    float speed_cmd = MathFast_Clamp(ref_vel_rad_s +
                                         cfg->tuning.pos_kp * (ref_pos_rad - fb->joint_pos_rad) -
                                         cfg->tuning.pos_kd * vel_fb,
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
    return effort_to_filtered_iq(filters, load, effort_cmd, fb->joint_vel_rad_s, kt, i_lim_a);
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
    motion->speed_ref_lpf = ref_vel_rad_s;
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
