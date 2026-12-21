#include "cyclic_mit_ctrl.h"
#include "math_fast.h"

#include <math.h>

#if CFG_ENABLE_CYCLIC_STREAM

/* 周期 MIT 4 kHz 末端积分、换向制动加速与直驱静稳退流常量 */
#define MIT_BRAKE_REVERSAL_S 0.040f
#define MIT_INTEGRAL_RELEASE_S 0.060f
#define MIT_INTEGRAL_ERROR_CAP_RAD 0.034906585f /* 输出轴 2° */
#define MIT_SETTLED_CREEP_MIN_RAD_S 0.010f      /* 输出轴 0.57°/s */
#define MIT_SETTLED_CREEP_MAX_RAD_S 0.070f      /* 输出轴 4.0°/s */
#define MIT_SETTLED_LEAD_S 0.035f               /* 35 ms 预测冻结防过冲 */
#define MIT_SETTLED_WINDOW_RAD 0.000872665f     /* 输出轴 0.05° 预测窗 */
#define MIT_ROLL_DEADBAND_RAD 0.00166f          /* 直驱轴静稳死区 0.095°（锁死 1 mrad 量化最坏 <=0.124°） */
#define MIT_ROLL_FULL_RAD 0.00227f              /* 直驱轴 0.130° 全权重 */
#define MIT_SETTLED_DEADBAND_RAD 0.00166f       /* 减速轴 0.095° 死区冻结（锁死 1 mrad 量化最坏 <=0.124°） */
#define MIT_ROLL_UNLOAD_A_S 1.5f                /* 直驱轴静稳退流速率 A/s */
#define MIT_MOTION_SPEED_FULL_RAD_S 0.55f       /* 减速轴低速全权扰动积分上限 */
#define MIT_MOTION_SPEED_ZERO_RAD_S 1.05f       /* 减速轴高速卸载门限 */
#define MIT_MOTION_INTEGRAL_CURRENT_RATIO 0.06f /* 减速轴运动期积分上限 6% 限流 */
#define MIT_MOTION_CLOSING_FREEZE_RAD_S 0.06f   /* 追近超参考 3.4°/s 冻结同向积分 */
#define MIT_ROLL_MOTION_FULL_RAD_S 0.35f        /* 直驱轴减速尾段全权上限 */
#define MIT_ROLL_MOTION_ZERO_RAD_S 0.70f        /* 直驱轴高速卸载门限 */
#define MIT_ROLL_MOTION_CURRENT_RATIO 0.24f     /* 直驱轴减速尾段积分上限 24% 限流 */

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

float CyclicMitCtrl_Step(CyclicMitCtrl *mit,
                         MotionKernelState *motion,
                         LoadFilterBank *filters,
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
    const bool geared = !LoadModel_IsDirectDrive(load);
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

    float iq_out_a = MathFast_Clamp(requested_a, prev_iq_a - slew_a, prev_iq_a + slew_a);
    if (filters != NULL)
    {
        iq_out_a = LoadFilterBank_Step(filters, iq_out_a);
    }
    iq_out_a = MathFast_Clamp(iq_out_a, -current_limit_a, current_limit_a);

    /* 通过显式无扰交还接口同步外环状态，使 15 ms 缺流或显式 DISARM 交还普通位置环零跳变 */
    float kt = cfg->electrical.torque_constant_nm_per_a;
    float tracked_effort = iq_out_a * kt * gear * out_dir * load->transmission.drive_efficiency;
    MotionCtrl_SyncFromExternalEffort(
        motion, tracked_effort, mit->ref_pos_rad, mit->ref_vel_rad_s, fb->joint_vel_rad_s);
    return iq_out_a;
}

#endif /* CFG_ENABLE_CYCLIC_STREAM */
