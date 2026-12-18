#ifndef MOTION_CTRL_H
#define MOTION_CTRL_H

#include "load_model.h"
#include "motor_model.h"
#include "platform_types.h"
#include "sensor_port.h"

/*
 * 广义输出空间运动控制内核（统一旋转 rad/N·m 与直线 m/N，零 runtime/协议反向依赖）：
 * - 集成物理负载前馈（J*acc + B*vel + Coulomb + Bias）+ DOB 外部扰动残差抵消
 *   + 广义传动正反效率逆变换 + Biquad/Notch 谐振陷波滤波链；
 * - 最终输出经过三重硬钳位的电机轴电流参考 iq_ref_a。
 */

typedef struct
{
    float speed_integral_effort;
    float speed_ramped;
    float prev_speed_ref;
    float otg_pos;
    float otg_vel;
    float otg_acc;
    float otg_target;
    float pos_vel_lpf;   /* 位置环高阻尼直驱轴 35 Hz 测速低通状态 */
    float hold_settle_s; /* 位置环端点到位保持累计时间 (s) */
    uint8_t hold_phase;  /* 0=MOVE 1=SETTLE 2=HOLD（静稳冻结防静差积风） */
    bool pos_vel_lpf_init;
    bool otg_initialized;
} MotionKernelState;

/* 4 kHz 周期 MIT 阻抗 + 末端积分纯控制状态（由外层周期队列喂点并嵌入，核内零队列/协议概念） */
typedef struct
{
    float ref_pos_rad;
    float ref_vel_rad_s;
    float ref_ff_nm;
    float kp_nm_per_rad;
    float kd_nm_per_rad_s;
    float iq_per_nm;
    float slew_a_per_tick;
    float ki_a_per_out_rad_s;
    float integral_limit_a;
    float integral_a;
    float out_vel_lpf_rad_s;
    bool terminal_integral;
    bool settled;
} CyclicMitCtrl;

void MotionCtrl_Reset(MotionKernelState *motion, float current_pos, float current_vel);

float MotionCtrl_StepOuter(MotionKernelState *motion,
                           LoadFilterBank *filters,
                           const MotorConfig *cfg,
                           const LoadModel *load,
                           const AxisCommand *target,
                           const AxisFeedback *fb,
                           float dob_comp_effort,
                           float dt_s,
                           float effective_current_limit_a); /* [CTRL_ISR] 返回电机轴 iq_ref_a */

#ifndef CFG_ENABLE_CYCLIC_STREAM
#define CFG_ENABLE_CYCLIC_STREAM 0
#endif

#if CFG_ENABLE_CYCLIC_STREAM
void MotionCtrl_BeginOtgBrake(MotionKernelState *motion,
                              float pos_rad,
                              float vel_rad_s,
                              float acc_rad_s2,
                              float max_accel,
                              float max_jerk);
bool MotionCtrl_StepOtgBrake(MotionKernelState *motion,
                             float max_speed,
                             float max_accel,
                             float max_jerk,
                             float dt_s);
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
                                   float effective_current_limit_a);
float MotionCtrl_StepCyclicMit(CyclicMitCtrl *mit,
                               MotionKernelState *motion,
                               const MotorConfig *cfg,
                               const LoadModel *load,
                               const AxisFeedback *fb,
                               float prev_iq_a,
                               float dt_s,
                               float effective_current_limit_a);
#endif

#endif /* MOTION_CTRL_H */
