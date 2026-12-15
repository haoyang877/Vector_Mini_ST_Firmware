#ifndef MOTION_CTRL_H
#define MOTION_CTRL_H

#include "axis_runtime.h"

/*
 * 广义输出空间运动控制内核（统一旋转 rad/N·m 与直线 m/N）：
 * - 集成物理负载前馈（J*acc + B*vel + Coulomb + Bias）+ DOB 外部扰动残差抵消
 *   + 广义传动正反效率逆变换 + Biquad/Notch 谐振陷波滤波链；
 * - 最终输出经过三重硬钳位的电机轴电流参考 iq_ref_a。
 */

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

#endif /* MOTION_CTRL_H */
