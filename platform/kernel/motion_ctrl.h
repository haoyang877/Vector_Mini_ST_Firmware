#ifndef MOTION_CTRL_H
#define MOTION_CTRL_H

#include "axis_runtime.h"

/*
 * 外环运动控制内核（统一关节空间 SI 单位）：
 * - 支持 Torque / Speed(+前馈) / Position-OTG / MIT 力位混合阻抗 / Sync-CSP 五种模式；
 * - 统一产出电机轴电流参考 iq_ref_a（所有模式共享同一底层 3 原语 FOC 执行器）。
 */

void MotionCtrl_Reset(MotionKernelState *motion,
                      float current_joint_pos_rad,
                      float current_joint_vel_rad_s);

float MotionCtrl_StepOuter(MotionKernelState *motion,
                           const MotorConfig *cfg,
                           const AxisCommand *target,
                           const AxisFeedback *fb,
                           float dt_s,
                           float effective_current_limit_a); /* [CTRL_ISR] 返回电机轴 iq_ref_a */

#endif /* MOTION_CTRL_H */
