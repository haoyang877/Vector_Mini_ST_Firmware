#ifndef PLATFORM_KERNEL_MOTION_INTERNAL_H
#define PLATFORM_KERNEL_MOTION_INTERNAL_H

#include "motion_ctrl.h"

/*
 * platform/kernel 运动控制内部契约（轨迹规划器与外环闭环控制器解耦）：
 * - motion_otg.c：纯数学三阶 Jerk-Limited S 曲线在线轨迹规划与缺流制动（零电机/负载模型耦合）；
 * - motion_ctrl.c：广义输出空间速度 PI / 位置串级 / MIT 阻抗 / 直驱 HOLD 与逆传动滤波链；
 * - 禁止向 kernel 层外部暴露。
 */

void MotionOtg_Step(MotionKernelState *motion,
                    float target_pos,
                    float max_speed,
                    float max_accel,
                    float max_jerk,
                    float dt_s);

#endif /* PLATFORM_KERNEL_MOTION_INTERNAL_H */
