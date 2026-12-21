#ifndef CYCLIC_MIT_CTRL_H
#define CYCLIC_MIT_CTRL_H

#include "load_model.h"
#include "motion_ctrl.h"
#include "motor_model.h"
#include "platform_types.h"
#include "sensor_port.h"

#ifndef CFG_ENABLE_CYCLIC_STREAM
#define CFG_ENABLE_CYCLIC_STREAM 0
#endif

/*
 * 4 kHz 周期 MIT 阻抗 + 末端静稳积分控制器（Layer 2 纯物理控制内核，仅启用周期流产品编译）：
 * - 独立于通用运动控制内核 motion_ctrl，未启用 CFG_ENABLE_CYCLIC_STREAM 时编译期裁剪为 0 B；
 * - 通过 MotionCtrl_SyncFromExternalEffort() 单向同步跟踪状态，零直接改写 MotionKernelState 私有字段。
 */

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

#if CFG_ENABLE_CYCLIC_STREAM
float CyclicMitCtrl_Step(CyclicMitCtrl *mit,
                         MotionKernelState *motion,
                         LoadFilterBank *filters,
                         const MotorConfig *cfg,
                         const LoadModel *load,
                         const AxisFeedback *fb,
                         float prev_iq_a,
                         float dt_s,
                         float effective_current_limit_a); /* [CTRL_ISR] 返回电机轴 iq_ref_a */
#else
static inline float CyclicMitCtrl_Step(CyclicMitCtrl *mit,
                                       MotionKernelState *motion,
                                       LoadFilterBank *filters,
                                       const MotorConfig *cfg,
                                       const LoadModel *load,
                                       const AxisFeedback *fb,
                                       float prev_iq_a,
                                       float dt_s,
                                       float effective_current_limit_a)
{
    (void)mit;
    (void)motion;
    (void)filters;
    (void)cfg;
    (void)load;
    (void)fb;
    (void)prev_iq_a;
    (void)dt_s;
    (void)effective_current_limit_a;
    return 0.0f;
}
#endif

#endif /* CYCLIC_MIT_CTRL_H */
