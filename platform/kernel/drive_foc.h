#ifndef DRIVE_FOC_H
#define DRIVE_FOC_H

#include "axis_runtime.h"

/*
 * 底层 3 原语 FOC 执行内核（纯物理计算，零 MCU 寄存器调用）：
 * - 统一承担正常闭环控制与自辨识/标定任务，全仓只有这一份电流环与过调制限幅。
 */

typedef struct
{
    float id_a;
    float iq_a;
    float vd_v;
    float vq_v;
    float duty[3];
    bool pwm_enable;
    bool brake_lowside;
    uint8_t phase_mask_abc;
} FocStepOutput;

void DriveFoc_Reset(FocKernelState *foc); /* [INIT/FAST_ISR] */

void DriveFoc_ResetObserver(FocKernelState *foc,
                            float init_elec_rad,
                            float init_elec_vel_rad_s,
                            float flux_wb); /* [CTRL_ISR/FAST_ISR] */

void DriveFoc_StepObserver(FocKernelState *foc,
                           const MotorConfig *cfg,
                           const BoardElectricalSample *elec,
                           float dt_s); /* [FAST_ISR] */

void DriveFoc_StepFast(FocKernelState *foc,
                       const MotorConfig *cfg,
                       const BoardSpec *board,
                       const FastCommandSnap *cmd,
                       const BoardElectricalSample *elec,
                       uint16_t elec_angle_q15,
                       float elec_vel_rad_s,
                       float sensor_latency_s,
                       float dt_s,
                       FocStepOutput *out); /* [FAST_ISR] */

#endif /* DRIVE_FOC_H */
