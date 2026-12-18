#ifndef DRIVE_FOC_H
#define DRIVE_FOC_H

#include "board_spec.h"
#include "motor_model.h"
#include "platform_types.h"

/*
 * 底层 3 原语 FOC 执行内核（纯物理计算，零 MCU 寄存器调用、零 runtime 反向依赖）：
 * - 统一承担正常闭环控制与自辨识/标定任务，全仓只有这一份电流环与过调制限幅。
 */

typedef struct
{
    uint32_t seq;
    DrivePrimitiveKind primitive;
    uint8_t phase_mask_abc;
    bool override_elec_angle;
    uint16_t elec_angle_q15;
    float d_ref;
    float q_ref;
    float current_limit_a;
    bool reset_integrators;
    bool clear_hw_fault;
    bool run_observer;
} FastCommandSnap;

typedef struct
{
    float sum_px;
    float sum_py;
    float sum_px2;
    float sum_pxy;
    float sum_py2;
    uint32_t sample_cnt;
    int32_t start_turns;
    uint16_t valid_blocks;
    uint16_t settle_wait_ticks;
    float cx;
    float cy;
    float w_xx;
    float w_xy;
    float w_yy;
    float center_norm; /* |c|/R 残余偏心占比，用于判定内部偏置已收敛 */
    bool valid;
} FluxGeomState;

typedef struct
{
    float id_integral_v;
    float iq_integral_v;
    float fw_id_ref_a;
    float id_filtered_a;
    float iq_filtered_a;
    float vbus_filtered_v;
    float last_duty[3];
    float prev_v_alpha_v;
    float prev_v_beta_v;
    bool prev_v_valid;
    float observer_psi_alpha_wb;
    float observer_psi_beta_wb;
    float observer_bias_alpha_v;
    float observer_bias_beta_v;
    float observer_elec_rad;
    float observer_corr_elec_rad;
    float observer_corr_delta_rad;
    float observer_elec_vel_rad_s;
    int32_t observer_elec_turns;
    uint32_t observer_epoch;
    FluxGeomState observer_geom;
    bool observer_valid;
    uint8_t observer_geom_mode; /* 0=自适应偏置与几何, 1=冻结偏置仅更新几何, 2=冻结偏置与几何 */
} FocKernelState;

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
