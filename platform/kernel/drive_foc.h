#ifndef DRIVE_FOC_H
#define DRIVE_FOC_H

#include "board_spec.h"
#include "motor_model.h"
#include "platform_types.h"

/*
 * 底层 3 原语纯 FOC 电流环执行内核（纯物理计算，零观测器、零 MCU、零 runtime 依赖）：
 * - 统一承担正常闭环控制与自辨识/标定任务，全仓只有这一份电流环、SVPWM 与过调制限幅。
 */

typedef struct
{
    uint32_t seq;
    DrivePrimitiveKind primitive;
    uint8_t phase_mask_abc;
    bool override_elec_angle;
    bool direct_dq_raw; /* true=标定/开环原语直通原始 dq，绕过 MTPA/弱磁/泵升钳位与超前补偿 */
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
    float dt_s;          /* 已预计算系数对应的快环采样周期 (s) */
    float v_max_scale;   /* 允许过调制最大电压圆系数 (1/sqrt(3) * overmod_max_ratio) */
    float k_pred_inv_ld; /* 0.25 拍 Smith 电流预测 d 轴电压折算系数 (0.25 * dt / Ld) */
    float k_pred_inv_lq; /* 0.25 拍 Smith 电流预测 q 轴电压折算系数 (0.25 * dt / Lq) */
    float id_ki_dt;      /* d 轴电流环单拍积分增益 (id_ki * dt) */
    float iq_ki_dt;      /* q 轴电流环单拍积分增益 (iq_ki * dt) */
    float dt_duty;       /* 死区电压补偿占空比幅值 (deadtime_ns / dt * gain, 0=关闭) */
} FocDerivedCoeffs;

typedef struct
{
    float id_integral_v;
    float iq_integral_v;
    float fw_id_ref_a;
    float id_filtered_a;
    float iq_filtered_a;
    float vbus_filtered_v;
    float inv_vbus_est; /* 上一拍瞬时母线电压倒数缓存（供单步 Newton-Raphson 免除 VDIV） */
    float last_duty[3];
    float prev_v_alpha_v;
    float prev_v_beta_v;
    float prev_vd_v;
    float prev_vq_v;
    bool prev_v_valid;
    FocDerivedCoeffs coeffs;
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

static inline void
DriveFoc_GetPrevVoltageAB(const FocKernelState *foc, float *out_v_alpha_v, float *out_v_beta_v)
{
    bool valid = (foc != NULL && foc->prev_v_valid);
    *out_v_alpha_v = valid ? foc->prev_v_alpha_v : 0.0f;
    *out_v_beta_v = valid ? foc->prev_v_beta_v : 0.0f;
}

void DriveFoc_Reset(FocKernelState *foc); /* [INIT/FAST_ISR] */

void DriveFoc_Configure(FocKernelState *foc,
                        const MotorConfig *cfg,
                        const BoardSpec *board,
                        float dt_s); /* [INIT/CTRL_ISR] 预计算 20 kHz FOC 派生系数 */

void DriveFoc_StepFast(FocKernelState *foc,
                       const MotorConfig *cfg,
                       const BoardSpec *board,
                       const FastCommandSnap *cmd,
                       const BoardElectricalSample *elec,
                       uint16_t elec_angle_q15,
                       float elec_vel_rad_s,
                       float sensor_latency_s,
                       float iq_ff_a,
                       float dt_s,
                       FocStepOutput *out); /* [FAST_ISR] */

#endif /* DRIVE_FOC_H */
