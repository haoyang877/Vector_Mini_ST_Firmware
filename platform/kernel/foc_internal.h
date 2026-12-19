#ifndef PLATFORM_KERNEL_FOC_INTERNAL_H
#define PLATFORM_KERNEL_FOC_INTERNAL_H

#include "drive_foc.h"

/*
 * platform/kernel FOC 内部契约（主核与调制/包络子阶段解耦）：
 * - drive_foc.c：纯数学 FOC 电流环主核（Clarke/Park、Smith 预测复矢量 PI、超前旋转与 Newton 母线归一化，零 #if）；
 * - foc_modulation.c：逆变器调制（SVPWM/DPWM_MIN/保相位过调制、死区补偿、双相标定发波）与运行包络（电压圆防饱和、MTPA/弱磁、母线泵升钳位）；
 * - 禁止向 kernel 层外部暴露。
 */

#define FOC_INV_SQRT3 0.5773502692f
#define FOC_SQRT3_HALF 0.8660254038f
#define FOC_LINEAR_CIRCLE_MARGIN 0.96f
#define FOC_FW_ENGAGE_RATIO 0.94f
#define FOC_REGEN_CLAMP_HEADROOM_V 3.5f

/* 派生系数配置辅助（将特性裁剪收口至内部边界，保持 drive_foc.c 全文件零 #if） */
float FocMod_ComputeVmaxScale(const MotorConfig *cfg);
float FocMod_ComputeDeadtimeDuty(const MotorConfig *cfg, const BoardSpec *board, float dt_s);

/* 20 kHz 热路径子阶段（与 drive_foc.c 同处 LTO 热集，零调用与 Veneer 开销） */
void FocMod_SvmModulate(
    float mod_alpha, float mod_beta, float min_duty, float max_duty, float out_duty[3]);

void FocMod_ApplyDeadtimeComp(const FocKernelState *foc,
                              const BoardSpec *board,
                              uint8_t primitive,
                              float id_a,
                              float iq_a,
                              float cos_out,
                              float sin_out,
                              float out_duty[3]);

float FocMod_ComputeMtpaFwRef(const FocKernelState *foc,
                              const MotorConfig *cfg,
                              float d_ref_cmd,
                              float iq_ref_a);

void FocMod_UpdateFieldWeakening(FocKernelState *foc,
                                 const MotorConfig *cfg,
                                 bool direct_dq_raw,
                                 float elec_vel_rad_s,
                                 float i_lim_a,
                                 float v_fw_thr,
                                 float v_sq,
                                 float v_norm_hint,
                                 bool v_norm_ready,
                                 float dt_s);

/* 低频 / 异常冷路径子阶段（驻留 Flash，不占 ER_FAST / ER_CCM） */
void FocMod_ApplyBusPumpClamp(FocKernelState *foc,
                              float v_over,
                              float we_flux,
                              float i_lim_a,
                              float *id_ref_a,
                              float *iq_ref_a);

float FocMod_ClampVoltageCircle(FocKernelState *foc,
                                float raw_vd_v,
                                float raw_vq_v,
                                float di_d_v,
                                float di_q_v,
                                float ff_q_v,
                                float v_max_v);

void FocMod_ApplyTwoPhaseDuty(
    float vd_v, float vbus_v, uint8_t phase_mask_abc, float out_duty[3]);

#endif /* PLATFORM_KERNEL_FOC_INTERNAL_H */
