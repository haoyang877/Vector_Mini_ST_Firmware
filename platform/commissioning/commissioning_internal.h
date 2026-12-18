#ifndef COMMISSIONING_INTERNAL_H
#define COMMISSIONING_INTERNAL_H

#include "commissioning_port.h"
#include "math_fast.h"

/*
 * [Layer 2 / 标定与辨识内部契约] 供 commissioning_runner.c / ident_plant.c / calib_{rotor,dual_output,cogging,hw_check}.c 共享：
 * - 微型数值辅助为 static inline（避免跨 TU 膨胀代码体积，保住 G431 48 KiB 预算）；
 * - 共享驱动原语与任务分派入口保持 PLAT_COLD_FUNC / -Oz 编译。
 */

#ifndef CFG_ENABLE_SENSOR_LINEAR_HALL
#define CFG_ENABLE_SENSOR_LINEAR_HALL 1
#endif

static inline float Comm_SlewToward(float cur, float target, float step)
{
    float diff = target - cur;
    return cur + MathFast_Clamp(diff, -step, step);
}

static inline int32_t Comm_RoundI32(float x)
{
    return (int32_t)(x >= 0.0f ? (x + 0.5f) : (x - 0.5f));
}

static inline uint16_t Comm_ClampU16Pos(float value)
{
    uint16_t u = MathFast_SatU16(value + 0.5f);
    return u > 65000U ? 65000U : u;
}

/* commissioning_runner.c 提供的共享标定/辨识基础原语 */
void Comm_DriveOutputVelPi(CommissioningRunner *runner,
                           float v_ref,
                           float vel_fb,
                           float dt_s,
                           CommissioningDriveRequest *out_drive);

void Comm_SmoothCircularLut(int16_t *lut, uint32_t n);

bool Comm_FillAndZeroMeanI16(int16_t *bins, uint32_t n, int32_t mean_i, int32_t abs_limit);

int Comm_StepAlignAndProbeDir(CommissioningRunner *runner,
                              const SensorRaw *rotor_raw,
                              CommissioningDriveRequest *out_drive,
                              uint32_t *out_fault_bit);

typedef CommissioningFastInput CommFastInput;

/* ident_plant.c：电参数 Rs/Ld/Lq、极对数/磁链与负载动力学自辨识 */
CommissioningStepStatus Comm_StepIdentifyRl(CommissioningRunner *runner,
                                            const CommFastInput *in,
                                            CommissioningDriveRequest *out_drive,
                                            uint32_t *out_fault_bit);

CommissioningStepStatus Comm_StepIdentifyFluxPp(CommissioningRunner *runner,
                                                const CommFastInput *in,
                                                CommissioningDriveRequest *out_drive,
                                                uint32_t *out_fault_bit);

CommissioningStepStatus Comm_StepIdentifyLoad(CommissioningRunner *runner,
                                              const CommFastInput *in,
                                              CommissioningDriveRequest *out_drive,
                                              uint32_t *out_fault_bit);

/* calib_rotor.c：电零位与无感闭环转子 LUT 标定 */
CommissioningStepStatus Comm_StepCalibElecZero(CommissioningRunner *runner,
                                               const CommFastInput *in,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit);

CommissioningStepStatus Comm_StepCalibRotorLut(CommissioningRunner *runner,
                                               const CommFastInput *in,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit);

/* calib_dual_output.c：双编输出轴霍尔双向联标（仅启用线性霍尔产品编入） */
#if CFG_ENABLE_SENSOR_LINEAR_HALL
CommissioningStepStatus Comm_StepCalibDualOutput(CommissioningRunner *runner,
                                                 const CommFastInput *in,
                                                 CommissioningDriveRequest *out_drive,
                                                 uint32_t *out_fault_bit);

bool Comm_FinalizeDualOutput(CommissioningRunner *runner);
#endif

/* calib_cogging.c：正反转闭环齿槽转矩前馈表标定 */
CommissioningStepStatus Comm_StepCalibCogging(CommissioningRunner *runner,
                                              const CommFastInput *in,
                                              CommissioningDriveRequest *out_drive,
                                              uint32_t *out_fault_bit);

/* calib_hw_check.c：首板安全自检（无 Flash 写操作） */
CommissioningStepStatus Comm_StepFactoryHwCheck(CommissioningRunner *runner,
                                                const CommFastInput *in,
                                                CommissioningDriveRequest *out_drive,
                                                uint32_t *out_fault_bit);

bool Comm_FinalizeRotorLut(CommissioningRunner *runner);
bool Comm_FinalizeCoggingLut(CommissioningRunner *runner);

#endif /* COMMISSIONING_INTERNAL_H */
