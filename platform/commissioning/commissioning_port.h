#ifndef COMMISSIONING_PORT_H
#define COMMISSIONING_PORT_H

#include "platform_types.h"
#include "motor_model.h"
#include "sensor_port.h"

/*
 * [横8] 自辨识与标定任务统一契约：
 * - 标定/辨识代码绝不自行关波、改状态机或操作 Flash；
 * - 仅向 AxisRuntime 输出 3 原语驱动请求，并独占借用 ServiceScratch 暂存区；
 * - 完成后由 Service 域在确认关波后原子提交至 Page A 或 Page B。
 */

typedef enum
{
    COMM_TASK_NONE = 0,
    COMM_TASK_IDENTIFY_RL,       /* 直流注入测 Rs + 高频电压方波脉冲测 Ld/Lq */
    COMM_TASK_IDENTIFY_FLUX_PP,  /* 开环匀速旋转测极对数/反电势磁链 Ψ */
    COMM_TASK_CALIB_ROTOR_LUT,   /* 无感闭环构建 1024 点转子线性化 LUT */
    COMM_TASK_CALIB_ELEC_ZERO,   /* d 轴对齐标定电角度零位 */
    COMM_TASK_CALIB_DUAL_OUTPUT, /* 输出轴传感器与转子编联合标定 */
    COMM_TASK_SET_JOINT_ZERO,    /* 置当前位置为关节机械零位 */
    COMM_TASK_FACTORY_HW_CHECK,  /* 可选产线点检（默认进独立产测镜像） */
} CommissioningTaskId;

typedef enum
{
    COMM_STEP_RUNNING = 0,
    COMM_STEP_DONE_SAVE_USER,  /* 结果应写入 Page B (UserParam) */
    COMM_STEP_DONE_SAVE_CALIB, /* 结果应写入 Page A (FactoryCalib) */
    COMM_STEP_DONE_NO_SAVE,
    COMM_STEP_FAILED,
} CommissioningStepStatus;

/* 标定/自辨识/保存共用暂存区（仅 OFF/CALIBRATE 态独占借用，避免常驻叠加） */
typedef union
{
    struct
    {
        int32_t error_sum[1024];
        int16_t candidate[1024];
    } rotor_lut_ws;
    uint8_t raw_bytes[6144];
} ServiceScratch;

/* 向内核输出的 3 原语驱动请求（与 DrivePrimitiveKind 一致） */
typedef struct
{
    uint8_t primitive;
    uint8_t phase_mask_abc;
    bool override_elec_angle;
    uint16_t elec_angle_q15;
    float d_ref;
    float q_ref;
} CommissioningDriveRequest;

typedef struct
{
    bool has_rl;
    float rs_ohm;
    float ld_h;
    float lq_h;
    bool has_flux;
    float flux_wb;
    uint8_t pole_pairs;
    bool has_elec_zero;
    uint16_t elec_zero_q15;
    int8_t rotor_direction;
    bool has_rotor_lut;
    const int16_t *rotor_lut_ptr;
    uint16_t rotor_lut_count;
} CommissioningResult;

typedef struct
{
    CommissioningTaskId active_task;
    ServiceScratch *scratch;
    uint8_t stage;
    uint8_t progress_pct;
    uint32_t stage_ticks;
    float test_voltage_v;
    float test_current_a;
    float accum_v;
    float accum_i;
    float accum_di_dt;
    float prev_i_a;
    float angle_rad;
    uint32_t sample_count;
    int64_t angle_sum_q15;
    uint16_t angle_anchor_q15;
    MotorConfig cfg_copy;
    CommissioningResult result;
} CommissioningRunner;

PlatformStatus Commissioning_Start(CommissioningRunner *runner,
                                   CommissioningTaskId task_id,
                                   ServiceScratch *scratch,
                                   const MotorConfig *cfg); /* [CTRL_ISR] */

CommissioningStepStatus Commissioning_StepFast(CommissioningRunner *runner,
                                               float dt_s,
                                               float ia_a,
                                               float ib_a,
                                               float ic_a,
                                               float vbus_v,
                                               const SensorRaw *rotor_raw,
                                               const SensorRaw *output_raw,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit); /* [FAST_ISR] */

void Commissioning_Cancel(CommissioningRunner *runner); /* [CTRL_ISR] 仅清理任务状态 */

const CommissioningResult *
Commissioning_GetResult(const CommissioningRunner *runner); /* [SERVICE] */

#endif /* COMMISSIONING_PORT_H */
