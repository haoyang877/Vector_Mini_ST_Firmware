#ifndef COMMISSIONING_PORT_H
#define COMMISSIONING_PORT_H

#include "platform_types.h"
#include "motor_model.h"
#include "load_model.h"
#include "sensor_port.h"

/*
 * [横9] 双级自辨识与标定任务统一契约：
 * - 电机级：ID_RL（测 Rs/Ld/Lq）、ID_FLUX_PP；
 * - 传感级：CALIB_ROTOR_LUT、CALIB_ELEC_ZERO、CALIB_DUAL_OUTPUT；
 * - 负载级：ID_LOAD（离线有界激励辨识等效惯量 J_eq、阻尼 B、库仑摩擦 tau_c 与静态偏置）；
 * - 所有任务仅向内核输出 3 原语驱动请求，独占借用 ServiceScratch，绝不自行操作 PWM/Flash。
 */

typedef enum
{
    COMM_TASK_NONE = 0,
    COMM_TASK_IDENTIFY_RL,       /* 直流注入测 Rs + 高频方波测 Ld/Lq */
    COMM_TASK_IDENTIFY_FLUX_PP,  /* 旋转测极对数与磁链 Ψ */
    COMM_TASK_IDENTIFY_LOAD,     /* 离线安全辨识 J_eq / B / tau_c / static_bias */
    COMM_TASK_CALIB_ROTOR_LUT,   /* 无感闭环构建 1024 点转子线性化 LUT */
    COMM_TASK_CALIB_ELEC_ZERO,   /* d 轴对齐标定电角度零位 */
    COMM_TASK_CALIB_DUAL_OUTPUT, /* 输出轴传感与转子编联合对准 */
    COMM_TASK_SET_JOINT_ZERO,    /* 置当前位置为机械零位 */
    COMM_TASK_FACTORY_HW_CHECK,  /* 可选产线点检（默认进独立产测镜像） */
} CommissioningTaskId;

typedef enum
{
    COMM_STEP_RUNNING = 0,
    COMM_STEP_DONE_SAVE_USER,  /* 结果写入 Page B (UserParam: 电机或负载参数) */
    COMM_STEP_DONE_SAVE_CALIB, /* 结果写入 Page A (FactoryCalib: 传感器标定) */
    COMM_STEP_DONE_NO_SAVE,
    COMM_STEP_FAILED,
} CommissioningStepStatus;

/* 标定/自辨识/保存共用暂存区（仅 OFF/CALIBRATE 态独占借用） */
typedef union
{
    struct
    {
        int32_t error_sum[1024];
        int16_t candidate[1024];
    } rotor_lut_ws;
    uint8_t raw_bytes[6144];
} ServiceScratch;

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
    bool has_load_id;
    float load_inertia_eq;
    float load_viscous_damping;
    float load_coulomb_friction;
    float load_static_bias_effort;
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
    float v_low_v;
    float i_low_a;
    float v_dead_v;
    float accum_v;
    float accum_i;
    float accum_di_dt;
    float prev_i_a;
    float angle_rad;
    uint32_t sample_count;
    int64_t angle_sum_q15;
    uint16_t angle_anchor_q15;

    /* ID_LOAD 专用状态（恒速正反转 + 正弦加速回归） */
    float load_vel_integral;
    float load_steady_effort[4]; /* +v1, +v2, -v1, -v2 四档稳态出力均值 */
    float load_prev_vel;
    float load_acc_num; /* sum(tau_net * alpha) */
    float load_acc_den; /* sum(alpha^2) */

    MotorConfig cfg_copy;
    LoadModel load_copy;
    CommissioningResult result;
} CommissioningRunner;

PlatformStatus Commissioning_Start(CommissioningRunner *runner,
                                   CommissioningTaskId task_id,
                                   ServiceScratch *scratch,
                                   const MotorConfig *cfg,
                                   const LoadModel *load); /* [CTRL_ISR] */

CommissioningStepStatus Commissioning_StepFast(CommissioningRunner *runner,
                                               float dt_s,
                                               float ia_a,
                                               float ib_a,
                                               float ic_a,
                                               float iq_a,
                                               float vbus_v,
                                               const SensorRaw *rotor_raw,
                                               const SensorRaw *output_raw,
                                               const AxisFeedback *fb,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit); /* [FAST_ISR] */

void Commissioning_Cancel(CommissioningRunner *runner); /* [CTRL_ISR] */

const CommissioningResult *
Commissioning_GetResult(const CommissioningRunner *runner); /* [SERVICE] */

#endif /* COMMISSIONING_PORT_H */
