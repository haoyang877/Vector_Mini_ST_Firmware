#ifndef MOTOR_MODEL_H
#define MOTOR_MODEL_H

#include "platform_types.h"

/*
 * [维3] 电机与机械负载模型（纯数据，零具体型号与节点号硬编码）：
 * - 拆分 4 个独立子块：电磁本体 / 机械与热特性 / 控制整定 / 应用运动包络。
 * - 由 MotorModel_ResolveAndClamp 完成零极点对消派生、Kt 校验与板级硬钳位。
 */

/* 1. 电机电磁本体（支持一键自辨识填充） */
typedef struct
{
    uint8_t pole_pairs;
    float rs_ohm;                   /* 相电阻 */
    float ld_h;                     /* d 轴电感 */
    float lq_h;                     /* q 轴电感（SPMSM 时 lq == ld） */
    float flux_wb;                  /* 永磁体磁链 */
    float torque_constant_nm_per_a; /* Kt = 1.5 * pole_pairs * flux_wb（MIT 力控基准） */
    bool identified_valid;          /* 参数已核实或辨识有效 */
} MotorElectrical;

/* 2. 机械传动与热模型 */
typedef struct
{
    float gear_ratio;         /* 直驱 = 1.0f */
    int8_t output_direction;  /* +1 / -1 */
    float rated_current_a;    /* 连续额定相电流（I2t 基准） */
    float peak_current_a;     /* 短时峰值相电流 */
    float thermal_tau_s;      /* 绕组热时间常数（I2t 积算） */
    float motor_temp_warn_c;  /* 绕组告警降额温度 */
    float motor_temp_fault_c; /* 绕组停机保护温度 */
} MotorMechanics;

/* 3. 控制器整定参数（支持在线 RW_LIVE 热调） */
typedef struct
{
    float current_bandwidth_hz; /* >0 时自动按零极点对消派生 id/iq kp/ki */
    float id_kp;
    float id_ki;
    float iq_kp;
    float iq_ki;
    float speed_kp;
    float speed_ki;
    float speed_ff_gain_a_per_rad_s2;
    float pos_kp;
    float pos_kd;
    float mit_kp_max;
    float mit_kd_max;
    float mit_tau_max_nm;
    float observer_gamma;
    float sensorless_align_current_a;
    float sensorless_open_current_a;
    float sensorless_handoff_speed_rad_s;
} MotorTuning;

/* 4. 应用运动包络（统一关节空间 SI 单位，与电机本体分离） */
typedef struct
{
    bool pos_limit_enabled;
    float pos_min_rad;
    float pos_max_rad;
    float max_speed_rad_s;
    float max_accel_rad_s2;
    float max_jerk_rad_s3;
    float current_limit_a; /* 经 BoardSpec 硬钳位后的运行相电流上限 */
} ApplicationLimits;

typedef struct
{
    MotorElectrical electrical;
    MotorMechanics mechanics;
    MotorTuning tuning;
    ApplicationLimits limits;
} MotorConfig;

/* 零极点对消派生 + Kt 一致性校验 + 板级硬件安全硬钳位 */
PlatformStatus MotorModel_ResolveAndClamp(MotorConfig *cfg,
                                          float abs_max_board_current_a); /* [INIT/SERVICE] */

#endif /* MOTOR_MODEL_H */
