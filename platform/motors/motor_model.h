#ifndef MOTOR_MODEL_H
#define MOTOR_MODEL_H

#include "platform_types.h"

/*
 * [维3] 电机本体模型（严格只管电机自身：电磁 + 热额定 + 环路整定 + 应用包络）：
 * - 机械传动、惯量、摩擦、陷波与负载保护已完全独立至 [维5] platform/load/load_model.h；
 * - 换电机不动负载配置，换机构不动电机 R/L/Ψ。
 */

/* 1. 电机电磁本体（支持一键自辨识填充） */
typedef struct
{
    uint8_t pole_pairs;
    float rs_ohm;                   /* 相电阻 */
    float ld_h;                     /* d 轴电感 */
    float lq_h;                     /* q 轴电感（SPMSM 时 lq == ld） */
    float flux_wb;                  /* 永磁体磁链 */
    float torque_constant_nm_per_a; /* Kt = 1.5 * pole_pairs * flux_wb */
    float inv_ld_h;                 /* 派生：1 / ld_h（供 20/30 kHz Smith 预测零除法使用） */
    float inv_lq_h;                 /* 派生：1 / lq_h */
    bool identified_valid;
} MotorElectrical;

/* 2. 电机本体热与电流额定（独立于机械负载） */
typedef struct
{
    float rated_current_a;    /* 连续额定相电流（I^2*t 基准） */
    float peak_current_a;     /* 电机短时峰值相电流 */
    float thermal_tau_s;      /* 绕组热时间常数 */
    float motor_temp_warn_c;  /* 绕组告警降额温度 */
    float motor_temp_fault_c; /* 绕组过温停机温度 */
} MotorThermal;

/* 3. 控制器整定参数（移除经验 speed_ff_gain，改由 LoadModel 物理惯量驱动前馈） */
typedef struct
{
    float current_bandwidth_hz; /* >0 时按零极点对消自动派生 id/iq kp/ki */
    float id_kp;
    float id_ki;
    float iq_kp;
    float iq_ki;
    float speed_kp;
    float speed_ki;
    float speed_bandwidth_hz; /* >0 且 load.inertia_eq > 0 时按二阶阻尼极点自动推导 speed_kp/ki */
    float speed_ref_weight;   /* 2-DOF 速度环参考比例权重 (0=纯IP零过冲, 0.35=平衡2-DOF, 1=经典PI) */
    float pos_kp;
    float pos_kd;
    float mit_kp_max;
    float mit_kd_max;
    float mit_effort_max;
    float observer_gamma;
    float cogging_comp_gain;  /* 齿槽转矩前馈补偿增益（0=关闭，1=全补偿） */
    float deadtime_comp_gain; /* 逆变器死区非线性电压补偿比例（0=关闭，1=标称死区） */
    float fw_max_id_a;        /* 弱磁最大负 d 轴电流幅值（0=关闭） */
    float overmod_max_ratio;  /* 电压圆调制上限比例（0.96=线性圆，>1.0=过调制） */
    float sensorless_align_current_a;
    float sensorless_open_current_a;
    float sensorless_handoff_speed_rad_s;
} MotorTuning;

/* 4. 应用运动包络（广义输出空间单位：rad 或 m） */
typedef struct
{
    bool pos_limit_enabled;
    float pos_min;
    float pos_max;
    float max_speed;
    float max_accel;
    float max_jerk;
    float current_limit_a; /* 经 功率板 × 电机 × 负载 三重硬钳位后的运行相电流上限 */
    float calib_current_a; /* 角度/编码器拖动标定电流（如高摩擦 Roll 轴配 5A，仍受 current_limit_a 硬钳位） */
} ApplicationLimits;

typedef struct
{
    MotorElectrical electrical;
    MotorThermal thermal;
    MotorTuning tuning;
    ApplicationLimits limits;
} MotorConfig;

/* 零极点自动整定 + Kt 派生 + 三重安全硬钳位（board_max 与 load_max_motor_i_a 取最小） */
PlatformStatus MotorModel_ResolveAndClamp(MotorConfig *cfg,
                                          float abs_max_board_current_a,
                                          float max_load_motor_current_a); /* [INIT/SERVICE] */

#endif /* MOTOR_MODEL_H */
