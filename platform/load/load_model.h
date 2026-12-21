#ifndef LOAD_MODEL_H
#define LOAD_MODEL_H

#include "platform_types.h"

/*
 * [维5] 机械负载、广义传动、谐振抑制与扰动观测契约（与 MCU / Board / Motor / Sensor 零耦合）：
 * - 广义传动比 G = motor_rad / output_unit：
 *     • 旋转机构（LOAD_MOTION_ROTARY_RAD）：output_unit = rad, effort = N·m, G = 减速比 N（直驱=1）
 *     • 直线机构（LOAD_MOTION_LINEAR_M）：  output_unit = m,   effort = N,   丝杠 G = 2*pi/lead, 轮毂 G = 1/R
 * - 区分正驱效率与反驱效率、内置 2 级 Notch + LPF 双二阶滤波器组、4 kHz DOB 扰动观测及碰撞/堵转保护。
 */

typedef enum
{
    LOAD_MOTION_ROTARY_RAD = 0, /* 旋转：rad, rad/s, N·m */
    LOAD_MOTION_LINEAR_M = 1,   /* 直线：m, m/s, N */
} LoadMotionKind;

/* 1. 广义机械传动规格 */
typedef struct
{
    LoadMotionKind motion_kind;
    float trans_ratio_rad_per_unit; /* G = omega_motor / v_out（严格 > 0） */
    float drive_efficiency;         /* 正驱效率 (0, 1] */
    float backdrive_efficiency;     /* 反驱/发电效率 (0, 1] */
    int8_t output_direction;        /* +1 / -1 */
    float backlash_units;           /* 可选背隙（0 = 关闭） */
} TransmissionSpec;

/* 2. 广义负载动力学模型（全量使用输出端 SI 单位） */
typedef struct
{
    float inertia_eq;          /* 折算到输出端的等效总惯量(kg·m^2)或等效质量(kg) */
    float viscous_damping;     /* 粘性阻尼系数 B */
    float coulomb_friction;    /* 库仑静摩擦 tau_c 或 F_c */
    float friction_vel_smooth; /* 零速光滑带宽 omega_s / v_s（防零速高频抖振） */
    float static_bias_effort;  /* 恒定静态偏置力/力矩（如垂直升降轴恒重） */
    float gravity_amp_effort;  /* 单自由度摆臂重力幅值（多连杆设为 0，由上位机 torque_ff 下发） */
    float gravity_zero_phase;  /* 单自由度重力零点相位 */
} LoadDynamics;

/* 3. 双二阶滤波器配置（Notch 陷波器或 2 阶 Butterworth 低通） */
typedef struct
{
    bool enabled;
    float center_freq_hz; /* 中心频率 / 截止频率（0 = 关闭） */
    float quality_factor; /* Q 值（Notch 典型 2~10；LPF 默认 0.7071） */
    float notch_depth;    /* 仅 Notch 有效：0.0=深陷波，0.1~0.5=有限深度 */
} BiquadStageConfig;

/* 4. 扰动观测器（DOB/ESO）与负载侧结构/防撞/堵转红线 */
typedef struct
{
    float dob_bandwidth_hz;     /* 观测器带宽（0 = 关闭） */
    float dob_comp_gain;        /* 抗扰前馈抵消比例 [0.0, 0.9]（0 = 只监测碰撞不介入控制） */
    float max_output_effort;    /* 减速机/丝杠/结构件极限出力（0 = 不限；独立于电机红线！） */
    float collision_effort_thr; /* 无传感碰撞判定扰动突变阈值（0 = 关闭） */
    uint16_t collision_hold_ms;
    float stall_effort_thr; /* 堵转判定出力阈值（0 = 关闭） */
    float stall_vel_thr;    /* 堵转判定低速阈值 */
    uint16_t stall_hold_ms;
} LoadProtectionSpec;

typedef struct
{
    TransmissionSpec transmission;
    LoadDynamics dynamics;
    BiquadStageConfig notch[2];
    BiquadStageConfig iq_lpf;
    LoadProtectionSpec protection;
} LoadModel;

/* 双二阶滤波器运行状态（Transposed Direct Form II，单精度数值最优） */
typedef struct
{
    float b0, b1, b2;
    float a1, a2;
    float z1, z2;
    bool active;
} BiquadFilterState;

typedef struct
{
    BiquadFilterState notch[2];
    BiquadFilterState iq_lpf;
} LoadFilterBank;

/* 4 kHz 负载扰动观测器（Luenberger ESO）与碰撞/堵转状态 */
typedef struct
{
    float vel_hat;         /* 观测器估计速度 */
    float dist_effort_hat; /* 观测器估计等效外部扰动出力（正值 = 阻碍正向运动） */
    float collision_timer_s;
    float stall_timer_s;
    bool initialized;
} LoadDobState;

/* ─── 负载模型验证与广义传动折算 ─── */
void LoadModel_InitDefault(LoadModel *load);
PlatformStatus LoadModel_Validate(LoadModel *load);

float LoadModel_ComputeFeedforwardEffort(const LoadModel *load,
                                         float pos_out,
                                         float vel_ref,
                                         float acc_ref); /* [CTRL_ISR] 物理动力学前馈 */

float LoadModel_OutputEffortToMotorTorque(const LoadModel *load,
                                          float output_effort,
                                          float output_vel); /* [CTRL_ISR] 含正反驱效率 */

float LoadModel_MotorTorqueToOutputEffort(const LoadModel *load,
                                          float motor_torque_nm,
                                          float output_vel); /* [CTRL_ISR] 遥测与 DOB 使用 */

float LoadModel_MaxMotorTorqueNm(const LoadModel *load); /* [INIT/SERVICE] 用于三重硬钳位 */

/* 显式直驱传动判定：仅旋转机构且传动比 < 2.0 视为直驱（消除控制内核内散落的隐式魔数判断） */
static inline bool LoadModel_IsDirectDrive(const LoadModel *load)
{
    return load != NULL && load->transmission.motion_kind == LOAD_MOTION_ROTARY_RAD &&
           load->transmission.trans_ratio_rad_per_unit < 2.0f;
}

/* ─── 双二阶滤波器组（机械谐振陷波 + 指令低通；未启用时编译期折叠为零字节空桩） ─── */
#if CFG_ENABLE_LOAD_NOTCH
void Biquad_Reset(BiquadFilterState *filter);
void Biquad_ConfigureNotch(BiquadFilterState *filter,
                           const BiquadStageConfig *cfg,
                           float sample_hz);
void Biquad_ConfigureLowpass(BiquadFilterState *filter,
                             const BiquadStageConfig *cfg,
                             float sample_hz);
float Biquad_Step(BiquadFilterState *filter, float input);

void LoadFilterBank_Configure(LoadFilterBank *bank, const LoadModel *load, float sample_hz);
void LoadFilterBank_Reset(LoadFilterBank *bank);
float LoadFilterBank_Step(LoadFilterBank *bank, float input);
#else
static inline void LoadFilterBank_Configure(LoadFilterBank *bank,
                                            const LoadModel *load,
                                            float sample_hz)
{
    (void)bank;
    (void)load;
    (void)sample_hz;
}

static inline void LoadFilterBank_Reset(LoadFilterBank *bank)
{
    (void)bank;
}

static inline float LoadFilterBank_Step(LoadFilterBank *bank, float input)
{
    (void)bank;
    return input;
}
#endif

/* ─── 负载扰动观测器（DOB/ESO）与无传感碰撞/堵转保护（未启用时编译期折叠为零字节空桩） ─── */
#if CFG_ENABLE_LOAD_DOB
void LoadDob_Reset(LoadDobState *dob, float current_vel);
uint32_t LoadDob_Step(LoadDobState *dob,
                      const LoadModel *load,
                      float measured_vel,
                      float applied_output_effort,
                      float expected_model_effort,
                      float eso_dist_effort,
                      float dt_s,
                      float *out_comp_effort); /* [CTRL_ISR] 返回碰撞/堵转故障位 */
#else
static inline void LoadDob_Reset(LoadDobState *dob, float current_vel)
{
    (void)dob;
    (void)current_vel;
}

static inline uint32_t LoadDob_Step(LoadDobState *dob,
                                    const LoadModel *load,
                                    float measured_vel,
                                    float applied_output_effort,
                                    float expected_model_effort,
                                    float eso_dist_effort,
                                    float dt_s,
                                    float *out_comp_effort)
{
    (void)dob;
    (void)load;
    (void)measured_vel;
    (void)applied_output_effort;
    (void)expected_model_effort;
    (void)eso_dist_effort;
    (void)dt_s;
    if (out_comp_effort != NULL)
    {
        *out_comp_effort = 0.0f;
    }
    return 0U;
}
#endif

#endif /* LOAD_MODEL_H */
