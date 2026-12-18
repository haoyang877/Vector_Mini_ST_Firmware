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
    COMM_TASK_CALIB_COGGING,     /* 正反双圈慢速闭环标定 512 点齿槽转矩前馈表 */
} CommissioningTaskId;

typedef enum
{
    COMM_STEP_RUNNING = 0,
    COMM_STEP_DONE_SAVE_USER,  /* 结果写入 Page B (UserParam: 电机或负载参数) */
    COMM_STEP_DONE_SAVE_CALIB, /* 结果写入 Page A (FactoryCalib: 传感器标定) */
    COMM_STEP_DONE_NO_SAVE,
    COMM_STEP_FAILED,
} CommissioningStepStatus;

#define COMM_ROTOR_BINS 256U
#define COMM_LUT_OUTPUT_LEN 1024U
#define COMM_DUAL_SAMPLES 512U
#define COMM_DUAL_HALF_SAMPLES (COMM_DUAL_SAMPLES / 2U)
#define COMM_COGGING_BINS 512U

typedef struct
{
    int32_t motor_rel_q15;
    uint16_t sin_raw;
    uint16_t cos_raw;
} DualCalibSample;

/* 标定/自辨识/保存共用暂存区（仅 OFF/CALIBRATE 态独占借用，0 额外常驻 RAM） */
typedef union
{
    struct
    {
        int32_t error_sum[COMM_LUT_OUTPUT_LEN]; /* [0..4095] = 4096 B，全分辨率 1024 分箱误差和 */
        union
        {
            uint16_t samples[COMM_LUT_OUTPUT_LEN]; /* [4096..6143] = 2048 B，采样期分箱计数 */
            int16_t lut_out[COMM_LUT_OUTPUT_LEN];  /* [4096..6143] = 2048 B，后处理就地写表供 Page A 零重叠拼装 */
        } bins;
    } rotor_ws;
    struct
    {
        DualCalibSample samples[COMM_DUAL_SAMPLES]; /* [0..4095] */
        int16_t lut_out[COMM_LUT_OUTPUT_LEN];       /* [4096..6143] */
    } dual_ws;
    struct
    {
        int32_t fwd_sum[COMM_COGGING_BINS]; /* [0..2047] */
        int32_t rev_sum[COMM_COGGING_BINS]; /* [2048..4095] */
        uint8_t fwd_cnt[COMM_COGGING_BINS]; /* [4096..4607] */
        uint8_t rev_cnt[COMM_COGGING_BINS]; /* [4608..5119] */
        int16_t lut_out[COMM_COGGING_BINS]; /* [5120..6143] 供 Page A 无重叠拼装 */
    } cog_ws;
    ScopeSample scope_ws[AXIS_SCOPE_CAPACITY]; /* 384 * 16 B = 6144 B，与标定严格互斥 */
    uint8_t raw_bytes[6144];
} ServiceScratch;

typedef char service_scratch_size_check[(sizeof(ServiceScratch) == 6144U) ? 1 : -1];

typedef struct
{
    bool valid;
    bool geom_valid;
    uint16_t geom_blocks;
    uint32_t epoch;
    int32_t elec_turns;
    float elec_rad;
    float corr_delta_rad;
    float elec_vel_rad_s;
    float center_norm;
} CommissioningObserverView;

typedef struct
{
    uint8_t primitive;
    uint8_t phase_mask_abc;
    bool override_elec_angle;
    bool run_observer;
    bool reset_observer;
    uint8_t observer_geom_mode; /* 0=自适应偏置与几何, 1=冻结偏置仅更新几何, 2=冻结偏置与几何 */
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
    bool has_dual_output;
    float hall_sin_offset;
    float hall_cos_offset;
    float hall_sin_amp;
    float hall_cos_amp;
    bool hall_inverted;
    float dual_phase_offset_rad;
    float dual_hysteresis_rad; /* 双向标定测得的 CW/CCW 最大迟滞差（供产线装配质检） */
    int8_t output_direction;
    const int16_t *output_lut_ptr;
    uint16_t output_lut_count;
    bool has_cogging_lut;
    const int16_t *cogging_lut_ptr;
    uint16_t cogging_lut_count;
    HwSelfTestReport hw_check;
} CommissioningResult;

typedef struct
{
    /* 公共运行控制头（高频字段集中置前，确保 ARM Thumb-16 短偏移零额外指令） */
    CommissioningTaskId active_task;
    CommissioningTaskId completed_task;
    ServiceScratch *scratch;
    uint8_t stage;
    uint8_t progress_pct;
    int8_t detected_dir;
    bool needs_observer;
    uint32_t stage_ticks;
    uint32_t sample_count;
    float test_voltage_v;
    float test_current_a;

    /* 公共标定原语共享状态：Comm_DriveOutputVelPi + Comm_StepAlignAndProbeDir */
    float vel_pi_integral;
    int32_t align_sum_q15;
    uint16_t align_anchor_q15;
    uint16_t align_prev_raw_q15;

    /* 各任务严格互斥的私有工作态联合体（消除跨任务字段借用并大幅压缩常驻 SRAM） */
    union
    {
        struct
        {
            float v_low_v;
            float i_low_a;
            float v_dead_v;
            float accum_v;
            float accum_i;
            float accum_di_dt;
            float prev_i_a;
        } rl;

        struct
        {
            uint32_t phase_u32;
            uint32_t phase_start_u32;
            uint32_t elec_wraps;
            float freq1_hz;
            float freq2_hz;
            float elec_revs1;
            float vd_sum;
            float vq_sum;
            float id_sum;
            float iq_sum;
            float vd1;
            float vq1;
            float id1;
            float iq1;
            float pp1;
            int32_t mech_sum1;
            int32_t mech_sum;
            uint16_t prev_raw_q15;
        } flux;

        struct
        {
            float steady_effort[4]; /* +v1, +v2, -v1, -v2 四档稳态出力均值 */
            float accum_effort;
            float prev_vel;
            float acc_num; /* sum(tau_net * alpha) */
            float acc_den; /* sum(alpha^2) */
        } load;

        struct
        {
            int32_t sum_q15;
            uint16_t anchor_q15;
        } elec_zero;

        struct
        {
            bool bias_frozen;
            uint16_t freeze_block;
            uint32_t obs_epoch;
            int32_t start_turns;
            float we_tgt;
            float we_enc;
            float speed_ref_e;
            float start_theta_rad;
            float spd_kp;
            float spd_ki;
            float spd_integral;
            int32_t travel_q15;
            uint16_t start_anchor_q15;
            uint16_t prev_dir_q15;
        } rotor;

        struct
        {
            float start_rotor_rad;
            float stage_start_rad;
            uint16_t start_rotor_q15;
            uint16_t sample_idx;
            uint32_t sin_sum;
            uint32_t cos_sum;
            int64_t motor_sum;
            uint32_t bucket_cnt;
        } dual;

        struct
        {
            float kp_i;
            float kd_i;
            float ref_angle_rad;
            float pos_integral;
        } cog;

        struct
        {
            float vbus_sum;
            float kcl_max;
            float noise_peak_a;
            float phase_accum_abc[3];
            uint16_t rotor_anchor_q15;
            int16_t rotor_min_rel;
            int16_t rotor_max_rel;
        } hw;
    } task;

    MotorConfig cfg_copy;
    LoadModel load_copy;
    CommissioningResult result;
} CommissioningRunner;

/**
 * @brief 启动一项离线自辨识或传感器标定任务。
 * @param runner 任务运行器实例。
 * @param task_id 任务类型编号。
 * @param scratch 6 KiB 共用暂存区指针。
 * @param cfg 当前只读电机配置快照。
 * @param load 当前只读负载模型快照。
 * @return PLAT_OK 或错误码。
 * @note 仅在 OFF 态由 Control 域调用。
 */
/* 快环标定/辨识单拍输入快照（替代 16 参数列表，实现 4 寄存器零栈传递） */
typedef struct
{
    float dt_s;
    float ia_a;
    float ib_a;
    float ic_a;
    float id_a;
    float iq_a;
    float vd_v;
    float vq_v;
    float vbus_v;
    const SensorRaw *rotor_raw;
    const SensorRaw *output_raw;
    const AxisFeedback *fb;
    const CommissioningObserverView *obs;
} CommissioningFastInput;

#if CFG_ENABLE_COMMISSIONING
PlatformStatus Commissioning_Start(CommissioningRunner *runner,
                                   CommissioningTaskId task_id,
                                   ServiceScratch *scratch,
                                   const MotorConfig *cfg,
                                   const LoadModel *load); /* [CTRL_ISR] */

CommissioningStepStatus Commissioning_StepFast(CommissioningRunner *runner,
                                               const CommissioningFastInput *in,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit); /* [FAST_ISR] */

bool Commissioning_Finalize(CommissioningRunner *runner); /* [SERVICE] */

void Commissioning_Cancel(CommissioningRunner *runner); /* [CTRL_ISR] */

const CommissioningResult *
Commissioning_GetResult(const CommissioningRunner *runner); /* [SERVICE] */
#else
static inline PlatformStatus Commissioning_Start(CommissioningRunner *runner,
                                                 CommissioningTaskId task_id,
                                                 ServiceScratch *scratch,
                                                 const MotorConfig *cfg,
                                                 const LoadModel *load)
{
    (void)runner;
    (void)task_id;
    (void)scratch;
    (void)cfg;
    (void)load;
    return PLAT_ERR_UNSUPPORTED;
}

static inline CommissioningStepStatus
Commissioning_StepFast(CommissioningRunner *runner,
                       const CommissioningFastInput *in,
                       CommissioningDriveRequest *out_drive,
                       uint32_t *out_fault_bit)
{
    (void)runner;
    (void)in;
    (void)out_drive;
    if (out_fault_bit != NULL)
    {
        *out_fault_bit = 0U;
    }
    return COMM_STEP_FAILED;
}

static inline bool Commissioning_Finalize(CommissioningRunner *runner)
{
    (void)runner;
    return false;
}

static inline void Commissioning_Cancel(CommissioningRunner *runner)
{
    (void)runner;
}

static inline const CommissioningResult *Commissioning_GetResult(const CommissioningRunner *runner)
{
    (void)runner;
    return NULL;
}
#endif

#endif /* COMMISSIONING_PORT_H */
