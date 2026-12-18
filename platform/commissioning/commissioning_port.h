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
    CommissioningTaskId active_task;
    CommissioningTaskId completed_task;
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
    int32_t angle_sum_q15;
    uint16_t angle_anchor_q15;
    uint16_t prev_raw_q15;
    int8_t detected_dir;

    /* 双编输出轴双向联合标定采样状态 */
    float dual_start_rotor_rad;
    float dual_stage_start_rad;
    uint16_t dual_start_rotor_q15;
    uint32_t dual_sin_sum;
    uint32_t dual_cos_sum;
    int64_t dual_motor_sum;
    uint32_t dual_bucket_cnt;
    uint16_t dual_sample_idx;

    /* ID_LOAD 专用状态（恒速正反转 + 正弦加速回归） */
    float load_vel_integral;
    float load_steady_effort[4]; /* +v1, +v2, -v1, -v2 四档稳态出力均值 */
    float load_prev_vel;
    float load_acc_num; /* sum(tau_net * alpha) */
    float load_acc_den; /* sum(alpha^2) */

    /* ID_FLUX_PP 专用状态（两档同步拖转测极对数与死区自抵消永磁磁链） */
    uint32_t flux_phase_u32;
    uint32_t flux_phase_start_u32;
    uint32_t flux_elec_wraps;
    float flux_freq1_hz;
    float flux_freq2_hz;
    float flux_elec_revs1;
    float flux_vd_sum;
    float flux_vq_sum;
    float flux_id_sum;
    float flux_iq_sum;
    float flux_vd1;
    float flux_vq1;
    float flux_id1;
    float flux_iq1;
    float flux_pp1;
    int32_t flux_mech_sum1;

    /* 齿槽标定极点配置增益（启动时算一次，避免 20 kHz ISR 内调用 sqrtf） */
    float cog_kp_i;
    float cog_kd_i;

    /* 无感磁链观测器 1024 点转子 LUT 标定状态（抗 1p/2p/6p 电周期干扰） */
    bool needs_observer;
    bool rotor_bias_frozen;
    uint16_t rotor_freeze_block;
    uint32_t rotor_obs_epoch;
    int32_t rotor_start_turns;
    float rotor_we_tgt;
    float rotor_we_enc;
    float rotor_speed_ref_e;
    float rotor_start_theta_rad;
    float rotor_spd_kp;
    float rotor_spd_ki;

    /* 首板安全自检暂存（复用主运行器，零额外常驻缓冲） */
    int16_t hw_rotor_min_rel;
    int16_t hw_rotor_max_rel;
    float hw_accum_abc[3];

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
PlatformStatus Commissioning_Start(CommissioningRunner *runner,
                                   CommissioningTaskId task_id,
                                   ServiceScratch *scratch,
                                   const MotorConfig *cfg,
                                   const LoadModel *load); /* [CTRL_ISR] */

/**
 * @brief 20 kHz 快环推进标定激励与原始数据采集（保持 O(1) 有界耗时）。
 * @param runner 任务运行器实例。
 * @param dt_s 快环周期（秒）。
 * @param ia_a A 相电流（A）。
 * @param ib_a B 相电流（A）。
 * @param ic_a C 相电流（A）。
 * @param id_a d 轴电流（A）。
 * @param iq_a q 轴电流（A）。
 * @param vd_v d 轴施加电压（V）。
 * @param vq_v q 轴施加电压（V）。
 * @param vbus_v 母线电压（V）。
 * @param rotor_raw 转子传感器原码。
 * @param output_raw 输出传感器原码。
 * @param fb 当前融合反馈。
 * @param out_drive 输出 3 原语驱动请求。
 * @param out_fault_bit 失败时输出故障位。
 * @return 单拍执行状态。
 */
CommissioningStepStatus Commissioning_StepFast(CommissioningRunner *runner,
                                               float dt_s,
                                               float ia_a,
                                               float ib_a,
                                               float ic_a,
                                               float id_a,
                                               float iq_a,
                                               float vd_v,
                                               float vq_v,
                                               float vbus_v,
                                               const SensorRaw *rotor_raw,
                                               const SensorRaw *output_raw,
                                               const AxisFeedback *fb,
                                               const CommissioningObserverView *obs,
                                               CommissioningDriveRequest *out_drive,
                                               uint32_t *out_fault_bit); /* [FAST_ISR] */

/**
 * @brief 在关波后的 Service 主循环完成标定后处理（LUT 拟合、平滑与相位解算）。
 * @param runner 已完成采样的任务运行器实例。
 * @return true 表示结果合法可落盘，false 表示数据异常拒绝覆盖 Flash。
 * @note 仅在 PWM 确认关断后由 Service 域调用，绝不占用 20 kHz ISR 预算。
 */
bool Commissioning_Finalize(CommissioningRunner *runner); /* [SERVICE] */

/**
 * @brief 取消当前标定任务并释放暂存区借用。
 * @param runner 任务运行器实例。
 */
void Commissioning_Cancel(CommissioningRunner *runner); /* [CTRL_ISR] */

/**
 * @brief 只读获取标定/辨识结果视图。
 * @param runner 任务运行器实例。
 * @return 结果结构只读指针。
 */
const CommissioningResult *
Commissioning_GetResult(const CommissioningRunner *runner); /* [SERVICE] */

#endif /* COMMISSIONING_PORT_H */
