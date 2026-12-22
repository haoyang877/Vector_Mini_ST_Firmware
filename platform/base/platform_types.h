#ifndef PLATFORM_TYPES_H
#define PLATFORM_TYPES_H

#include "platform_config.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 平台编译期硬上限（静态内存分配，零堆分配） */
#ifndef PLAT_MAX_AXES
#define PLAT_MAX_AXES 2U
#endif

#define PLAT_PI 3.14159265358979323846f
#define PLAT_TWO_PI 6.28318530717958647692f
#define PLAT_DEG_TO_RAD (PLAT_PI / 180.0f)
#define PLAT_Q15_TO_RAD (PLAT_TWO_PI / 65536.0f)
#define PLAT_RAD_TO_Q15 (65536.0f / PLAT_TWO_PI)
#define PLAT_U21_COUNTS 2097152U
#define PLAT_U21_MASK 0x1FFFFFU
#define PLAT_U21_TO_RAD (PLAT_TWO_PI / 2097152.0f)
/* 中心对齐 PWM 固有计算 1 拍 + 零阶保持 0.5 拍总延迟（供 FOC 电压角超前与齿槽相位对齐共用） */
#define PLAT_PWM_ZOH_DELAY_TICKS 1.5f

/* 跨层公共魔数（Bootloader 交接与产品身份页） */
#define BOOT_REQUEST_MAGIC 0x424F4F54U /* "BOOT" */
#define YGI_PROFILE_MAGIC 0x53593549U  /* "Y5IS" */

/* 20 kHz 快环热代码段与冷代码段统一属性宏（收敛编译器方言，消除各模块重复 #if defined(__clang__)） */
#if defined(__clang__) && defined(__arm__)
#define PLAT_FAST_FUNC __attribute__((section(".fast_code")))
#define PLAT_FAST_NOINLINE __attribute__((section(".fast_code"), noinline))
#else
#define PLAT_FAST_FUNC
#define PLAT_FAST_NOINLINE
#endif

#if defined(__clang__)
#define PLAT_NOINLINE __attribute__((noinline))
#define PLAT_COLD_FUNC __attribute__((noinline, minsize))
#define PLAT_MINSIZE_FUNC __attribute__((minsize))
#else
#define PLAT_NOINLINE
#define PLAT_COLD_FUNC
#define PLAT_MINSIZE_FUNC
#endif

/* 磁链观测器直流偏置与几何椭圆校正模式（跨标定/FOC/运行时共享） */
typedef enum
{
    OBS_GEOM_ADAPT_ALL = 0U,   /* 自适应更新直流偏置 b_hat 与椭圆几何 (cx, cy, W) */
    OBS_GEOM_FREEZE_BIAS = 1U, /* 冻结偏置 b_hat，按整数机械圈精锁几何 (cx, cy, W) */
    OBS_GEOM_FREEZE_ALL = 2U,  /* 冻结偏置与几何，保持零块跳变参考角 */
} ObserverGeomMode;

/* 1:1 高阻尼直驱位置环到位 HOLD 阶段状态 */
typedef enum
{
    DD_HOLD_INACTIVE = 0U, /* 运动中或未启用直驱 HOLD */
    DD_HOLD_SETTLING = 1U, /* 已到位等待 50 ms 静稳驻留 */
    DD_HOLD_LOCKED = 2U,   /* 已冻结速度环积分，保持静稳支撑转矩 */
} DirectDriveHoldPhase;

/* 离线标定/辨识待落盘事务类型（Fast/Control 域置位，Service 域安全落盘） */
typedef enum
{
    COMM_SAVE_NONE = 0U,
    COMM_SAVE_USER_PAGE_B = 1U,  /* 电参数/负载辨识结果写入 Page B */
    COMM_SAVE_CALIB_PAGE_A = 2U, /* 角度/双编/齿槽标定后处理并写入 Page A */
    COMM_SAVE_ZERO_PAGE_B = 3U,  /* 机械设零偏置写入 Page B（不擦写 Page A） */
} CommSaveKind;

/* 离线标定/辨识任务结果码（跨运行时与协议层共享） */
typedef enum
{
    COMM_RES_NONE = 0U,
    COMM_RES_RUNNING = 1U,
    COMM_RES_SUCCEEDED = 2U,
    COMM_RES_CANCELLED = 3U,
    COMM_RES_FAILED = 4U,
    COMM_RES_SAVE_FAILED = 5U,
} CommJobResult;

/* AxisTelemetry.output_flags 位掩码 */
#define AXIS_OUT_FLAG_HALL_FRESH (1U << 0U)
#define AXIS_OUT_FLAG_TRACKED_FRESH (1U << 1U)
#define AXIS_OUT_FLAG_ZERO_SET (1U << 2U)
#define AXIS_OUT_FLAG_DUAL_ALIGNED (1U << 3U)
#define AXIS_OUT_FLAG_HAS_HALL (1U << 4U)

/* ParamStatus 查询标志位掩码 */
#define PARAM_STS_FLAG_HAS_SAVED (1U << 0U)
#define PARAM_STS_FLAG_DIRTY (1U << 1U)
#define PARAM_STS_FLAG_SAVE_FAILED (1U << 2U)

/* 底层 3 原语功率执行指令（供 FOC 内核、离线标定与运行时共享，打破跨层反向依赖） */
typedef enum
{
    DRIVE_PRIM_FREEWHEEL = 0,
    DRIVE_PRIM_BRAKE_LOWSIDE = 1,
    DRIVE_PRIM_OPEN_VOLTAGE = 2,
    DRIVE_PRIM_CURRENT_DQ = 3,
} DrivePrimitiveKind;

/* 统一返回状态码（跨 HAL / 功率板 / 参数 / 运行时 / 协议共享） */
typedef enum
{
    PLAT_OK = 0,
    PLAT_ERR_INVALID_ARG,
    PLAT_ERR_NOT_READY,
    PLAT_ERR_BUSY,
    PLAT_ERR_DENIED_STATE, /* 当前状态不允许（如运行态写 RW_IDLE 参数） */
    PLAT_ERR_OUT_OF_RANGE,
    PLAT_ERR_UNSUPPORTED,
    PLAT_ERR_IO, /* SPI / CAN / Flash 硬件操作失败 */
    PLAT_ERR_CRC,
    PLAT_ERR_TIMEOUT,
} PlatformStatus;

/* 五态主状态机（全局唯一枚举；仅 Control 域串行迁移） */
typedef enum
{
    AXIS_STATE_OFF = 0,
    AXIS_STATE_RUN = 1,
    AXIS_STATE_CALIBRATE = 2,
    AXIS_STATE_FAULT = 3,
    AXIS_STATE_BOOTLOAD = 4,
} AxisState;

/* RUN 态下的正交控制子模式（统一在广义负载输出空间工作：rad/N·m 或 m/N） */
typedef enum
{
    CTRL_MODE_NONE = 0,
    CTRL_MODE_TORQUE = 1,        /* 直接广义出力闭环（力矩 N·m 或 推力 N） */
    CTRL_MODE_SPEED = 2,         /* 广义速度闭环 + 物理负载前馈 */
    CTRL_MODE_POSITION_OTG = 3,  /* 内部零超调加加速度受限 OTG 位置伺服 */
    CTRL_MODE_MIT_IMPEDANCE = 4, /* effort = kp*(p_ref-p) + kd*(v_ref-v) + effort_ff */
    CTRL_MODE_SYNC_POSITION = 5, /* 外部高频插补直通 CSP */
    CTRL_MODE_CURRENT_IQ = 6,    /* 电机侧直接 Iq 电流闭环（现役主控 mode=1 零折算误差） */
} ControlMode;

/* 参数基础值类型（参数字典与协议共享） */
typedef enum
{
    PARAM_TYPE_U32 = 0,
    PARAM_TYPE_I32 = 1,
    PARAM_TYPE_F32 = 2,
} ParamType;

/* 统一故障位掩码（32-bit；覆盖功率板/电机/传感/通信/负载碰撞与堵转） */
typedef enum
{
    FAULT_BIT_NONE = 0U,
    FAULT_BIT_HW_OVERCURRENT = (1U << 0),  /* 硬件刹车 BKIN / 栅驱 VDS 过流 */
    FAULT_BIT_SW_OVERCURRENT = (1U << 1),  /* 软件相电流/母线电流过流 */
    FAULT_BIT_OVERVOLTAGE = (1U << 2),     /* 母线过压 */
    FAULT_BIT_UNDERVOLTAGE = (1U << 3),    /* 母线欠压 */
    FAULT_BIT_MOSFET_OVERTEMP = (1U << 4), /* 功率管过温 */
    FAULT_BIT_MOTOR_OVERTEMP = (1U << 5),  /* 电机绕组过温 */
    FAULT_BIT_THERMAL_I2T = (1U << 6),     /* I^2*t 堵转/过载热保护 */
    FAULT_BIT_ROTOR_SENSOR = (1U << 7),    /* 转子主传感掉线或 CRC 错误 */
    FAULT_BIT_OUTPUT_SENSOR = (1U << 8),   /* 输出轴传感故障或辨圈异常 */
    FAULT_BIT_SENSORLESS = (1U << 9),      /* 观测器发散或启动失步 */
    FAULT_BIT_COMM_TIMEOUT = (1U << 10),   /* 上位机控制帧看门狗超时 */
    FAULT_BIT_GATE_DRIVER = (1U << 11),    /* 外部智能栅驱故障 */
    FAULT_BIT_INVALID_PARAM = (1U << 12),  /* 参数或出厂标定无效 */
    FAULT_BIT_CALIBRATION_FAIL = (1U << 13),
    FAULT_BIT_POS_LIMIT = (1U << 14),      /* 超出广义行程软限位 */
    FAULT_BIT_OUTER_OVERRUN = (1U << 15),  /* 外环周期过载 */
    FAULT_BIT_LOAD_COLLISION = (1U << 16), /* 负载 DOB 检测到无传感外部碰撞 */
    FAULT_BIT_LOAD_STALL = (1U << 17),     /* 负载大出力持续低速堵转 */
} FaultBitMask;

/* 通用 CAN / CAN-FD 帧（MCU 层与协议层共用） */
#define CAN_FRAME_FLAG_EXT_ID (1U << 0)
#define CAN_FRAME_FLAG_FDF (1U << 1)
#define CAN_FRAME_FLAG_BRS (1U << 2)

typedef struct
{
    uint32_t id;
    uint8_t dlc;   /* 0..8 (CAN 2.0) 或 0..64 (CAN-FD) */
    uint8_t flags; /* CAN_FRAME_FLAG_* */
    uint8_t reserved[2];
    uint8_t data[64];
} CanFrame;

/* Service 域（协议） → Control 域（唯一状态机）跨边界命令 DTO */
typedef enum
{
    CMD_OP_NONE = 0,
    CMD_OP_DISABLE,
    CMD_OP_START_MODE,
    CMD_OP_SET_TARGET,
    CMD_OP_RENEW_LEASE,
    CMD_OP_START_COMMISSIONING,
    CMD_OP_CANCEL_COMMISSIONING,
    CMD_OP_CLEAR_FAULT,
    CMD_OP_ENTER_BOOTLOAD,
} AxisCommandOp;

typedef struct
{
    uint32_t cmd_seq;
    uint32_t timestamp_ms; /* 喂通信看门狗用 */
    AxisCommandOp op;
    ControlMode mode;
    union
    {
        struct
        {
            float torque_nm; /* 广义出力：旋转 N·m 或 直线 N */
        } torque;
        struct
        {
            float iq_a; /* 电机侧直接 Iq 给定 (A) */
        } current;
        struct
        {
            uint8_t flags; /* 1=HOST_POSITION_UNLIMITED */
        } start;
        struct
        {
            float speed_rad_s;  /* 广义速度：rad/s 或 m/s */
            float torque_ff_nm; /* 外部前馈出力（如上位机多连杆重力） */
        } speed;
        struct
        {
            float pos_rad;         /* 广义位置：rad 或 m */
            float max_speed_rad_s; /* 本次动作速度上限（<=0 则沿用全局限速） */
            bool unlimited;        /* 本次位置会话跳过软限位（Type 117 start_flags=1） */
        } position;
        struct
        {
            float pos_rad;
            float vel_rad_s;
            float kp;
            float kd;
            float torque_ff_nm;
        } mit;
        struct
        {
            uint8_t task_id;
            uint32_t task_arg;
        } commissioning;
    } payload;
} AxisCommand;

/* Control 域 → Service 域（协议）跨边界只读遥测快照 */
typedef struct
{
    uint32_t seq;
    AxisState state;
    ControlMode active_mode;
    uint32_t fault_bits;
    uint32_t warning_bits;
    float joint_pos_rad;   /* 广义输出位移（rad 或 m） */
    float joint_vel_rad_s; /* 广义输出速度（rad/s 或 m/s） */
    float ref_pos_rad;     /* 输出轴参考位置（无位置参考时为 NAN） */
    float ref_vel_rad_s;   /* 输出轴参考速度（无速度参考时为 NAN） */
    float rotor_pos_rad;   /* 电机侧多圈机械位置 (rad) */
    float rotor_vel_rad_s; /* 电机侧机械转速 (rad/s) */
    float iq_ref_a;        /* 电流环 Iq 给定 (A，非 RUN 态为 NAN) */
    float iq_a;
    float id_a;
    float ibus_a;
    float vq_v;
    float vd_v;
    float torque_est_nm;   /* 广义输出估计出力（N·m 或 N） */
    float dist_effort_est; /* DOB 实时估计的外部等效扰动出力 */
    float vbus_v;
    float mosfet_temp_c;
    float motor_temp_c;
    float output_hall_rad; /* 独立线性霍尔去零后单圈角 [0, 2pi) 或 NAN */
    float output_zero_rad; /* 当前有效输出轴机械零位 (rad) */
    float gear_ratio;      /* 广义传动比（电机轴/输出轴） */
    uint32_t session_epoch;
    uint32_t output_age_ms;
    uint32_t sample_counter;
    uint32_t comm_epoch;
    uint16_t sensor_health;
    int8_t output_direction;
    uint8_t output_flags; /* Type 126 flags: bit0=hall bit1=tracked bit2=zero bit3=cal bit4=has_hall */
    uint8_t pwm_actually_off;
    uint8_t offsets_ready;
    uint8_t motor_temp_valid;
    uint8_t calib_ready;
    uint8_t commissioning_state;
    uint8_t commissioning_progress_pct;
    uint8_t last_comm_result;    /* 0=NONE 1=IN_PROG 2=DONE 3=CANCEL 4=FAIL 5=SAVE_FAIL */
    uint8_t last_comm_committed; /* 1=已写入 Flash */
    uint8_t legacy_calib_loaded; /* 1=当前 Page A 为只读现役 schema14 记录 */
    uint16_t elec_zero_q15;
    uint16_t mech_zero_q15;
    int8_t rotor_direction;
} AxisTelemetry;

/* 首板安全自检（Bring-up Self-Test）分项通过掩码 */
typedef enum
{
    HW_CHECK_BIT_VBUS = (1U << 0),          /* 母线电压处于安全窗口 */
    HW_CHECK_BIT_CURRENT_NOISE = (1U << 1), /* 关波三相零偏噪声达标 */
    HW_CHECK_BIT_ROTOR_VALID = (1U << 2),   /* 转子编码器有效帧率达标 */
    HW_CHECK_BIT_ROTOR_STABLE = (1U << 3),  /* 转子静止角抖动达标 */
    HW_CHECK_BIT_PHASE_A = (1U << 4),       /* A 相微脉冲导通与采样极性正确 */
    HW_CHECK_BIT_PHASE_B = (1U << 5),       /* B 相微脉冲导通与采样极性正确 */
    HW_CHECK_BIT_PHASE_C = (1U << 6),       /* C 相微脉冲导通与采样极性正确 */
    HW_CHECK_BIT_KCL_BALANCE = (1U << 7),   /* 三相 KCL (Ia+Ib+Ic) 残差达标 */
    HW_CHECK_ALL_MASK = 0x00FFU,
} HwSelfTestPassMask;

/* 首板安全自检测量报告（20 B，AT32/STM32 双芯片共用） */
typedef struct
{
    uint16_t pass_mask;
    uint16_t rotor_valid_permille; /* 0..1000 (0.1%) */
    uint16_t rotor_span_q15;       /* 关波静止编码器峰峰值抖动 (Q15) */
    uint16_t vbus_10mv;            /* 母线电压均值 (0.01 V) */
    uint16_t noise_peak_ma;        /* 关波三相最大相电流噪声峰值 (mA) */
    int16_t phase_resp_ma[3];      /* 0°/120°/240° 激励对应主相稳态电流 (mA) */
    uint16_t kcl_err_ma;           /* 三相脉冲窗口最大 |Ia+Ib+Ic| 残差 (mA) */
    uint8_t completed;             /* 0=未运行 1=已完成 */
    uint8_t passed;                /* 1=全部 8 项通过 */
} HwSelfTestReport;

/* DWT 实时耗时审计与最近一次首板自检诊断快照 */
typedef struct
{
    uint16_t cycles_per_us;
    uint16_t fast_last_cycles;
    uint16_t fast_avg_cycles;
    uint16_t fast_max_cycles;
    uint16_t outer_last_cycles;
    uint16_t outer_avg_cycles;
    uint16_t outer_max_cycles;
    uint16_t outer_overrun_count;
    uint16_t fast_sensor_cycles; /* 20 kHz 阶段 1 耗时（SPI+ADC+传感融合，便于精准定界） */
    uint32_t fast_tick_count;
    HwSelfTestReport hw_check;
    /* 双编高精度计量快照（Type 129 op=2，供减速机背隙/传动误差与双编对齐检测） */
    float rotor_pos_rad;
    float joint_pos_rad;
    float output_abs_rad;
    float dual_diff_rad;
    float iq_a;
    uint16_t hall_sin_raw;
    uint16_t hall_cos_raw;
    uint16_t rotor_mech_q15;
    uint16_t sensor_health;
    uint8_t output_valid;
} AxisDiagnostics;

/* 片上高速录波（零额外常驻 RAM，严格互斥复用 6 KiB ServiceScratch：384 帧 × 16 B） */
#define AXIS_SCOPE_CAPACITY 384U

typedef enum
{
    SCOPE_STATE_IDLE = 0,
    SCOPE_STATE_ARMED = 1,
    SCOPE_STATE_CAPTURING = 2,
    SCOPE_STATE_DONE = 3,
} ScopeState;

typedef enum
{
    SCOPE_TRIG_IMMEDIATE = 0, /* 立即开录（稳态 FFT / 齿槽 / Notch 对比） */
    SCOPE_TRIG_ON_RUN = 1,    /* 轴进入 RUN 态瞬间开录 */
    SCOPE_TRIG_ON_IQ_REF = 2, /* |iq_ref_ma| >= trigger_ma 瞬间开录 */
    SCOPE_TRIG_ON_FAULT = 3,  /* 故障前触发黑匣子：运行期静默环录，故障瞬间自动冻结 */
} ScopeTriggerMode;

typedef struct
{
    int16_t iq_ref_ma;
    int16_t iq_meas_ma;
    int16_t id_meas_ma;
    int16_t iq_cog_ma;
    int16_t vel_mrads;
    int16_t pos_mrad;
    int16_t trq_mnm;
    int16_t dist_mnm;
} ScopeSample;

typedef struct
{
    uint8_t state;
    uint8_t trigger_mode;
    uint16_t decim;
    uint16_t captured_count;
    uint16_t capacity;
    uint16_t sample_rate_hz;
} AxisScopeStatus;

/* 现役 5 轴向日葵周期位置 / MIT v1 (Type 200~204, CAPS bit29/30/31) 跨层值对象 */
typedef enum
{
    CYCLIC_RES_OK = 0U,
    CYCLIC_RES_ACCEPTED = 1U,
    CYCLIC_RES_DENIED = 2U,
    CYCLIC_RES_BUSY = 3U,
    CYCLIC_RES_OUT_OF_RANGE = 4U,
} CyclicCtrlResult;

#define CYCLIC_OP_STATUS 0U
#define CYCLIC_OP_ARM_SHADOW 1U
#define CYCLIC_OP_ARM_ACTIVE 2U
#define CYCLIC_OP_DISARM 3U
#define CYCLIC_OP_ARM_MIT 4U

#define CYCLIC_FLAG_SYNCED (1U << 0)
#define CYCLIC_FLAG_APPLIED (1U << 1)
#define CYCLIC_FLAG_MIT_TERMINAL (1U << 2)
#define CYCLIC_DETAIL_WAIT_SETTLED 1U

typedef struct
{
    uint32_t kp_unm_per_rad;
    uint32_t kd_unm_per_rad_s;
    uint32_t torque_per_amp_unm_per_a;
    uint32_t current_slew_ua_per_s;
    uint32_t terminal_ki_unm_per_rad_s;
    uint32_t terminal_limit_unm;
    bool terminal;
} CyclicMitGains;

typedef struct
{
    uint8_t mode;
    uint8_t flags;
    uint16_t last_sequence;
    uint32_t session;
    uint32_t last_execute_tick_ms;
    uint32_t received;
    uint32_t applied;
    uint32_t rejected;
    uint32_t missing;
    uint32_t max_late_us;
    int32_t captured_reference_output_urad;
    int32_t captured_iq_ma;
    uint16_t detail;
} CyclicStatusSnap;

typedef struct
{
    int32_t position_urad;
    int32_t speed_urad_s;
    int32_t dynamics_u; /* Type202: acceleration_urad_s2; Type203: feedforward_unm */
} CyclicAxisPoint;

typedef struct
{
    uint32_t session;
    uint32_t execute_tick_ms;
    uint16_t sequence;
    uint16_t settled_mask;
    bool mit;
    CyclicAxisPoint axes[3];
} CyclicBroadcastPoint;

typedef struct
{
    uint32_t session;
    uint32_t sample_ms;
    int32_t position_urad;
    int16_t speed_mrads;
    uint16_t current_budget_ma;
} CyclicMitFeedbackFrame;

#endif /* PLATFORM_TYPES_H */
