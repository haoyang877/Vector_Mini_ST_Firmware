#ifndef PLATFORM_TYPES_H
#define PLATFORM_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 平台编译期硬上限（静态内存分配，零堆分配） */
#ifndef PLAT_MAX_AXES
#define PLAT_MAX_AXES 2U
#endif

#define PLAT_PI 3.14159265358979323846f
#define PLAT_TWO_PI 6.28318530717958647692f
#define PLAT_Q15_TO_RAD (PLAT_TWO_PI / 65536.0f)
#define PLAT_RAD_TO_Q15 (65536.0f / PLAT_TWO_PI)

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
    CMD_OP_SET_TARGET,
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
            float speed_rad_s;  /* 广义速度：rad/s 或 m/s */
            float torque_ff_nm; /* 外部前馈出力（如上位机多连杆重力） */
        } speed;
        struct
        {
            float pos_rad;         /* 广义位置：rad 或 m */
            float max_speed_rad_s; /* 本次动作速度上限（<=0 则沿用全局限速） */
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
    float iq_a;
    float id_a;
    float torque_est_nm;   /* 广义输出估计出力（N·m 或 N） */
    float dist_effort_est; /* DOB 实时估计的外部等效扰动出力 */
    float vbus_v;
    float mosfet_temp_c;
    float motor_temp_c;
    uint16_t sensor_health;
    uint8_t commissioning_state;
    uint8_t commissioning_progress_pct;
} AxisTelemetry;

#endif /* PLATFORM_TYPES_H */
