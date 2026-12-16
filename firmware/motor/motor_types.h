#ifndef MOTOR_TYPES_H
#define MOTOR_TYPES_H

#include <stdbool.h>

/* 仅 AT32 轮驱加载版试验。编译时指定 0 可完全移除增量支路。 */
#ifndef WHEEL_DOB_PERCENT
#if defined(AT32F456CCU7) && defined(YG_APP_LOADER_IMAGE)
#define WHEEL_DOB_PERCENT 50
#else
#define WHEEL_DOB_PERCENT 0
#endif
#endif
#if WHEEL_DOB_PERCENT < 0 || WHEEL_DOB_PERCENT > 50
#error "Wheel DOB experimental range: 0..50 percent"
#endif
#include <stdint.h>

#include "motor_control_mode.h"
#include "../../shared/protocol/motor_fault_codes.h"

/** @brief 单轴易失运行状态；不包含配置或配置指针，目标、故障和测量永不持久化。 */
typedef struct
{
    MotorControlMode control_mode;
    /* 仅状态机发布/清除的上位机位置会话权限；外环只读，不属于配置或持久记录。 */
    bool host_position_unlimited;
    /* 原子首因锁存字；单码与通信同值，不属于持久化结构。 */
    volatile MotorFaultCode fault_code;
    bool uses_sensorless_feedback;

    float id_target_a, iq_target_a, vq_target_v;
    bool uses_speed_ramp;
    float speed_target_rad_s, speed_ramped_rad_s;
#if WHEEL_DOB_PERCENT
    float wheel_raw_a;   /* 快环发布，外环沿用带拍号的整轴快照。 */
    float wheel_delta_a; /* 只有外环工作副本使用，不回写快环。 */
    float plan_accel_rad_s2;
#endif
    bool position_target_reached;
    float position_target_rad, position_reference_rad;
    float position_velocity_filtered_rad_s;
    uint32_t roll_phase_overlimit_ticks; /* 快环独占，退出运行时清零。 */
    /* 模式 3 规划轨迹速度；遥测无效窗口为 NaN。 */
    float position_trajectory_speed_rad_s, position_trajectory_acceleration_rad_s2;

    /* 正式开环模式的易失参考；停止/启动清零，频率为电角Hz，相位为下一拍rad。 */
    float vd_target_v, open_loop_frequency_hz, open_loop_angle_rad;

} MotorControlState;

/* 功能只报告事实，下一任务和功率许可由 APP 所有者决定；无全局模式字段。 */
typedef enum
{
    MOTOR_TASK_RUNNING = 0,
    MOTOR_TASK_PREPARED,       /* 零矢量已准备，申请所有者复核输出许可 */
    MOTOR_TASK_COMPLETED,      /* 算法完成，不表示参数已持久化 */
    MOTOR_TASK_FINALIZE,       /* 采集结束，等待关相后前台计算 */
    MOTOR_TASK_STOP_REQUESTED, /* 控制保护要求关断输出 */
    MOTOR_TASK_FAILED
} MotorTaskState;

typedef struct
{
    MotorTaskState result;
    MotorFaultCode error; /* 仅 FAILED 有效 */
} MotorTaskResult;

#endif
