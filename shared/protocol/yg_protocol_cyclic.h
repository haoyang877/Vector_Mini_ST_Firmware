#ifndef YG_PROTOCOL_CYCLIC_H
#define YG_PROTOCOL_CYCLIC_H

#include <stdbool.h>
#include <stdint.h>

/* 输出轴周期位置 v1；结构仅描述值，线路逐字段小端编码。 */
#define PROTOCOL_CYCLIC_CONTROL 200U
#define PROTOCOL_CYCLIC_SYNC 201U
#define PROTOCOL_CYCLIC_POINT 202U
#define PROTOCOL_CYCLIC_MIT_POINT 203U
#define PROTOCOL_CYCLIC_MIT_FEEDBACK 204U
#define PROTOCOL_FEATURE_CYCLIC_MIT (1UL << 30U)
#define PROTOCOL_FEATURE_CYCLIC_POSITION (1UL << 29U)
#define PROTOCOL_FEATURE_CYCLIC_MIT_TERMINAL (1UL << 31U)
#define PROTOCOL_CYCLIC_FLAG_MIT_TERMINAL (1U << 2U)
#define PROTOCOL_CYCLIC_DETAIL_WAIT_SETTLED 1U /**< ARM_ACTIVE 的 BUSY：原位置闭环仍在收敛。 */

enum
{
    PROTOCOL_CYCLIC_STATUS = 0U,
    PROTOCOL_CYCLIC_ARM_SHADOW = 1U,
    PROTOCOL_CYCLIC_ARM_ACTIVE = 2U,
    PROTOCOL_CYCLIC_DISARM = 3U,
    PROTOCOL_CYCLIC_ARM_MIT = 4U
};

/** @brief 输出轴绝对位置、速度及加速度；固定点分辨率为 10⁻⁶ SI。 */
typedef struct
{
    int32_t position_urad, speed_urad_s;
    union
    {
        int32_t acceleration_urad_s2;
        int32_t feedforward_unm;
    } dynamics;
} ProtocolCyclicAxis;

/** @brief 同一执行拍的三个参考；固定槽次序为 Roll、Pitch、Yaw。 */
typedef struct
{
    uint32_t session, execute_tick_ms;
    uint16_t sequence, settled_mask;
    bool mit; /**< Type203 使用第三个槽值传输前馈力矩。 */
    ProtocolCyclicAxis axes[3];
} ProtocolCyclicPoint;

/** @brief MIT 接管固定增益，所有值使用 10⁻⁶ SI 单位。 */
typedef struct
{
    uint32_t kp, kd, torque_per_amp, current_slew;
    uint32_t terminal_ki, terminal_limit;
    bool terminal;
} ProtocolMitGains;

/** @brief 本次会话统计；flags bit0 已同步，bit1 已执行，bit2 驱动负责 MIT 末端积分。 */
typedef struct
{
    uint8_t mode, flags;
    uint16_t last_sequence;
    uint32_t session, last_execute_tick_ms, received, applied, rejected, missing, max_late_us;
    int32_t captured_reference_output_urad; /**< ARM_ACTIVE 成功页末尾的原闭环参考。 */
    int32_t captured_iq_ma;                 /**< MIT 接管前电流，mA，符号按输出轴方向。 */
    uint16_t detail;                        /**< 200 应答的结果细节。 */
} ProtocolCyclicStatus;

#endif
