#ifndef POSITION_STREAM_H
#define POSITION_STREAM_H

#include "position_otg.h"
#include <stdint.h>

/** @brief 1 ms 主控时标映射到本轴 250 us 执行拍。队列由外环和屏蔽外环的前台互斥访问。 */
enum
{
    POSITION_STREAM_CAPACITY = 8U,
    POSITION_STREAM_TICKS_PER_MS = 4U
};
typedef struct
{
    PositionOtgReference reference;
    uint32_t tick, master_ms;
    bool settled;
    float feedforward_nm;
} PositionStreamPoint;

/** @brief 同一执行拍的反馈，外环写入，前台按槽发出。 */
typedef struct
{
    uint32_t tick, master_ms;
    float position_rad, speed_rad_s;
} PositionStreamFeedback;

typedef struct
{
    PositionStreamPoint points[POSITION_STREAM_CAPACITY], previous;
    PositionOtgReference reference;
    uint32_t session, epoch, master_ms, local_tick, last_ms, applied_ms;
    uint32_t received, applied, rejected, missing, max_late_us;
    uint16_t sequence;
    uint8_t mode, head, count;
    bool synchronized, braking, brake_started, settled, disarming;
    int8_t sync_error_ticks;
    float scale, motor_origin_rad;
    int32_t captured_output_urad;
    uint32_t sync_observed_ms;
    float feedforward_nm, kp_a_rad, kd_a_rad_s, iq_per_nm, slew_a_per_tick, measured_output_rad;
    bool terminal_integral;                         /**< 由 MIT 接管协商固定，旧式接管为假。 */
    bool terminal_handback;                         /**< 活动末端积分会话由显式 DISARM 启动交还。 */
    bool mit_tick_due;                              /**< 本外环拍应执行一次 1 kHz MIT 闭环计算。 */
    uint32_t mit_last_ctrl_tick;                    /**< 上一次触发 1 kHz MIT 闭环的外环拍号。 */
    float ki_a_rad_s, integral_limit_a, integral_a; /**< 电机坐标中的末端积分配置和当前输出。 */
    int32_t captured_iq_ma;
    PositionStreamFeedback feedback[2];
    uint8_t feedback_head, feedback_count;
} PositionStream;

/**
 * @brief 检查已停住的轨迹能否将原参考交给另一位置闭环。
 * @param plan 当前实际执行的原规划或本地刹停规划。
 * @param expected_rad 应与已完成规划一致的电机轴终点。
 * @param error_rad 闭环参考与实测电机轴角度之差。
 * @param motor_speed_rad_s 实测电机轴速度，普通交接使用原闭环滤波量。
 * @param ratio 转子每转动多少弧度对应输出轴转动一弧度，取正值。
 * @param terminal_handback 由显式 DISARM 启动的末端积分交还，比较未滤波实测速度。
 * @return 规划结束、终点一致、输出速度绝对值 ≤10 mrad/s 且输出误差在窗口内时为真。
 *         普通窗口为 0.1°，显式末端积分交还窗口为 1°。
 */
bool PositionStream_CanTransfer(const PositionOtg *plan,
                                float expected_rad,
                                float error_rad,
                                float motor_speed_rad_s,
                                float ratio,
                                bool terminal_handback);

/**
 * @brief 设置或校正时基锚点，异常同步保留原映射。
 * @param stream 当前已授权的周期参考会话。
 * @param master_ms 主控发送同步事件时的单调毫秒时间。
 * @param tick 本轴接收事件时的外环拍号，每拍 250 us。
 */
void PositionStream_Sync(PositionStream *stream, uint32_t master_ms, uint32_t tick);
/**
 * @brief 发布未来八毫秒内的完整参考。失败时保留最后的合法参考。
 * @param stream 已完成同步的轴会话，调用方屏蔽外环执行。
 * @param reference 已转入本轴控制坐标的位置、速度和加速度。
 * @param master_ms 主控计划执行的毫秒时刻，允许模回绕。
 * @param tick 当前接收拍号，用于拒绝迟到样本。
 * @param sequence 周期点序号，与执行时间步长共同验证。
 * @param settled 为真时参考须已停稳且结束整形。
 * @param feedforward_nm MIT 输出轴前馈力矩，普通位置模式为零。
 * @return 参考通过序号及时限校验并进入队列时返回 true。
 */
bool PositionStream_Push(PositionStream *stream,
                         PositionOtgReference reference,
                         uint32_t master_ms,
                         uint32_t tick,
                         uint16_t sequence,
                         bool settled,
                         float feedforward_nm);
/**
 * @brief 每个外环拍执行，缺样后从最后合法参考制动。
 * @param stream 当前轴独占的周期参考，影子模式仅记录统计。
 * @param tick 当前 4 kHz 外环拍号，允许模回绕。
 */
void PositionStream_Tick(PositionStream *stream, uint32_t tick);

#endif
