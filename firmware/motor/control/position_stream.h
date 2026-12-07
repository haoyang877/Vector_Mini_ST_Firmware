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
} PositionStreamPoint;

typedef struct
{
    PositionStreamPoint points[POSITION_STREAM_CAPACITY], previous;
    PositionOtgReference reference;
    uint32_t session, epoch, master_ms, local_tick, last_ms, applied_ms;
    uint32_t received, applied, rejected, missing, max_late_us;
    uint16_t sequence;
    uint8_t mode, head, count;
    bool synchronized, braking, brake_started, settled, disarming;
    float scale, motor_origin_rad;
    int32_t captured_output_urad;
} PositionStream;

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
 * @return 参考通过序号及时限校验并进入队列时返回 true。
 */
bool PositionStream_Push(PositionStream *stream,
                         PositionOtgReference reference,
                         uint32_t master_ms,
                         uint32_t tick,
                         uint16_t sequence,
                         bool settled);
/**
 * @brief 每个外环拍执行，缺样后从最后合法参考制动。
 * @param stream 当前轴独占的周期参考，影子模式仅记录统计。
 * @param tick 当前 4 kHz 外环拍号，允许模回绕。
 */
void PositionStream_Tick(PositionStream *stream, uint32_t tick);

#endif
