#include "position_stream.h"
#include "yg_protocol_cyclic.h"
#include <math.h>

#define POSITION_STREAM_TRANSFER_ANGLE_RAD 0.0017453292519943296f /* 输出轴 0.1°，即 π/1800。 */
#define POSITION_STREAM_HANDBACK_ANGLE_RAD 0.017453292519943296f  /* 输出轴 1°，即 π/180。 */

enum
{
    SYNC_NORMAL_TICKS = 4,
    SYNC_RELOCK_TICKS = 12,
    SYNC_CONSISTENCY_TICKS = 2,
    SYNC_CONFIRM_MIN_MS = 25,
    SYNC_CONFIRM_MAX_MS = 100
};

bool PositionStream_CanTransfer(const PositionOtg *plan,
                                float expected_rad,
                                float error_rad,
                                float motor_speed_rad_s,
                                float ratio,
                                bool terminal_handback)
{
    /* 完成态的 OTG 参考速度、加速度均为零；实际轴允许有限静差，接管仍沿用同一参考。 */
    const float window_rad =
        terminal_handback ? POSITION_STREAM_HANDBACK_ANGLE_RAD : POSITION_STREAM_TRANSFER_ANGLE_RAD;
    return plan->finished && plan->target_rad == expected_rad &&
           fabsf(error_rad) <= window_rad * ratio && fabsf(motor_speed_rad_s) <= 0.010f * ratio;
}

void PositionStream_Tick(PositionStream *stream, uint32_t tick)
{
    if (!stream->mode || stream->braking)
    {
        return;
    }
    const bool mit = stream->mode == PROTOCOL_CYCLIC_ARM_MIT;
    if (mit)
    {
        stream->mit_tick_due = false;
    }
    if (mit && stream->applied != 0U &&
        (uint32_t)(tick - stream->previous.tick) >= 15U * POSITION_STREAM_TICKS_PER_MS)
    {
        ++stream->missing;
        stream->count = 0U;
        stream->braking = true;
        stream->disarming = true;
        return;
    }
    const uint32_t applied_before = stream->applied;
    while (stream->count != 0U)
    {
        const PositionStreamPoint *point = &stream->points[stream->head];
        int32_t late = (int32_t)(tick - point->tick);
        if (late < 0)
        {
            if (mit)
            {
                /* MIT 内部闭环直接按 1 kHz 与主控帧同频执行，不做 4× 亚毫秒插值。 */
                if (stream->applied != applied_before)
                {
                    stream->mit_tick_due = true;
                    stream->mit_last_ctrl_tick = tick;
                }
                else if (stream->applied != 0U && late <= -2 &&
                         (uint32_t)(tick - stream->mit_last_ctrl_tick) >=
                             POSITION_STREAM_TICKS_PER_MS)
                {
                    /* 队列中存在延后 >= 0.5 ms 的后续点（如中间丢帧）时，按 1 kHz 节拍外推。 */
                    uint32_t elapsed = tick - stream->previous.tick;
                    float dt = (float)(elapsed < 8U ? elapsed : 8U) * 0.00025f;
                    stream->reference.position_rad = stream->previous.reference.position_rad +
                                                     stream->previous.reference.speed_rad_s * dt;
                    stream->mit_tick_due = true;
                    stream->mit_last_ctrl_tick = tick;
                }
                return;
            }
            if (stream->applied != 0U)
            {
                float fraction = (float)(tick - stream->previous.tick) /
                                 (float)(point->tick - stream->previous.tick);
                const PositionOtgReference *left = &stream->previous.reference;
                const PositionOtgReference *right = &point->reference;
                stream->reference = (PositionOtgReference){
                    left->position_rad + fraction * (right->position_rad - left->position_rad),
                    left->speed_rad_s + fraction * (right->speed_rad_s - left->speed_rad_s),
                    left->acceleration_rad_s2 +
                        fraction * (right->acceleration_rad_s2 - left->acceleration_rad_s2)};
                stream->feedforward_nm =
                    stream->previous.feedforward_nm +
                    fraction * (point->feedforward_nm - stream->previous.feedforward_nm);
                stream->settled = stream->previous.settled && point->settled &&
                                  left->position_rad == right->position_rad;
            }
            return;
        }
        uint32_t late_us = (uint32_t)late * 250U;
        if (late_us > stream->max_late_us)
        {
            stream->max_late_us = late_us;
        }
        stream->reference = point->reference;
        stream->feedforward_nm = point->feedforward_nm;
        stream->settled = point->settled;
        stream->previous = *point;
        stream->head = (stream->head + 1U) % POSITION_STREAM_CAPACITY;
        --stream->count;
        ++stream->applied;
        stream->applied_ms = point->master_ms;
    }
    if (mit && stream->applied != applied_before)
    {
        stream->mit_tick_due = true;
        stream->mit_last_ctrl_tick = tick;
        return;
    }
    if (stream->applied != 0U && tick != stream->previous.tick)
    {
        if (mit)
        {
            if ((uint32_t)(tick - stream->mit_last_ctrl_tick) >= POSITION_STREAM_TICKS_PER_MS)
            {
                /* 最多外推 2 ms，之后等待新帧或本地看门狗，并按 1 kHz 持续刷新 MIT 闭环。 */
                uint32_t elapsed = tick - stream->previous.tick;
                float dt = (float)(elapsed < 8U ? elapsed : 8U) * 0.00025f;
                stream->reference.position_rad = stream->previous.reference.position_rad +
                                                 stream->previous.reference.speed_rad_s * dt;
                stream->mit_tick_due = true;
                stream->mit_last_ctrl_tick = tick;
            }
            return;
        }
        ++stream->missing;
        stream->braking = true;
    }
}

/* AT32 仅为协议前台入队选择紧凑实现。4 kHz 外环必须在此编译选项前生成。 */
#if defined(__CC_ARM) && defined(AT32F456CCU7)
#pragma push
#pragma Ospace
#endif
void PositionStream_Sync(PositionStream *stream, uint32_t master_ms, uint32_t tick)
{
    if (stream->synchronized)
    {
        int32_t interval = (int32_t)(master_ms - stream->sync_observed_ms);
        if (interval <= 0)
        {
            return;
        }
        uint32_t expected =
            stream->local_tick + (master_ms - stream->master_ms) * POSITION_STREAM_TICKS_PER_MS;
        int32_t error = (int32_t)(tick - expected);
        if (error < -SYNC_RELOCK_TICKS || error > SYNC_RELOCK_TICKS)
        {
            stream->sync_error_ticks = 0;
            ++stream->rejected;
            return;
        }
        int correction = (error > 0) - (error < 0);
        if (error < -SYNC_NORMAL_TICKS || error > SYNC_NORMAL_TICKS)
        {
            int32_t change = error - stream->sync_error_ticks;
            stream->sync_error_ticks = (int8_t)error;
            if (interval < SYNC_CONFIRM_MIN_MS || interval > SYNC_CONFIRM_MAX_MS ||
                change < -SYNC_CONSISTENCY_TICKS || change > SYNC_CONSISTENCY_TICKS)
            {
                /* 暂存一次中等偏差，等独立的下一次同步确认，单次接收延迟不改相位。 */
                stream->sync_observed_ms = master_ms;
                ++stream->rejected;
                return;
            }
            stream->sync_error_ticks -= (int8_t)correction;
        }
        else
        {
            stream->sync_error_ticks = 0;
        }
        /* 重锁仍只移动未来参考的映射一拍，已排队的执行拍号不变。 */
        tick = expected + (uint32_t)correction;
    }
    stream->sync_observed_ms = master_ms;
    stream->master_ms = master_ms;
    stream->local_tick = tick;
    stream->synchronized = true;
}

bool PositionStream_Push(PositionStream *stream,
                         PositionOtgReference reference,
                         uint32_t master_ms,
                         uint32_t tick,
                         uint16_t sequence,
                         bool settled,
                         float feedforward_nm)
{
    uint16_t step = (uint16_t)(sequence - stream->sequence);
    uint32_t time_step = master_ms - stream->last_ms;
    uint32_t due =
        stream->local_tick + (master_ms - stream->master_ms) * POSITION_STREAM_TICKS_PER_MS;
    int32_t ahead = (int32_t)(due - tick);
    uint32_t max_step = stream->mode == PROTOCOL_CYCLIC_ARM_MIT ? 15U : 3U;
    unsigned tail =
        (stream->head + stream->count + POSITION_STREAM_CAPACITY - 1U) % POSITION_STREAM_CAPACITY;
    uint32_t last_due = stream->count != 0U ? stream->points[tail].tick : stream->previous.tick;
    if (!stream->mode || !stream->synchronized || stream->braking ||
        stream->count == POSITION_STREAM_CAPACITY || ahead <= 0 ||
        ahead > (int32_t)(POSITION_STREAM_CAPACITY * POSITION_STREAM_TICKS_PER_MS) ||
        (int32_t)(master_ms - stream->master_ms) < 0 || master_ms - stream->master_ms > 2000U ||
        (stream->received != 0U &&
         (step == 0U || step > max_step || time_step != step || (int32_t)(due - last_due) <= 0)) ||
        !isfinite(reference.position_rad) || !isfinite(reference.speed_rad_s) ||
        !isfinite(reference.acceleration_rad_s2) || !isfinite(feedforward_nm) ||
        (settled && (reference.speed_rad_s != 0.0f || reference.acceleration_rad_s2 != 0.0f)))
    {
        ++stream->rejected;
        return false;
    }
    uint8_t index = (stream->head + stream->count) % POSITION_STREAM_CAPACITY;
    stream->points[index] =
        (PositionStreamPoint){reference, due, master_ms, settled, feedforward_nm};
    if (stream->received != 0U)
    {
        stream->missing += step - 1U;
    }
    ++stream->received;
    ++stream->count;
    stream->sequence = sequence;
    stream->last_ms = master_ms;
    return true;
}

#if defined(__CC_ARM) && defined(AT32F456CCU7)
#pragma pop
#endif
