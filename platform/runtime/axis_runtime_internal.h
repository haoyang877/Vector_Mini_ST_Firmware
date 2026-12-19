#ifndef PLATFORM_RUNTIME_AXIS_RUNTIME_INTERNAL_H
#define PLATFORM_RUNTIME_AXIS_RUNTIME_INTERNAL_H

#include "axis_runtime.h"

/*
 * platform/runtime 内部共享契约：
 * - axis_fast_isr.c：20 kHz 硬实时快环域（独立编译 -O2 + ER_FAST/ER_CCM）；
 * - axis_runtime.c：4 kHz 控制外环与状态机域（-Oz 驻留 Flash）；
 * - axis_service.c：前台服务/初始化/参数落盘冷域（-Oz 驻留 Flash）；
 * - 禁止向 runtime 层外部暴露。
 */
void Axis_SyncSafetyAndFilters(AxisRuntime *axis);

FaultFreezeFrame Axis_BuildFreezeFrame(const AxisRuntime *axis,
                                       const BoardElectricalSample *elec,
                                       const AxisFeedback *fb,
                                       const FocStepOutput *foc_out,
                                       uint16_t hw_detail);

static inline uint16_t
Axis_RecordCycleStat(uint32_t elapsed, uint16_t *last, uint32_t *avg_q4, uint16_t *max_cyc)
{
    uint16_t cyc = (elapsed > 65535U) ? 65535U : (uint16_t)elapsed;
    *last = cyc;
    if (*avg_q4 == 0U)
    {
        *avg_q4 = (uint32_t)cyc << 4U;
    }
    else
    {
        *avg_q4 += (uint32_t)cyc - (*avg_q4 >> 4U);
    }
    if (cyc > *max_cyc)
    {
        *max_cyc = cyc;
    }
    return cyc;
}

#endif /* PLATFORM_RUNTIME_AXIS_RUNTIME_INTERNAL_H */
