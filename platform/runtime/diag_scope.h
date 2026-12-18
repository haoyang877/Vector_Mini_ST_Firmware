#ifndef DIAG_SCOPE_H
#define DIAG_SCOPE_H

#include "commissioning_port.h"
#include "platform_types.h"
#include "sensor_port.h"

/*
 * [Layer 3 / 运行时子模块] 零额外缓冲区片上高速录波与故障前触发黑匣子：
 * - 复用 ServiceScratch.scope_ws（与标定严格互斥）；
 * - 上电默认武装 SCOPE_TRIG_ON_FAULT，任意硬/慢故障自动冻结故障前 32 ms 波形；
 * - 独立于 AxisRuntime 主控制环，避免诊断逻辑侵蚀实时控制主路径。
 */

typedef struct
{
    volatile uint8_t state;
    uint8_t trig_mode;
    uint8_t ring_wrapped;
    uint16_t decim;
    uint16_t decim_cnt;
    uint16_t target_count;
    volatile uint16_t write_idx;
    int16_t trig_ma;
    float pos_anchor_rad;
} DiagScopeState;

struct AxisRuntime;

void DiagScope_InitFaultBlackbox(DiagScopeState *sc, uint8_t outer_divider); /* [INIT] */

static inline void DiagScope_Disarm(DiagScopeState *sc)
{
    sc->state = SCOPE_STATE_IDLE;
}

void DiagScope_Step(struct AxisRuntime *axis,
                    float iq_ref_a,
                    float id_a,
                    float iq_a,
                    float iq_cog_ff_a,
                    const AxisFeedback *fb); /* [COLD / FAST or CTRL ISR] */

#endif /* DIAG_SCOPE_H */
