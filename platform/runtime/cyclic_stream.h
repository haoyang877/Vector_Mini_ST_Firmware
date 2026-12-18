#ifndef CYCLIC_STREAM_H
#define CYCLIC_STREAM_H

#include "cyclic_mit_ctrl.h"
#include "motion_ctrl.h"
#include "platform_types.h"

/*
 * [Layer 3 / 运行时子模块] 4 kHz 周期同步点队列与 MIT/Cascade 实时流执行器：
 * - 仅在产品声明 CFG_ENABLE_CYCLIC_STREAM=1 时编译 cyclic_stream.c 并占用 RAM；
 * - 未启用时由本头文件提供零字节 static inline 空桩，保持 axis_runtime.c 零条件编译污染。
 */

#ifndef CFG_ENABLE_CYCLIC_STREAM
#define CFG_ENABLE_CYCLIC_STREAM 0
#endif

#define CYCLIC_STREAM_CAPACITY 8U
#define CYCLIC_STREAM_TICKS_PER_MS 4U

typedef struct
{
    float pos_rad;
    float vel_rad_s;
    float acc_rad_s2;
    float ff_nm;
    uint32_t tick;
    uint32_t master_ms;
    bool settled;
} CyclicStreamPoint;

typedef struct
{
    uint32_t tick;
    uint32_t master_ms;
    float pos_rad;
    float vel_rad_s;
} CyclicFeedbackSnap;

typedef struct
{
    CyclicStreamPoint points[CYCLIC_STREAM_CAPACITY];
    CyclicStreamPoint previous;
    CyclicMitCtrl mit;
    float vel_lpf_alpha;
    float ref_acc_rad_s2;
    uint32_t session;
    uint32_t epoch;
    uint32_t master_ms;
    uint32_t local_tick;
    uint32_t last_ms;
    uint32_t applied_ms;
    uint32_t sync_observed_ms;
    uint32_t received;
    uint32_t applied;
    uint32_t rejected;
    uint32_t missing;
    uint32_t max_late_us;
    uint16_t sequence;
    uint8_t mode;
    uint8_t head;
    uint8_t count;
    uint8_t period_ms;
    bool synchronized;
    bool braking;
    bool brake_started;
    bool disarming;
    bool terminal_handback;
    int8_t sync_error_ticks;
    float origin_out_rad;
    int32_t captured_output_urad;
    int32_t captured_iq_ma;
    CyclicFeedbackSnap feedback[2];
    uint8_t feedback_head;
    uint8_t feedback_count;
} CyclicStreamState;

struct AxisRuntime;

#if CFG_ENABLE_CYCLIC_STREAM
void CyclicStream_Init(struct AxisRuntime *axis);                                       /* [INIT] */
void CyclicStream_UpdateVelLpf(struct AxisRuntime *axis, float joint_vel_rad_s);    /* [CTRL_ISR] */
void CyclicStream_StepOuter(struct AxisRuntime *axis, const AxisFeedback *fb);      /* [CTRL_ISR] */
bool CyclicStream_TryStepRun(struct AxisRuntime *axis,
                             const AxisFeedback *fb,
                             float dob_comp_effort,
                             float eff_limit_a,
                             float *out_iq_ref_a); /* [CTRL_ISR] */

CyclicCtrlResult Axis_CyclicControl(struct AxisRuntime *axis,
                                    uint8_t operation,
                                    uint32_t session,
                                    const CyclicMitGains *gains,
                                    CyclicStatusSnap *out_status); /* [SERVICE] */
void Axis_CyclicSync(struct AxisRuntime *axis, uint32_t session, uint32_t master_ms); /* [SERVICE] */
void Axis_CyclicPoint(struct AxisRuntime *axis, const CyclicBroadcastPoint *point);   /* [SERVICE] */
bool Axis_CyclicPopFeedback(struct AxisRuntime *axis,
                            CyclicMitFeedbackFrame *out_fb); /* [SERVICE] */
#else
static inline void CyclicStream_Init(struct AxisRuntime *axis)
{
    (void)axis;
}

static inline void CyclicStream_UpdateVelLpf(struct AxisRuntime *axis, float joint_vel_rad_s)
{
    (void)axis;
    (void)joint_vel_rad_s;
}

static inline void CyclicStream_StepOuter(struct AxisRuntime *axis, const AxisFeedback *fb)
{
    (void)axis;
    (void)fb;
}

static inline bool CyclicStream_TryStepRun(struct AxisRuntime *axis,
                                         const AxisFeedback *fb,
                                         float dob_comp_effort,
                                         float eff_limit_a,
                                         float *out_iq_ref_a)
{
    (void)axis;
    (void)fb;
    (void)dob_comp_effort;
    (void)eff_limit_a;
    (void)out_iq_ref_a;
    return false;
}
#endif

#endif /* CYCLIC_STREAM_H */
