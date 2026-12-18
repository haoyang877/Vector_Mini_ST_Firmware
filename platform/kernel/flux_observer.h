#ifndef FLUX_OBSERVER_H
#define FLUX_OBSERVER_H

#include "board_spec.h"
#include "motor_model.h"
#include "platform_types.h"

#ifndef CFG_ENABLE_OBSERVER
#define CFG_ENABLE_OBSERVER 1
#endif

/*
 * 独立无感磁链观测器与 I/F 启停内核（Layer 2 纯物理计算，零 FOC 内部耦合、零 MCU 依赖）：
 * - Ortega 非线性磁链观测器 + prev_v[k-1]/i[k] 1 拍对齐；
 * - 严格跨零整周期直流偏置自归心 b_hat 与 2x2 协方差逆平方根白化 (cx, cy, W)；
 * - 无感模式 I/F 开环预对齐、匀加速升速与锁相无扰交接状态机。
 */

typedef struct
{
    float sum_px;
    float sum_py;
    float sum_px2;
    float sum_pxy;
    float sum_py2;
    uint32_t sample_cnt;
    int32_t start_turns;
    uint16_t valid_blocks;
    uint16_t settle_wait_ticks;
    float cx;
    float cy;
    float w_xx;
    float w_xy;
    float w_yy;
    float center_norm; /* |c|/R 残余偏心占比，用于判定内部偏置已收敛 */
    bool valid;
} FluxGeomState;

typedef struct
{
    float psi_alpha_wb;
    float psi_beta_wb;
    float bias_alpha_v;
    float bias_beta_v;
    float elec_rad;
    float corr_elec_rad;
    float corr_delta_rad;
    float elec_vel_rad_s;
    int32_t elec_turns;
    uint32_t epoch;
    FluxGeomState geom;
    bool valid;
    uint8_t geom_mode; /* ObserverGeomMode: 0=全自适应, 1=冻结偏置精锁几何, 2=全冻结 */
    /* 无感运行 I/F 启动辅助状态（与观测器同域归属，脱离 AxisRuntime） */
    bool open_loop;
    uint16_t align_ticks;
    float open_elec_rad;
    float open_elec_vel;
} FluxObserverState;

#if CFG_ENABLE_OBSERVER
void FluxObserver_Reset(FluxObserverState *obs,
                        float init_elec_rad,
                        float init_elec_vel_rad_s,
                        float flux_wb,
                        bool start_open_loop); /* [CTRL_ISR/FAST_ISR] */

void FluxObserver_StepFast(FluxObserverState *obs,
                           const MotorConfig *cfg,
                           float v_alpha_v,
                           float v_beta_v,
                           const BoardElectricalSample *elec,
                           float dt_s); /* [FAST_ISR] */

/* 推进无感模式 I/F 开环启动；完成锁相交接进入纯无感闭环当拍返回 true。 */
bool FluxObserver_StepOpenLoopStartup(FluxObserverState *obs,
                                      const MotorConfig *cfg,
                                      float dir_sign,
                                      float eff_limit_a,
                                      float outer_dt_s,
                                      float *out_d_ref,
                                      uint16_t *out_elec_angle_q15); /* [CTRL_ISR] */
#else
static inline void FluxObserver_Reset(FluxObserverState *obs,
                                      float init_elec_rad,
                                      float init_elec_vel_rad_s,
                                      float flux_wb,
                                      bool start_open_loop)
{
    (void)obs;
    (void)init_elec_rad;
    (void)init_elec_vel_rad_s;
    (void)flux_wb;
    (void)start_open_loop;
}

static inline void FluxObserver_StepFast(FluxObserverState *obs,
                                         const MotorConfig *cfg,
                                         float v_alpha_v,
                                         float v_beta_v,
                                         const BoardElectricalSample *elec,
                                         float dt_s)
{
    (void)obs;
    (void)cfg;
    (void)v_alpha_v;
    (void)v_beta_v;
    (void)elec;
    (void)dt_s;
}

static inline bool FluxObserver_StepOpenLoopStartup(FluxObserverState *obs,
                                                    const MotorConfig *cfg,
                                                    float dir_sign,
                                                    float eff_limit_a,
                                                    float outer_dt_s,
                                                    float *out_d_ref,
                                                    uint16_t *out_elec_angle_q15)
{
    (void)obs;
    (void)cfg;
    (void)dir_sign;
    (void)eff_limit_a;
    (void)outer_dt_s;
    if (out_d_ref != NULL)
    {
        *out_d_ref = 0.0f;
    }
    if (out_elec_angle_q15 != NULL)
    {
        *out_elec_angle_q15 = 0U;
    }
    return false;
}
#endif

#endif /* FLUX_OBSERVER_H */
