#include "load_model.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void LoadDob_Reset(LoadDobState *dob, float current_vel)
{
    if (dob == NULL)
    {
        return;
    }
    memset(dob, 0, sizeof(*dob));
    dob->vel_hat = isfinite(current_vel) ? current_vel : 0.0f;
    dob->initialized = true;
}

uint32_t LoadDob_Step(LoadDobState *dob,
                      const LoadModel *load,
                      float measured_vel,
                      float applied_output_effort,
                      float expected_model_effort,
                      float eso_dist_effort,
                      float dt_s,
                      float *out_comp_effort)
{
    uint32_t tripped = FAULT_BIT_NONE;
    if (out_comp_effort != NULL)
    {
        *out_comp_effort = 0.0f;
    }
    if (dob == NULL || load == NULL || !(dt_s > 0.0f) || !isfinite(measured_vel) ||
        !isfinite(applied_output_effort))
    {
        return tripped;
    }

    const LoadProtectionSpec *pr = &load->protection;
    float j_eq = load->dynamics.inertia_eq;

    /* 1. 扰动观测器：优先使用显式 4 kHz Luenberger DOB；未开 DOB 时自动复用 20 kHz ESO 扰动构成零开销 LADRC */
    bool dob_active = false;
    if (pr->dob_bandwidth_hz > 1.0f && j_eq > 1e-7f)
    {
        if (!dob->initialized)
        {
            LoadDob_Reset(dob, measured_vel);
        }
        float max_bw_hz = 0.15f / dt_s;
        float bw_hz = fminf(pr->dob_bandwidth_hz, max_bw_hz);
        float wo = PLAT_TWO_PI * bw_hz;

        float vel_err = measured_vel - dob->vel_hat;
        float v_dot =
            ((applied_output_effort - dob->dist_effort_hat) / j_eq) + (2.0f * wo * vel_err);
        float d_dot = -j_eq * wo * wo * vel_err;

        dob->vel_hat += v_dot * dt_s;
        dob->dist_effort_hat += d_dot * dt_s;
        dob_active = true;
    }
    else if (isfinite(eso_dist_effort) && (pr->dob_comp_gain > 0.0f || pr->collision_effort_thr > 0.0f))
    {
        dob->dist_effort_hat = eso_dist_effort;
        dob_active = true;
    }

    if (dob_active)
    {
        float d_cap = pr->max_output_effort > 0.0f ? pr->max_output_effort : 500.0f;
        dob->dist_effort_hat = MathFast_Clamp(dob->dist_effort_hat, -d_cap, d_cap);

        float residual = dob->dist_effort_hat - expected_model_effort;
        if (out_comp_effort != NULL && pr->dob_comp_gain > 0.0f)
        {
            *out_comp_effort = residual * MathFast_Clamp(pr->dob_comp_gain, 0.0f, 0.95f);
        }

        /* 2. 无力传感器外部碰撞检测：总观测扰动减去已知摩擦/静态偏置模型后的异常外力残差 */
        if (pr->collision_effort_thr > 0.0f)
        {
            float unexpected_effort = fabsf(residual);
            if (unexpected_effort >= pr->collision_effort_thr)
            {
                dob->collision_timer_s += dt_s;
                float hold_s = (float)pr->collision_hold_ms * 0.001f;
                if (dob->collision_timer_s >= hold_s)
                {
                    tripped |= FAULT_BIT_LOAD_COLLISION;
                }
            }
            else
            {
                dob->collision_timer_s = fmaxf(0.0f, dob->collision_timer_s - 2.0f * dt_s);
            }
        }
    }

    /* 3. 负载侧堵转保护：大出力且输出端持续低速/零速（独立于 DOB，不配惯量也可用） */
    if (pr->stall_effort_thr > 0.0f)
    {
        if (fabsf(applied_output_effort) >= pr->stall_effort_thr &&
            fabsf(measured_vel) <= pr->stall_vel_thr)
        {
            dob->stall_timer_s += dt_s;
            float hold_s = (float)pr->stall_hold_ms * 0.001f;
            if (dob->stall_timer_s >= hold_s)
            {
                tripped |= FAULT_BIT_LOAD_STALL;
            }
        }
        else
        {
            dob->stall_timer_s = fmaxf(0.0f, dob->stall_timer_s - 2.0f * dt_s);
        }
    }

    return tripped;
}
