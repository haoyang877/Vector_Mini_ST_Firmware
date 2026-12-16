#include "load_model.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool is_pos_finite(float v)
{
    return isfinite(v) && v > 0.0f;
}

static bool is_nonneg_finite(float v)
{
    return isfinite(v) && v >= 0.0f;
}

void LoadModel_InitDefault(LoadModel *load)
{
    if (load == NULL)
    {
        return;
    }
    memset(load, 0, sizeof(*load));
    load->transmission.motion_kind = LOAD_MOTION_ROTARY_RAD;
    load->transmission.trans_ratio_rad_per_unit = 1.0f;
    load->transmission.drive_efficiency = 1.0f;
    load->transmission.backdrive_efficiency = 1.0f;
    load->transmission.output_direction = 1;
    load->dynamics.friction_vel_smooth = 0.2f;
    load->notch[0].quality_factor = 4.0f;
    load->notch[1].quality_factor = 4.0f;
    load->iq_lpf.quality_factor = 0.70710678f;
    load->protection.collision_hold_ms = 20U;
    load->protection.stall_vel_thr = 0.05f;
    load->protection.stall_hold_ms = 200U;
}

PlatformStatus LoadModel_Validate(LoadModel *load)
{
    if (load == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    TransmissionSpec *tr = &load->transmission;
    LoadDynamics *dyn = &load->dynamics;
    LoadProtectionSpec *pr = &load->protection;

    if (!is_pos_finite(tr->trans_ratio_rad_per_unit) || !is_pos_finite(tr->drive_efficiency) ||
        tr->drive_efficiency > 1.0f || !is_pos_finite(tr->backdrive_efficiency) ||
        tr->backdrive_efficiency > 1.0f ||
        (tr->output_direction != 1 && tr->output_direction != -1) ||
        !is_nonneg_finite(tr->backlash_units))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }

    if (!is_nonneg_finite(dyn->inertia_eq) || !is_nonneg_finite(dyn->viscous_damping) ||
        !is_nonneg_finite(dyn->coulomb_friction) || !is_pos_finite(dyn->friction_vel_smooth) ||
        !isfinite(dyn->static_bias_effort) || !is_nonneg_finite(dyn->gravity_amp_effort) ||
        !isfinite(dyn->gravity_zero_phase))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }

    if (!is_nonneg_finite(pr->dob_bandwidth_hz) || !is_nonneg_finite(pr->dob_comp_gain) ||
        pr->dob_comp_gain > 0.95f || !is_nonneg_finite(pr->max_output_effort) ||
        !is_nonneg_finite(pr->collision_effort_thr) || !is_nonneg_finite(pr->stall_effort_thr) ||
        !is_nonneg_finite(pr->stall_vel_thr))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }

    return PLAT_OK;
}

float LoadModel_ComputeFeedforwardEffort(const LoadModel *load,
                                         float pos_out,
                                         float vel_ref,
                                         float acc_ref)
{
    if (load == NULL)
    {
        return 0.0f;
    }
    const LoadDynamics *d = &load->dynamics;
    float effort = d->static_bias_effort;
    effort += d->inertia_eq * acc_ref;
    effort += d->viscous_damping * vel_ref;

    /* 光滑有理库仑摩擦补偿：tau_c * v / (|v| + v_smooth)，零速光滑无高频抖振且不依赖 tanhf */
    if (d->coulomb_friction > 0.0f)
    {
        float smooth = d->friction_vel_smooth > 1e-4f ? d->friction_vel_smooth : 0.2f;
        effort += d->coulomb_friction * (vel_ref / (fabsf(vel_ref) + smooth));
    }

    /* 可选单自由度摆臂重力项（复用常驻快速三角函数，免引入 libm sinf） */
    if (d->gravity_amp_effort > 0.0f)
    {
        float s_g = 0.0f;
        float c_g = 1.0f;
        float ang = MathFast_Wrap2Pi(pos_out - d->gravity_zero_phase);
        MathFast_SinCosQ15((uint16_t)(ang * PLAT_RAD_TO_Q15), &s_g, &c_g);
        effort += d->gravity_amp_effort * s_g;
    }

    return effort;
}

float LoadModel_OutputEffortToMotorTorque(const LoadModel *load,
                                          float output_effort,
                                          float output_vel)
{
    if (load == NULL || load->transmission.trans_ratio_rad_per_unit <= 1e-6f)
    {
        return 0.0f;
    }
    const TransmissionSpec *tr = &load->transmission;
    float dir = (float)tr->output_direction;
    float g = tr->trans_ratio_rad_per_unit;

    /* 功率流向判定：出力与速度同向为电动正驱（除以 eta_drive），反向为发电反驱（乘以 eta_backdrive） */
    float motor_tau_nm;
    if (output_effort * output_vel >= 0.0f)
    {
        motor_tau_nm = (output_effort * dir) / (g * tr->drive_efficiency);
    }
    else
    {
        motor_tau_nm = (output_effort * dir * tr->backdrive_efficiency) / g;
    }
    return motor_tau_nm;
}

float LoadModel_MotorTorqueToOutputEffort(const LoadModel *load,
                                          float motor_torque_nm,
                                          float output_vel)
{
    if (load == NULL || load->transmission.trans_ratio_rad_per_unit <= 1e-6f)
    {
        return 0.0f;
    }
    const TransmissionSpec *tr = &load->transmission;
    float dir = (float)tr->output_direction;
    float g = tr->trans_ratio_rad_per_unit;
    float ideal_effort = motor_torque_nm * dir * g;

    if (ideal_effort * output_vel >= 0.0f)
    {
        return ideal_effort * tr->drive_efficiency;
    }
    return ideal_effort / tr->backdrive_efficiency;
}

float LoadModel_MaxMotorTorqueNm(const LoadModel *load)
{
    if (load == NULL || load->protection.max_output_effort <= 0.0f ||
        load->transmission.trans_ratio_rad_per_unit <= 1e-6f)
    {
        return INFINITY;
    }
    return load->protection.max_output_effort /
           (load->transmission.trans_ratio_rad_per_unit * load->transmission.drive_efficiency);
}
