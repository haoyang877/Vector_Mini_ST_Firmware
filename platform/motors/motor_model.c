#include "motor_model.h"

#include <math.h>
#include <stddef.h>

static PLAT_COLD_FUNC bool is_positive_finite(float value)
{
    return isfinite(value) && value > 0.0f;
}

PlatformStatus MotorModel_ResolveAndClamp(MotorConfig *cfg,
                                          float abs_max_board_current_a,
                                          float max_load_motor_current_a)
{
    if (cfg == NULL || !is_positive_finite(abs_max_board_current_a))
    {
        return PLAT_ERR_INVALID_ARG;
    }

    MotorElectrical *elec = &cfg->electrical;
    MotorThermal *th = &cfg->thermal;
    MotorTuning *tune = &cfg->tuning;
    ApplicationLimits *lim = &cfg->limits;

    if (elec->pole_pairs == 0U || !is_positive_finite(elec->rs_ohm) ||
        !is_positive_finite(elec->ld_h) || !is_positive_finite(elec->lq_h) ||
        !is_positive_finite(elec->flux_wb))
    {
        elec->identified_valid = false;
        return PLAT_ERR_OUT_OF_RANGE;
    }

    /* 统一力矩常数 Kt = 1.5 * pole_pairs * flux_wb（电机轴 N·m/A）及电感倒数预计算 */
    elec->torque_constant_nm_per_a = 1.5f * (float)elec->pole_pairs * elec->flux_wb;
    elec->inv_ld_h = 1.0f / elec->ld_h;
    elec->inv_lq_h = 1.0f / elec->lq_h;
    elec->identified_valid = true;

    /* 零极点对消自动整定电流环 PI（current_bandwidth_hz > 0 时生效） */
    if (isfinite(tune->current_bandwidth_hz) && tune->current_bandwidth_hz > 0.0f)
    {
        float omega_c_rad_s = PLAT_TWO_PI * tune->current_bandwidth_hz;
        tune->id_kp = elec->ld_h * omega_c_rad_s;
        tune->iq_kp = elec->lq_h * omega_c_rad_s;
        tune->id_ki = elec->rs_ohm * omega_c_rad_s;
        tune->iq_ki = elec->rs_ohm * omega_c_rad_s;
    }

    /* 三重硬件安全硬钳位：Board 功率板红线 × Motor 电机峰值 × Load 减速机/结构上限 */
    if (!is_positive_finite(th->peak_current_a) || th->peak_current_a > abs_max_board_current_a)
    {
        th->peak_current_a = abs_max_board_current_a;
    }
    if (!is_positive_finite(th->rated_current_a) || th->rated_current_a > th->peak_current_a)
    {
        th->rated_current_a = th->peak_current_a;
    }

    float effective_ceiling_a = th->peak_current_a;
    if (isfinite(max_load_motor_current_a) && max_load_motor_current_a > 0.0f &&
        max_load_motor_current_a < effective_ceiling_a)
    {
        effective_ceiling_a = max_load_motor_current_a;
    }
    if (!is_positive_finite(lim->current_limit_a) || lim->current_limit_a > effective_ceiling_a)
    {
        lim->current_limit_a = effective_ceiling_a;
    }
    if (!is_positive_finite(lim->calib_current_a))
    {
        lim->calib_current_a = fminf(2.0f, lim->current_limit_a);
    }
    else if (lim->calib_current_a > lim->current_limit_a)
    {
        lim->calib_current_a = lim->current_limit_a;
    }

    if (!is_positive_finite(th->thermal_tau_s))
    {
        th->thermal_tau_s = 20.0f;
    }

    if (lim->pos_limit_enabled &&
        (!isfinite(lim->pos_min) || !isfinite(lim->pos_max) || lim->pos_min >= lim->pos_max))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    return PLAT_OK;
}
