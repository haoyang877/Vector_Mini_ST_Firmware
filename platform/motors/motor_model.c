#include "motor_model.h"

#include <math.h>
#include <stddef.h>

static bool is_positive_finite(float value)
{
    return isfinite(value) && value > 0.0f;
}

PlatformStatus MotorModel_ResolveAndClamp(MotorConfig *cfg, float abs_max_board_current_a)
{
    if (cfg == NULL || !is_positive_finite(abs_max_board_current_a))
    {
        return PLAT_ERR_INVALID_ARG;
    }

    MotorElectrical *elec = &cfg->electrical;
    MotorMechanics *mech = &cfg->mechanics;
    MotorTuning *tune = &cfg->tuning;
    ApplicationLimits *lim = &cfg->limits;

    if (elec->pole_pairs == 0U || !is_positive_finite(elec->rs_ohm) ||
        !is_positive_finite(elec->ld_h) || !is_positive_finite(elec->lq_h) ||
        !is_positive_finite(elec->flux_wb) || !is_positive_finite(mech->gear_ratio) ||
        (mech->output_direction != 1 && mech->output_direction != -1))
    {
        elec->identified_valid = false;
        return PLAT_ERR_OUT_OF_RANGE;
    }

    /* 统一力矩常数 Kt = 1.5 * pole_pairs * flux_wb（电机轴 N·m/A） */
    elec->torque_constant_nm_per_a = 1.5f * (float)elec->pole_pairs * elec->flux_wb;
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

    /* 硬件安全硬钳位：任何电机/用户电流参数不得突破功率板天花板 */
    if (!is_positive_finite(mech->peak_current_a) || mech->peak_current_a > abs_max_board_current_a)
    {
        mech->peak_current_a = abs_max_board_current_a;
    }
    if (!is_positive_finite(mech->rated_current_a) || mech->rated_current_a > mech->peak_current_a)
    {
        mech->rated_current_a = mech->peak_current_a;
    }
    if (!is_positive_finite(lim->current_limit_a) || lim->current_limit_a > mech->peak_current_a)
    {
        lim->current_limit_a = mech->peak_current_a;
    }
    if (!is_positive_finite(mech->thermal_tau_s))
    {
        mech->thermal_tau_s = 20.0f;
    }

    if (lim->pos_limit_enabled && (!isfinite(lim->pos_min_rad) || !isfinite(lim->pos_max_rad) ||
                                   lim->pos_min_rad >= lim->pos_max_rad))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    return PLAT_OK;
}
