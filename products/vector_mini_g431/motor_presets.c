#include "motor_presets.h"

#include <stddef.h>

/* Vector Mini ST (STM32G431) 默认直驱预设，CAN-FD 默认 500K/2M 对齐现役 G431 Loader */
#define MINI_HT8115_POLE_PAIRS 21U
#define MINI_HT8115_RS_OHM (3.81f * 0.5f)
#define MINI_HT8115_LS_H (0.00327f * 0.5f)
#define MINI_HT8115_FLUX_WB 0.0175025f
#define MINI_HT8115_KT_NM_PER_A (1.5f * (float)MINI_HT8115_POLE_PAIRS * MINI_HT8115_FLUX_WB)

bool VectorMiniG431_ApplyPreset(uint32_t preset_id, UserParamRam *ram)
{
    if (ram == NULL)
    {
        return false;
    }

    /* 统一对齐现役 STM32G431 Bootloader 与桌面工具默认 500K/2M 位时序 */
    ram->can_nominal_bps = 500000U;
    ram->can_data_bps = 2000000U;
    ram->sensor_fusion_mode = (uint32_t)FUSION_MODE_SINGLE_ROTOR;
    ram->load_motion_kind = (uint32_t)LOAD_MOTION_ROTARY_RAD;
    ram->load_trans_ratio = 1.0f;
    ram->load_drive_efficiency = 1.0f;
    ram->load_backdrive_efficiency = 1.0f;
    ram->load_output_direction = 1;

    switch (preset_id)
    {
    case 0U: /* 默认紧凑型直驱电机 */
        ram->can_node_id = 1U;
        ram->current_limit_a = 7.0f;
        ram->rated_current_a = 5.0f;
        ram->peak_current_a = 12.0f;
        ram->speed_pll_hz = 400.0f;
        ram->current_bandwidth_hz = 1000.0f;
        return true;

    case 1U: /* HT8115-4 直驱关节/轮毂 */
        ram->can_node_id = 1U;
        ram->motor_pole_pairs = MINI_HT8115_POLE_PAIRS;
        ram->motor_rs_ohm = MINI_HT8115_RS_OHM;
        ram->motor_ld_h = MINI_HT8115_LS_H;
        ram->motor_lq_h = MINI_HT8115_LS_H;
        ram->motor_flux_wb = MINI_HT8115_FLUX_WB;
        ram->speed_pll_hz = 600.0f;
        ram->current_bandwidth_hz = 1200.0f;
        ram->current_limit_a = 7.0f;
        ram->rated_current_a = 5.0f;
        ram->peak_current_a = 12.0f;
        /* STM32G431 + HT8115-4 实机 ID_LOAD 标定空载直驱动力学基线 */
        ram->load_inertia_eq = 0.000485f;
        ram->load_viscous_damping = 0.0001f;
        ram->load_coulomb_friction = 0.031f;
        ram->speed_kp = 0.05f * MINI_HT8115_KT_NM_PER_A;
        ram->speed_ki = 0.50f * MINI_HT8115_KT_NM_PER_A;
        ram->pos_kp = 10.0f;
        ram->pos_kd = 0.8f;
        ram->max_speed = 5.0f * PLAT_TWO_PI;
        ram->max_accel = 20.0f;
        ram->pos_limit_enabled = 0U;
        return true;

    default:
        return false;
    }
}
