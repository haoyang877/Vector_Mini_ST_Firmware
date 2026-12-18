#include "joint_presets.h"

#include <stddef.h>

/* 现役机器人 6 关节共用两种电机本体模型（HT8115-4 直驱 / YQ-5708 40:1 减速） */
#define HT8115_POLE_PAIRS 21U
#define HT8115_RS_OHM (3.81f * 0.5f)
#define HT8115_LS_H (0.00327f * 0.5f)
#define HT8115_FLUX_WB 0.0175025f
#define HT8115_KT_NM_PER_A (1.5f * (float)HT8115_POLE_PAIRS * HT8115_FLUX_WB)

#define YQ5708_POLE_PAIRS 14U
#define YQ5708_RS_OHM (1.1f * 0.5f)
#define YQ5708_LS_H (0.000285f * 0.5f)
#define YQ5708_KT_NM_PER_A 0.0801f
#define YQ5708_FLUX_WB (YQ5708_KT_NM_PER_A / (1.5f * (float)YQ5708_POLE_PAIRS))
#define YQ5708_GEAR_RATIO 40.0f

static void apply_ht8115_common(UserParamRam *ram)
{
    ram->motor_pole_pairs = HT8115_POLE_PAIRS;
    ram->motor_rs_ohm = HT8115_RS_OHM;
    ram->motor_ld_h = HT8115_LS_H;
    ram->motor_lq_h = HT8115_LS_H;
    ram->motor_flux_wb = HT8115_FLUX_WB;
    ram->speed_pll_hz = 600.0f;
    ram->current_bandwidth_hz = 1500.0f;
    ram->observer_gamma = 800000.0f;

    ram->current_limit_a = 7.0f;
    ram->calib_current_a = 3.0f;
    ram->rated_current_a = 5.0f;
    ram->peak_current_a = 15.0f;
    ram->motor_temp_warn_c = 80.0f;
    ram->motor_temp_fault_c = 85.0f;

    ram->load_motion_kind = (uint32_t)LOAD_MOTION_ROTARY_RAD;
    ram->load_trans_ratio = 1.0f;
    ram->load_drive_efficiency = 1.0f;
    ram->load_backdrive_efficiency = 1.0f;
    ram->load_output_direction = 1;
}

static void apply_yq5708_common(UserParamRam *ram)
{
    ram->motor_pole_pairs = YQ5708_POLE_PAIRS;
    ram->motor_rs_ohm = YQ5708_RS_OHM;
    ram->motor_ld_h = YQ5708_LS_H;
    ram->motor_lq_h = YQ5708_LS_H;
    ram->motor_flux_wb = YQ5708_FLUX_WB;
    ram->speed_pll_hz = 600.0f;
    /* 启用 20 kHz 后向欧拉零极点对消自动整定：实测 YQ-5708 电流环 -3 dB 带宽 1.07~1.20 kHz，超调 <4% */
    ram->current_bandwidth_hz = 1800.0f;
    ram->observer_gamma = 800000.0f;

    ram->current_limit_a = 7.0f;
    ram->calib_current_a = 2.0f;
    ram->rated_current_a = 3.5f;
    ram->peak_current_a = 10.5f;
    ram->motor_temp_warn_c = 80.0f;
    ram->motor_temp_fault_c = 85.0f;

    /* 40:1 减速关节：外环统一工作在关节输出轴空间 (rad, rad/s, N·m) */
    ram->load_motion_kind = (uint32_t)LOAD_MOTION_ROTARY_RAD;
    ram->load_trans_ratio = YQ5708_GEAR_RATIO;
    ram->load_drive_efficiency = 0.90f;
    ram->load_backdrive_efficiency = 0.85f;
    ram->load_output_direction = 1;
    /* 3 次实机 ID_LOAD 标定的 YQ-5708 40:1 空载关节动力学基线（带外部负载时由 ID_LOAD 覆盖） */
    ram->load_inertia_eq = 0.018f;
    ram->load_viscous_damping = 0.30f;
    ram->load_coulomb_friction = 0.25f;

    /* 将原电机轴归一化速度环增益折算到输出轴 N·m/(rad/s)：K_out = K_norm * Kt * G^2 * I_lim */
    const float scale =
        YQ5708_KT_NM_PER_A * YQ5708_GEAR_RATIO * YQ5708_GEAR_RATIO * ram->current_limit_a;
    ram->speed_kp = 0.048f * scale;
    ram->speed_ki = 0.50f * scale;
    ram->pos_kp = 2.0f;
    ram->pos_kd = 0.0f;
    ram->max_speed = PLAT_TWO_PI;
    ram->max_accel = PLAT_TWO_PI / 3.0f;
    ram->max_jerk = 20.0f;
    ram->sensor_fusion_mode = (uint32_t)FUSION_MODE_DUAL_MULTITURN;
}

bool YgRobotV1_ApplyJointPreset(uint32_t preset_id, UserParamRam *ram)
{
    if (ram == NULL)
    {
        return false;
    }

    switch (preset_id)
    {
    case 3U: /* 0x03 左轮直驱 */
    case 4U: /* 0x04 右轮直驱 */
        apply_ht8115_common(ram);
        ram->can_node_id = preset_id;
        ram->sensor_fusion_mode = (uint32_t)FUSION_MODE_SINGLE_ROTOR;
        ram->speed_kp = 0.05f * HT8115_KT_NM_PER_A * ram->current_limit_a;
        ram->speed_ki = 0.50f * HT8115_KT_NM_PER_A * ram->current_limit_a;
        ram->pos_kp = 2.0f;
        ram->pos_kd = 0.0f;
        ram->max_speed = 5.0f * PLAT_TWO_PI;
        ram->max_accel = 20.0f;
        ram->pos_limit_enabled = 0U;
        return true;

    case 5U: /* 0x05 Roll 关节直驱（带高摩擦，标定拖动电流默认 5.0 A；1:1 直驱采用 90 Hz PLL 抑制磁编量化噪） */
        apply_ht8115_common(ram);
        ram->can_node_id = preset_id;
        ram->speed_pll_hz = 90.0f;
        ram->calib_current_a = 5.0f;
        ram->sensor_fusion_mode = (uint32_t)FUSION_MODE_SINGLE_ROTOR;
        ram->speed_kp = 0.55f * HT8115_KT_NM_PER_A * ram->current_limit_a;
        ram->speed_ki = 2.50f * HT8115_KT_NM_PER_A * ram->current_limit_a;
        ram->pos_kp = 16.0f;
        ram->pos_kd = 1.6f;
        ram->max_speed = 5.0f * PLAT_TWO_PI;
        ram->max_accel = PLAT_PI;
        ram->pos_limit_enabled = 0U;
        return true;

    case 6U: /* 0x06 Pitch 关节 40:1 */
    case 7U: /* 0x07 Yaw 关节 40:1 */
        apply_yq5708_common(ram);
        ram->can_node_id = preset_id;
        ram->pos_limit_enabled = 0U;
        return true;

    case 8U: /* 0x08 Lift 升降关节 40:1（带输出轴行程软限位 ±30°） */
        apply_yq5708_common(ram);
        ram->can_node_id = preset_id;
        ram->max_speed = 30.0f;
        ram->pos_limit_enabled = 1U;
        ram->pos_min = -(PLAT_TWO_PI / 12.0f);
        ram->pos_max = +(PLAT_TWO_PI / 12.0f);
        return true;

    default:
        return false;
    }
}
