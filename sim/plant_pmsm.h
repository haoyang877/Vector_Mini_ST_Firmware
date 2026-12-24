#ifndef PLANT_PMSM_H
#define PLANT_PMSM_H

#include "platform_types.h"
#include "board_spec.h"

/*
 * PC 真物理闭环被控对象仿真接口（PMSM + 逆变器 + 减速器 + 多传感器 + 故障注入）：
 * - 直接实现 platform/mcu/mcu_hal.h 全部符号，生产代码一字不改直接链接运行。
 */

typedef struct
{
    /* 电机真实物理参数 */
    uint8_t pole_pairs;
    float rs_ohm;
    float ls_h;
    float lq_h; /* >0 时启用凸极 IPM d/q 轴物理仿真（含磁阻转矩），0=隐极 Lq=Ld=ls_h */
    float flux_wb;
    float inertia_kg_m2;
    float damping_nm_s_per_rad;
    float coulomb_friction_nm; /* 真实物理库仑静摩擦（电机轴） */
    float cogging_torque_nm;   /* 24 槽定子齿槽力矩幅值（保守势场，电机轴） */
    float gear_ratio;
    float load_torque_nm;         /* 外部静态/碰撞负载力矩（电机轴） */
    float inverter_deadtime_duty; /* >0 时模拟逆变器死区占空比损失 (例如 0.01 = 500ns @ 20kHz) */
    bool mechanical_jam;          /* 模拟机械卡死/堵转 */

    /* 动态物理状态 */
    float i_alpha_a;
    float i_beta_a;
    float ia_a, ib_a, ic_a;
    double rotor_angle_rad; /* 双精度积分机械角，避免长行程 (>64 rad) 12.5us 子步 ULP 量化阶跃 */
    float rotor_vel_rad_s;
    float vbus_v;
    float mosfet_temp_c;
    float motor_temp_c;

    /* 逆变器状态 */
    bool pwm_enabled;
    bool brake_lowside;
    uint8_t phase_mask_abc;
    float duty[3];
    float brake_resistor_duty;

    /* 故障与传感器注入 */
    bool inject_bkin;
    bool inject_spi_crc_err;
    uint8_t inject_tle5012_fault; /* 0=正常 1=总线全0 2=总线全F 3=无磁STAT_ANG=0 4=系统错STAT_ERR=0 5=CRC错 6=上电POR STAT_RES=0 */
    uint16_t elec_zero_offset_q15;
    float dual_phase_offset_rad;
    bool rotor_invert_dir;
    float rotor_nonlinear_amp_rad;
    float rotor_p_harm_amp_rad;  /* 模拟磁编自身真实的 p 阶余弦非线性 (rad)，验证不被误抹除 */
    float inject_v_bias_alpha_v; /* 模拟未建模逆变器/桥臂 α 轴直流电压偏置 (V) */
    float inject_v_bias_beta_v;  /* 模拟未建模逆变器/桥臂 β 轴直流电压偏置 (V) */
    float inject_ia_gain_err;    /* 模拟 A 相运放/分流电阻增益误差 (如 +0.08 = +8%，诱发 2p 椭圆) */
    bool hall_invert_polarity;
    float hall_nonlinear_amp_rad;
    float hall_hyst_amp_rad; /* 模拟正/反转大转角 2 倍频方向迟滞 (rad)，供双向双编标定仿真验证 */
    float hall_extra_offset_rad; /* 故障注入：模拟磁环松脱触发 SENSOR_HEALTH_DUAL_MISMATCH */

    /* ABZ 光编与 120° 开关霍尔仿真状态 */
    uint32_t abz_cpr;
    int32_t abz_offset_counts;
    int32_t abz_prev_rev;
    bool abz_z_pending;
    uint32_t abz_z_captured;
    uint8_t hall_last_state;
    uint32_t hall_last_edge_cycles;
    uint32_t hall_edge_period_cycles;
} SimAxisPlant;

void SimMcu_ResetAll(void);
SimAxisPlant *SimMcu_GetPlant(uint8_t axis);
void SimMcu_StepPhysics(uint8_t axis, float dt_s);
void SimMcu_AdvanceTimeMs(uint32_t delta_ms);
void SimMcu_InjectFlashWriteFail(bool enable);
void SimMcu_PushCanRx(uint8_t bus, const CanFrame *frame);
bool SimMcu_PopCanTx(uint8_t bus, CanFrame *out_frame);
bool SimMcu_ConsumeOuterIrq(uint8_t axis);
uint32_t SimMcu_GetBootloadMagic(void);

#endif /* PLANT_PMSM_H */
