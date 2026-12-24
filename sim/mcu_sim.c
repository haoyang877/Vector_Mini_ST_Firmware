#include "plant_pmsm.h"
#include "mcu_hal.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* 模拟三块独立 Flash 页（Page A 出厂标定 8 KB，Page B1/B2 用户 TLV 各 2 KB） */
#define SIM_FACTORY_BASE 0x08030000U
#define SIM_FACTORY_SIZE 8192U
#define SIM_USER_A_BASE 0x08032000U
#define SIM_USER_B_BASE 0x08032800U
#define SIM_USER_SIZE 2048U

static uint8_t s_flash_factory[SIM_FACTORY_SIZE];
static uint8_t s_flash_user_a[SIM_USER_SIZE];
static uint8_t s_flash_user_b[SIM_USER_SIZE];

static const McuFlashLayout s_flash_layout = {
    .page_size_bytes = 2048U,
    .write_align_bytes = 4U,
    .factory_page_addr = SIM_FACTORY_BASE,
    .factory_page_bytes = SIM_FACTORY_SIZE,
    .user_page_a_addr = SIM_USER_A_BASE,
    .user_page_b_addr = SIM_USER_B_BASE,
    .user_page_bytes = SIM_USER_SIZE,
};

static SimAxisPlant s_plants[PLAT_MAX_AXES];
static bool s_outer_irq_pending[PLAT_MAX_AXES];
static uint32_t s_time_ms = 0U;
static uint32_t s_cycles = 0U;
static bool s_flash_fail_inject = false;
static uint32_t s_boot_magic = 0U;
static uint16_t s_spi_last_cmd[PLAT_MAX_AXES];

/* 简单 CAN 环形队列（测试协议闭环） */
#define SIM_CAN_Q_SIZE 16U
static CanFrame s_can_rx_q[SIM_CAN_Q_SIZE];
static uint8_t s_can_rx_head = 0U;
static uint8_t s_can_rx_tail = 0U;
static CanFrame s_can_tx_q[SIM_CAN_Q_SIZE];
static uint8_t s_can_tx_head = 0U;
static uint8_t s_can_tx_tail = 0U;

static uint8_t *resolve_flash_ptr(uint32_t addr, size_t len)
{
    if (addr >= SIM_FACTORY_BASE && addr + len <= SIM_FACTORY_BASE + SIM_FACTORY_SIZE)
    {
        return &s_flash_factory[addr - SIM_FACTORY_BASE];
    }
    if (addr >= SIM_USER_A_BASE && addr + len <= SIM_USER_A_BASE + SIM_USER_SIZE)
    {
        return &s_flash_user_a[addr - SIM_USER_A_BASE];
    }
    if (addr >= SIM_USER_B_BASE && addr + len <= SIM_USER_B_BASE + SIM_USER_SIZE)
    {
        return &s_flash_user_b[addr - SIM_USER_B_BASE];
    }
    return NULL;
}

static uint16_t clamp_adc_max(float counts, uint16_t full_scale)
{
    if (counts < 1.0f)
    {
        return 1U;
    }
    float hi = (float)(full_scale > 2U ? full_scale - 1U : 1U);
    if (counts > hi)
    {
        return (uint16_t)hi;
    }
    return (uint16_t)(counts + 0.5f);
}

static uint16_t clamp_adc(float counts)
{
    return clamp_adc_max(counts, 4095U);
}

void SimMcu_ResetAll(void)
{
    memset(s_flash_factory, 0xFF, sizeof(s_flash_factory));
    memset(s_flash_user_a, 0xFF, sizeof(s_flash_user_a));
    memset(s_flash_user_b, 0xFF, sizeof(s_flash_user_b));
    memset(s_plants, 0, sizeof(s_plants));
    memset(s_outer_irq_pending, 0, sizeof(s_outer_irq_pending));
    s_time_ms = 0U;
    s_cycles = 0U;
    s_flash_fail_inject = false;
    s_boot_magic = 0U;
    s_can_rx_head = s_can_rx_tail = 0U;
    s_can_tx_head = s_can_tx_tail = 0U;

    for (unsigned a = 0U; a < PLAT_MAX_AXES; ++a)
    {
        s_plants[a].pole_pairs = 7U;
        s_plants[a].rs_ohm = 0.50f;
        s_plants[a].ls_h = 0.00025f;
        s_plants[a].flux_wb = 0.005f;
        s_plants[a].inertia_kg_m2 = 0.00020f;
        s_plants[a].damping_nm_s_per_rad = 0.0005f;
        s_plants[a].gear_ratio = 1.0f;
        s_plants[a].vbus_v = 24.0f;
        s_plants[a].mosfet_temp_c = 30.0f;
        s_plants[a].motor_temp_c = 32.0f;
        s_plants[a].duty[0] = 0.5f;
        s_plants[a].duty[1] = 0.5f;
        s_plants[a].duty[2] = 0.5f;
        s_plants[a].phase_mask_abc = 0x7U;
        s_plants[a].abz_cpr = 4096U;
        s_plants[a].hall_last_state = 1U;
    }
}

SimAxisPlant *SimMcu_GetPlant(uint8_t axis)
{
    return axis < PLAT_MAX_AXES ? &s_plants[axis] : NULL;
}

void SimMcu_StepPhysics(uint8_t axis, float dt_s)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p == NULL)
    {
        return;
    }
    /* 用 4 子步积分保证小电感（0.25 mH）在 20 kHz 下严格数值稳定 */
    const unsigned substeps = 4U;
    float sub_dt = dt_s / (float)substeps;
    const float sqrt3_half = 0.8660254038f;

    for (unsigned s = 0U; s < substeps; ++s)
    {
        float va = 0.0f;
        float vb = 0.0f;
        float vc = 0.0f;
        if (p->pwm_enabled)
        {
            float d0 = p->duty[0];
            float d1 = p->duty[1];
            float d2 = p->duty[2];
            if (p->inverter_deadtime_duty > 0.0f)
            {
                /* 模拟死区非线性压降：正向电流期间下管续流造成实际占空比损失 */
                d0 -= p->inverter_deadtime_duty * (p->ia_a / (fabsf(p->ia_a) + 0.02f));
                d1 -= p->inverter_deadtime_duty * (p->ib_a / (fabsf(p->ib_a) + 0.02f));
                d2 -= p->inverter_deadtime_duty * (p->ic_a / (fabsf(p->ic_a) + 0.02f));
            }
            float v_mean = (d0 + d1 + d2) / 3.0f;
            va = (d0 - v_mean) * p->vbus_v;
            vb = (d1 - v_mean) * p->vbus_v;
            vc = (d2 - v_mean) * p->vbus_v;
        }
        else if (p->brake_lowside)
        {
            va = vb = vc = 0.0f;
        }
        else
        {
            /* 高阻关波：续流衰减 */
            p->i_alpha_a *= 0.85f;
            p->i_beta_a *= 0.85f;
            p->ia_a = p->i_alpha_a;
            p->ib_a = -0.5f * p->i_alpha_a + sqrt3_half * p->i_beta_a;
            p->ic_a = -0.5f * p->i_alpha_a - sqrt3_half * p->i_beta_a;
            float acc_free = (-p->damping_nm_s_per_rad * p->rotor_vel_rad_s - p->load_torque_nm) /
                             p->inertia_kg_m2;
            p->rotor_vel_rad_s += acc_free * sub_dt;
            p->rotor_angle_rad += (double)p->rotor_vel_rad_s * (double)sub_dt;
            continue;
        }

        float v_alpha = (2.0f / 3.0f) * (va - 0.5f * (vb + vc)) + p->inject_v_bias_alpha_v;
        float v_beta = 0.5773502692f * (vb - vc) + p->inject_v_bias_beta_v;

        float theta_e = (float)fmod(p->rotor_angle_rad * (double)p->pole_pairs, (double)PLAT_TWO_PI);
        float we = p->rotor_vel_rad_s * (float)p->pole_pairs;
        float sin_e = sinf(theta_e);
        float cos_e = cosf(theta_e);

        float torque_em = 0.0f;
        if (p->lq_h > 0.0f && fabsf(p->lq_h - p->ls_h) > 1e-7f)
        {
            /* 凸极 IPM 电机 d/q 旋转坐标系精确积分（含 Ld/Lq 交叉耦合与磁阻转矩） */
            float vd = v_alpha * cos_e + v_beta * sin_e;
            float vq = -v_alpha * sin_e + v_beta * cos_e;
            float id = p->i_alpha_a * cos_e + p->i_beta_a * sin_e;
            float iq = -p->i_alpha_a * sin_e + p->i_beta_a * cos_e;
            float did = (vd - p->rs_ohm * id + we * p->lq_h * iq) / p->ls_h;
            float diq = (vq - p->rs_ohm * iq - we * (p->ls_h * id + p->flux_wb)) / p->lq_h;
            id += did * sub_dt;
            iq += diq * sub_dt;
            p->i_alpha_a = id * cos_e - iq * sin_e;
            p->i_beta_a = id * sin_e + iq * cos_e;
            torque_em =
                1.5f * (float)p->pole_pairs * (p->flux_wb * iq + (p->ls_h - p->lq_h) * id * iq);
        }
        else
        {
            /* 反电动势 e_alpha = -we * flux * sin(theta_e), e_beta = +we * flux * cos(theta_e) */
            float emf_alpha = -we * p->flux_wb * sin_e;
            float emf_beta = we * p->flux_wb * cos_e;

            float di_alpha = (v_alpha - p->rs_ohm * p->i_alpha_a - emf_alpha) / p->ls_h;
            float di_beta = (v_beta - p->rs_ohm * p->i_beta_a - emf_beta) / p->ls_h;
            p->i_alpha_a += di_alpha * sub_dt;
            p->i_beta_a += di_beta * sub_dt;
            float iq_a = -p->i_alpha_a * sin_e + p->i_beta_a * cos_e;
            torque_em = 1.5f * (float)p->pole_pairs * p->flux_wb * iq_a;
        }

        p->ia_a = p->i_alpha_a;
        p->ib_a = -0.5f * p->i_alpha_a + sqrt3_half * p->i_beta_a;
        p->ic_a = -0.5f * p->i_alpha_a - sqrt3_half * p->i_beta_a;
        if (p->mechanical_jam)
        {
            p->rotor_vel_rad_s = 0.0f;
            continue;
        }
        float fric_tau = 0.0f;
        if (p->coulomb_friction_nm > 0.0f)
        {
            fric_tau =
                p->coulomb_friction_nm * (p->rotor_vel_rad_s / (fabsf(p->rotor_vel_rad_s) + 0.05f));
        }
        float cog_tau = (p->cogging_torque_nm != 0.0f)
                            ? (p->cogging_torque_nm *
                               sinf((float)fmod(24.0 * p->rotor_angle_rad, (double)PLAT_TWO_PI)))
                            : 0.0f;
        float acc = (torque_em - p->damping_nm_s_per_rad * p->rotor_vel_rad_s - fric_tau - cog_tau -
                     p->load_torque_nm) /
                    p->inertia_kg_m2;
        p->rotor_vel_rad_s += acc * sub_dt;
        p->rotor_angle_rad += (double)p->rotor_vel_rad_s * (double)sub_dt;
    }

    s_cycles += (uint32_t)(dt_s * 1e6f * (float)Mcu_CyclesPerUs() + 0.5f);

    /* 更新 ABZ Z 相过零锁存与 120° 开关霍尔 6 扇区边沿时间戳 */
    uint32_t cpr = p->abz_cpr >= 64U ? p->abz_cpr : 4096U;
    int32_t cur_rev = (int32_t)floor(p->rotor_angle_rad / (double)PLAT_TWO_PI);
    if (cur_rev != p->abz_prev_rev)
    {
        p->abz_prev_rev = cur_rev;
        p->abz_z_captured = (uint32_t)(p->abz_offset_counts + cur_rev * (int32_t)cpr);
        p->abz_z_pending = true;
    }

    static const uint8_t s_sector_to_hall[6] = {1U, 3U, 2U, 6U, 4U, 5U};
    float te = MathFast_Wrap2Pi(
        (float)fmod(p->rotor_angle_rad * (double)p->pole_pairs, (double)PLAT_TWO_PI) +
        (PLAT_PI / 6.0f));
    unsigned sec = (unsigned)(te / (PLAT_PI / 3.0f)) % 6U;
    uint8_t h_state = s_sector_to_hall[sec];
    if (h_state != p->hall_last_state)
    {
        uint32_t delta_cyc = s_cycles - p->hall_last_edge_cycles;
        if (p->hall_last_edge_cycles != 0U && delta_cyc > 0U)
        {
            p->hall_edge_period_cycles = delta_cyc;
        }
        p->hall_last_edge_cycles = s_cycles;
        p->hall_last_state = h_state;
    }
}

void SimMcu_AdvanceTimeMs(uint32_t delta_ms)
{
    s_time_ms += delta_ms;
}

void SimMcu_InjectFlashWriteFail(bool enable)
{
    s_flash_fail_inject = enable;
}

void SimMcu_PushCanRx(uint8_t bus, const CanFrame *frame)
{
    (void)bus;
    uint8_t next = (uint8_t)((s_can_rx_head + 1U) % SIM_CAN_Q_SIZE);
    if (next != s_can_rx_tail)
    {
        s_can_rx_q[s_can_rx_head] = *frame;
        s_can_rx_head = next;
    }
}

bool SimMcu_PopCanTx(uint8_t bus, CanFrame *out_frame)
{
    (void)bus;
    if (s_can_tx_head == s_can_tx_tail)
    {
        return false;
    }
    *out_frame = s_can_tx_q[s_can_tx_tail];
    s_can_tx_tail = (uint8_t)((s_can_tx_tail + 1U) % SIM_CAN_Q_SIZE);
    return true;
}

bool SimMcu_ConsumeOuterIrq(uint8_t axis)
{
    if (axis < PLAT_MAX_AXES && s_outer_irq_pending[axis])
    {
        s_outer_irq_pending[axis] = false;
        return true;
    }
    return false;
}

uint32_t SimMcu_GetBootloadMagic(void)
{
    return s_boot_magic;
}

/* ─── 实现 mcu_hal.h 全部片上符号 ─── */

PlatformStatus Mcu_Init(void)
{
    return PLAT_OK;
}

void Mcu_StartIrqs(void)
{
}

uint32_t Mcu_TimeMs(void)
{
    return s_time_ms;
}

uint32_t Mcu_CyclesNow(void)
{
    return s_cycles;
}

uint32_t Mcu_CyclesPerUs(void)
{
    return 192U;
}

uint32_t Mcu_CriticalEnter(void)
{
    return 0U;
}

void Mcu_CriticalExit(uint32_t saved_mask)
{
    (void)saved_mask;
}

void Mcu_MemoryBarrier(void)
{
}

void Mcu_WatchdogKick(void)
{
}

void Mcu_TriggerOuterIrq(uint8_t axis)
{
    if (axis < PLAT_MAX_AXES)
    {
        s_outer_irq_pending[axis] = true;
    }
}

void Mcu_RequestBootloader(uint32_t magic, uint32_t arg)
{
    (void)arg;
    s_boot_magic = magic;
}

void Mcu_SystemReset(void)
{
}

PlatformStatus Mcu_PwmConfigure(uint8_t axis, uint32_t freq_hz, uint16_t deadtime_ns)
{
    (void)axis;
    (void)freq_hz;
    (void)deadtime_ns;
    return PLAT_OK;
}

void Mcu_PwmSetDuty(uint8_t axis, float duty_a, float duty_b, float duty_c)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p != NULL)
    {
        p->duty[0] = duty_a;
        p->duty[1] = duty_b;
        p->duty[2] = duty_c;
    }
}

void Mcu_PwmEnable(uint8_t axis)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p != NULL)
    {
        p->pwm_enabled = true;
        p->brake_lowside = false;
        p->phase_mask_abc = 0x7U;
    }
}

void Mcu_PwmDisable(uint8_t axis)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p != NULL)
    {
        p->pwm_enabled = false;
        p->brake_lowside = false;
    }
}

void Mcu_PwmBrakeLowside(uint8_t axis)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p != NULL)
    {
        p->pwm_enabled = false;
        p->brake_lowside = true;
    }
}

void Mcu_PwmSelectPhases(uint8_t axis, uint8_t phase_mask_abc)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p != NULL)
    {
        p->pwm_enabled = true;
        p->phase_mask_abc = phase_mask_abc;
    }
}

bool Mcu_PwmIsDisabled(uint8_t axis)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    return p == NULL || (!p->pwm_enabled && !p->brake_lowside);
}

bool Mcu_PwmHwFaultActive(uint8_t axis)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    return p != NULL && p->inject_bkin;
}

void Mcu_PwmHwFaultClear(uint8_t axis)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p != NULL)
    {
        p->inject_bkin = false;
    }
}

void Mcu_BrakeResistorSetDuty(uint8_t axis, float duty)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p != NULL)
    {
        p->brake_resistor_duty = duty;
    }
}

void Mcu_AdcReadFast(uint8_t axis, uint16_t raw_out[MCU_ADC_CH_COUNT])
{
    const BoardSpec *board = Board_GetSpec();
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    memset(raw_out, 0, sizeof(uint16_t) * MCU_ADC_CH_COUNT);
    if (p == NULL || board == NULL)
    {
        return;
    }

    float lsb_per_a =
        ((float)board->adc_full_scale * board->phase_shunt_ohm * board->phase_amp_gain) /
        board->adc_vref_v;
    float mid = 0.5f * (float)board->adc_full_scale;
    raw_out[MCU_ADC_IA] =
        clamp_adc_max(mid + p->ia_a * (1.0f + p->inject_ia_gain_err) * lsb_per_a *
                                (float)board->phase_sign[0],
                      board->adc_full_scale);
    raw_out[MCU_ADC_IB] = clamp_adc_max(mid + p->ib_a * lsb_per_a * (float)board->phase_sign[1],
                                        board->adc_full_scale);
    raw_out[MCU_ADC_IC] = clamp_adc_max(mid + p->ic_a * lsb_per_a * (float)board->phase_sign[2],
                                        board->adc_full_scale);
    raw_out[MCU_ADC_VBUS] = clamp_adc_max(
        (p->vbus_v + board->vbus_offset_v) / board->vbus_scale_v_per_lsb, board->adc_full_scale);
    raw_out[MCU_ADC_IBUS] = clamp_adc(2048.0f);
    raw_out[MCU_ADC_TEMP_MOSFET] = clamp_adc(2048.0f + (p->mosfet_temp_c - 25.0f) / 0.05f);
    if (board->board_id == 0x0101U)
    {
        /* YG ESC v1 真实 NTC (10kΩ@25°C, B=3950K, 1kΩ 下拉) 逆向生成 12-bit 原始码 */
        float t_k = p->motor_temp_c + 273.15f;
        float r_ntc = 10000.0f * expf(3950.0f * (1.0f / t_k - 1.0f / 298.15f));
        raw_out[MCU_ADC_TEMP_MOTOR] = clamp_adc(4095.0f * 1000.0f / (1000.0f + r_ntc));
    }
    else
    {
        raw_out[MCU_ADC_TEMP_MOTOR] = clamp_adc(2048.0f + (p->motor_temp_c - 25.0f) / 0.05f);
    }

    /* 模拟输出轴正余弦线性霍尔（由减速比后的真实输出轴角 + 极性翻转 + 2倍频非线性 + 可选双向迟滞生成） */
    float output_rad = MathFast_Wrap2Pi(
        (float)fmod((p->rotor_angle_rad - (double)p->dual_phase_offset_rad) / (double)p->gear_ratio,
                    (double)PLAT_TWO_PI));
    float hyst_bias = 0.0f;
    if (p->hall_hyst_amp_rad > 0.0f && fabsf(p->rotor_vel_rad_s) > 0.1f)
    {
        float dir_s = (p->rotor_vel_rad_s > 0.0f) ? 0.5f : -0.5f;
        hyst_bias = dir_s * p->hall_hyst_amp_rad * (1.0f + cosf(2.0f * output_rad));
    }
    float hall_distorted =
        output_rad - p->hall_nonlinear_amp_rad * sinf(2.0f * output_rad) + hyst_bias +
        p->hall_extra_offset_rad;
    float hall_phase = p->hall_invert_polarity ? -hall_distorted : hall_distorted;
    raw_out[MCU_ADC_AUX_SIN] = clamp_adc(2048.0f + 1200.0f * sinf(hall_phase));
    raw_out[MCU_ADC_AUX_COS] = clamp_adc(2048.0f + 1200.0f * cosf(hall_phase));
}

uint16_t Mcu_AdcReadSlow(uint8_t axis, McuAdcChannel channel)
{
    uint16_t raw[MCU_ADC_CH_COUNT];
    Mcu_AdcReadFast(axis, raw);
    return channel < MCU_ADC_CH_COUNT ? raw[channel] : 0U;
}

void Mcu_SpiBeginXfer(uint8_t bus, const uint8_t *tx, uint8_t len)
{
    if (bus < PLAT_MAX_AXES && tx != NULL && len >= 2U)
    {
        s_spi_last_cmd[bus] = (uint16_t)(((uint16_t)tx[0] << 8U) | tx[1]);
    }
}

bool Mcu_SpiFinishXfer(uint8_t bus, uint8_t *rx, uint8_t len)
{
    SimAxisPlant *p = SimMcu_GetPlant(bus);
    if (p == NULL || rx == NULL || len < 2U || p->inject_spi_crc_err)
    {
        return false;
    }
    float mech_rad = MathFast_Wrap2Pi(
        (float)fmod(p->rotor_angle_rad, (double)PLAT_TWO_PI) +
        ((float)p->elec_zero_offset_q15 * PLAT_Q15_TO_RAD) / (float)p->pole_pairs);
    float enc_err = p->rotor_nonlinear_amp_rad * sinf(2.0f * mech_rad);
    if (p->rotor_p_harm_amp_rad != 0.0f)
    {
        enc_err += p->rotor_p_harm_amp_rad * cosf((float)p->pole_pairs * mech_rad);
    }
    mech_rad = MathFast_Wrap2Pi(mech_rad + enc_err);
    if (p->rotor_invert_dir)
    {
        mech_rad = MathFast_Wrap2Pi(-mech_rad);
    }
    if (len >= 6U)
    {
        /* 合成真实 MT6835 6 字节 SPI 帧（21-bit 角度 + 状态 + CRC-8 0x07） */
        uint32_t code21 = (uint32_t)(mech_rad * (2097152.0f / PLAT_TWO_PI)) & 0x1FFFFFU;
        uint32_t payload = (code21 << 11U); /* status = 0 */
        static const uint8_t s_crc_nibble[16] = {
            0U, 7U, 14U, 9U, 28U, 27U, 18U, 21U, 56U, 63U, 54U, 49U, 36U, 35U, 42U, 45U};
        uint8_t crc = 0U;
        for (int shift = 28; shift >= 8; shift -= 4)
        {
            crc = (uint8_t)((crc << 4U) ^
                            s_crc_nibble[(crc >> 4U) ^ ((payload >> (unsigned)shift) & 15U)]);
        }
        rx[0] = 0U;
        rx[1] = 0U;
        rx[2] = (uint8_t)((payload >> 24U) & 0xFFU);
        rx[3] = (uint8_t)((payload >> 16U) & 0xFFU);
        rx[4] = (uint8_t)((payload >> 8U) & 0xFFU);
        rx[5] = crc;
        return true;
    }
    if (bus < PLAT_MAX_AXES && s_spi_last_cmd[bus] == 0x8021U)
    {
        /* 合成真实 TLE5012B 4 字节帧：rx[0..1]=AVAL(15-bit), rx[2..3]=Safety Word(STAT|RESP|CRC8 0x1D) */
        if (p->inject_tle5012_fault == 1U)
        {
            memset(rx, 0x00, len);
            return true;
        }
        if (p->inject_tle5012_fault == 2U)
        {
            memset(rx, 0xFF, len);
            return true;
        }
        uint16_t code15 = (uint16_t)((uint32_t)(mech_rad * (32768.0f / PLAT_TWO_PI)) & 0x7FFFU);
        uint16_t word = (uint16_t)(0x8000U | code15);
        rx[0] = (uint8_t)(word >> 8U);
        rx[1] = (uint8_t)(word & 0xFFU);
        if (len >= 4U)
        {
            /* 严格按 Infineon TLE5012B User Manual §5.2.4: CRC-8(0x1D, seed=0xFF, xor=0xFF) over CMD+DATA */
            const uint8_t msg[4] = {0x80U, 0x21U, rx[0], rx[1]};
            uint8_t crc = 0xFFU;
            for (uint32_t i = 0U; i < 4U; ++i)
            {
                crc ^= msg[i];
                for (uint32_t b = 0U; b < 8U; ++b)
                {
                    crc = (crc & 0x80U) != 0U ? (uint8_t)((crc << 1U) ^ 0x1DU)
                                              : (uint8_t)(crc << 1U);
                }
            }
            crc = (uint8_t)~crc;
            uint16_t safety_hi = 0xFE00U; /* STAT_RES=1, STAT_ERR=1, STAT_ACC=1, STAT_ANG=1, RESP=0xE */
            if (p->inject_tle5012_fault == 3U)
            {
                safety_hi &= (uint16_t)~(1U << 12U); /* STAT_ANG=0: 无磁 / NO_GMR_XY */
            }
            else if (p->inject_tle5012_fault == 4U)
            {
                safety_hi &= (uint16_t)~(1U << 14U); /* STAT_ERR=0: 内部供电/ROM错误 */
            }
            else if (p->inject_tle5012_fault == 5U)
            {
                crc ^= 0x01U; /* 1-bit SPI 干扰导致 CRC 错 */
            }
            else if (p->inject_tle5012_fault == 6U)
            {
                safety_hi &= (uint16_t)~(1U << 15U); /* STAT_RES=0: 正常冷上电 POR 复位标志 */
            }
            uint16_t safety = (uint16_t)(safety_hi | (uint16_t)crc);
            rx[2] = (uint8_t)(safety >> 8U);
            rx[3] = (uint8_t)(safety & 0xFFU);
        }
        return true;
    }
    /* 将真实转子角 + 电零位偏置编码成 14-bit SPI 磁编字（高 14 位有效） */
    uint16_t code14 = (uint16_t)((uint32_t)(mech_rad * (16384.0f / PLAT_TWO_PI)) & 0x3FFFU);
    uint16_t word = (uint16_t)(code14 << 2U);
    rx[0] = (uint8_t)(word >> 8U);
    rx[1] = (uint8_t)(word & 0xFFU);
    return true;
}

uint32_t Mcu_AbzReadCounter(uint8_t axis)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p == NULL)
    {
        return 0U;
    }
    uint32_t cpr = p->abz_cpr >= 64U ? p->abz_cpr : 4096U;
    int32_t counts = p->abz_offset_counts +
                     (int32_t)floor(p->rotor_angle_rad * ((double)cpr / (double)PLAT_TWO_PI) + 0.5);
    return (uint32_t)counts;
}

bool Mcu_AbzPollIndexCapture(uint8_t axis, uint32_t *captured)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p == NULL || !p->abz_z_pending)
    {
        return false;
    }
    p->abz_z_pending = false;
    if (captured != NULL)
    {
        *captured = p->abz_z_captured;
    }
    return true;
}

uint8_t Mcu_HallReadState(uint8_t axis, uint32_t *edge_cycles)
{
    SimAxisPlant *p = SimMcu_GetPlant(axis);
    if (p == NULL)
    {
        return 0U;
    }
    if (edge_cycles != NULL)
    {
        *edge_cycles = p->hall_edge_period_cycles;
    }
    return p->hall_last_state;
}

PlatformStatus Mcu_CanConfigure(uint8_t bus, uint32_t nominal_bps, uint32_t data_bps)
{
    (void)bus;
    (void)nominal_bps;
    (void)data_bps;
    return PLAT_OK;
}

bool Mcu_CanPopRx(uint8_t bus, CanFrame *out_frame)
{
    (void)bus;
    if (s_can_rx_head == s_can_rx_tail)
    {
        return false;
    }
    *out_frame = s_can_rx_q[s_can_rx_tail];
    s_can_rx_tail = (uint8_t)((s_can_rx_tail + 1U) % SIM_CAN_Q_SIZE);
    return true;
}

bool Mcu_CanPushTx(uint8_t bus, const CanFrame *frame)
{
    (void)bus;
    uint8_t next = (uint8_t)((s_can_tx_head + 1U) % SIM_CAN_Q_SIZE);
    if (next == s_can_tx_tail)
    {
        return false;
    }
    s_can_tx_q[s_can_tx_head] = *frame;
    s_can_tx_head = next;
    return true;
}

void Mcu_CanPollRecovery(uint8_t bus)
{
    (void)bus;
}

const McuFlashLayout *Mcu_FlashGetLayout(void)
{
    return &s_flash_layout;
}

const void *Mcu_FlashXipPtr(uint32_t addr)
{
    return resolve_flash_ptr(addr, 1U);
}

PlatformStatus Mcu_FlashErasePage(uint32_t page_addr)
{
    if (page_addr == SIM_FACTORY_BASE)
    {
        memset(s_flash_factory, 0xFF, sizeof(s_flash_factory));
        return PLAT_OK;
    }
    if (page_addr == SIM_USER_A_BASE)
    {
        memset(s_flash_user_a, 0xFF, sizeof(s_flash_user_a));
        return PLAT_OK;
    }
    if (page_addr == SIM_USER_B_BASE)
    {
        memset(s_flash_user_b, 0xFF, sizeof(s_flash_user_b));
        return PLAT_OK;
    }
    return PLAT_ERR_OUT_OF_RANGE;
}

PlatformStatus Mcu_FlashWrite(uint32_t addr, const void *data, size_t len)
{
    uint8_t *dst = resolve_flash_ptr(addr, len);
    if (dst == NULL || data == NULL)
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    if (s_flash_fail_inject)
    {
        /* 模拟写到一半突然掉电：只写入前一半字节，剩余保持 0xFF 导致 CRC 损坏 */
        memcpy(dst, data, len / 2U);
        return PLAT_ERR_IO;
    }
    memcpy(dst, data, len);
    return PLAT_OK;
}

void Mcu_StatusLedSet(uint8_t pattern_code)
{
    (void)pattern_code;
}
