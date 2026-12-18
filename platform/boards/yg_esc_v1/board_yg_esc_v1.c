#include "board_spec.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>

/*
 * [维1] YG ESC v1 真实硬件功率板描述（对齐现役 AT32F456 实板前端）：
 * - 三相电流 + 母线电压走 12-bit 4x 硬件过采样累加和（0..16380）。
 * - 在 5D 标准正相 SVPWM（duty 越大上桥导通越久、相端电压越高）下，相电流流入电机时 ADC 计数增大，
 *   故 phase_sign = {+1, +1, +1}（现役固件因旧 SVM 采用反相低 CCR 占空比才在 ADC 端取负号）。
 * - 相电流分流电阻 4 mΩ × 20x 运放；母线分压 100 kΩ / 3.3 kΩ，零偏补偿 -0.4 V。
 * - 母线电流单次 12-bit（0..4095），2 mΩ × 20x 正相。
 * - 电机绕组 NTC：3V3 -- NTC(10kΩ, B=3950K) -- ADC -- 1kΩ -- GND，零 libm 多项式 ln 换算。
 */
#define YG_V1_ADC_SINGLE_MAX 4095.0f
#define YG_V1_ADC_OS4_MAX 16380U
#define YG_V1_NTC_PULLDOWN_OHM 1000.0f
#define YG_V1_NTC_R25_OHM 10000.0f
#define YG_V1_NTC_BETA_K 3950.0f
#define YG_V1_NTC_RAIL_MARGIN 2U
#define YG_V1_NTC_MIN_C (-40.0f)
#define YG_V1_NTC_MAX_C 150.0f

static const BoardSpec s_board_spec = {
    .board_id = 0x0101U,
    .hw_revision = 1U,
    .axis_count = 1U,
    .max_pwm_freq_hz = 25000U,
    .deadtime_ns = 200U,

    .current_topology = CURRENT_TOPO_3SHUNT_LOWSIDE,
    .adc_vref_v = 3.3f,
    .adc_full_scale = YG_V1_ADC_OS4_MAX,
    .phase_shunt_ohm = 0.004f,
    .phase_amp_gain = 20.0f,
    .phase_sign = {1, 1, 1},
    .phase_adc_map = {MCU_ADC_IA, MCU_ADC_IB, MCU_ADC_IC},
    .offset_min_counts = 7200U, /* 对应单次 1800..2300，覆盖实板 1948..2148 */
    .offset_max_counts = 9200U,
    .offset_sample_target = 64U, /* 64 × 4x 过采样 = 256 次物理 ADC 平均 */
    .min_duty = 0.02f,
    .max_duty = 0.96f,
    .max_3shunt_duty = 0.88f,

    .vbus_scale_v_per_lsb = (3.3f / (float)YG_V1_ADC_OS4_MAX) * (103.3f / 3.3f),
    .vbus_offset_v = 0.4f,
    .has_ibus_sense = true,
    .ibus_scale_a_per_lsb = 3.3f / (YG_V1_ADC_SINGLE_MAX * 20.0f * 0.002f),
    .has_mosfet_temp = false,
    .has_motor_temp = true,
    .has_brake_resistor = false,
    .has_smart_gate_driver = false,
    .can_fd_capable = true,

    .abs_max_phase_current_a = 20.0f,
    .abs_max_bus_current_a = 15.0f,
    .abs_max_bus_voltage_v = 38.0f,
    .abs_min_bus_voltage_v = 20.0f,
    .abs_max_mosfet_temp_c = 100.0f,
    .brake_turn_on_v = 0.0f,
    .brake_full_on_v = 0.0f,
};

const BoardSpec *Board_GetSpec(void)
{
    return &s_board_spec;
}

PlatformStatus Board_PowerStageInit(uint8_t axis)
{
    (void)axis;
    return PLAT_OK;
}

uint32_t Board_ReadGateDriverFault(uint8_t axis)
{
    (void)axis;
    return 0U;
}

void Board_ClearGateDriverFault(uint8_t axis)
{
    (void)axis;
}

#define BOARD_COLD PLAT_COLD_FUNC

BOARD_COLD void Board_ResetOffsets(BoardOffsetState *offsets)
{
    if (offsets == NULL)
    {
        return;
    }
    offsets->phase_offset_counts[0] = 0.0f;
    offsets->phase_offset_counts[1] = 0.0f;
    offsets->phase_offset_counts[2] = 0.0f;
    offsets->ibus_offset_counts = 0.0f;
    offsets->sample_count = 0U;
    offsets->ready = false;
}

BOARD_COLD bool
Board_AccumulateOffsets(uint8_t axis, const uint16_t raw_adc[], BoardOffsetState *offsets)
{
    (void)axis;
    if (offsets == NULL || raw_adc == NULL || offsets->ready)
    {
        return offsets != NULL && offsets->ready;
    }
    for (unsigned ch = 0U; ch < 3U; ++ch)
    {
        uint16_t raw = raw_adc[s_board_spec.phase_adc_map[ch]];
        if (raw < s_board_spec.offset_min_counts || raw > s_board_spec.offset_max_counts)
        {
            Board_ResetOffsets(offsets);
            return false;
        }
        offsets->phase_offset_counts[ch] += (float)raw;
    }
    offsets->ibus_offset_counts += (float)raw_adc[MCU_ADC_IBUS];
    offsets->sample_count++;

    if (offsets->sample_count >= s_board_spec.offset_sample_target)
    {
        float inv_n = 1.0f / (float)offsets->sample_count;
        offsets->phase_offset_counts[0] *= inv_n;
        offsets->phase_offset_counts[1] *= inv_n;
        offsets->phase_offset_counts[2] *= inv_n;
        offsets->ibus_offset_counts *= inv_n;
        offsets->ready = true;
    }
    return offsets->ready;
}

#define YG_V1_A_PER_LSB (3.3f / ((float)YG_V1_ADC_OS4_MAX * 0.004f * 20.0f))

PLAT_FAST_FUNC void Board_ConvertElectrical(uint8_t axis,
                             const uint16_t raw_adc[],
                             const float last_duty[3],
                             const BoardOffsetState *offsets,
                             BoardElectricalSample *out)
{
    (void)axis;
    const float a_per_lsb = YG_V1_A_PER_LSB;

    out->vbus_v = fmaxf(0.0f,
                        (float)raw_adc[MCU_ADC_VBUS] * s_board_spec.vbus_scale_v_per_lsb -
                            s_board_spec.vbus_offset_v);
    out->ibus_a = s_board_spec.has_ibus_sense
                      ? ((float)raw_adc[MCU_ADC_IBUS] - offsets->ibus_offset_counts) *
                            s_board_spec.ibus_scale_a_per_lsb
                      : NAN;

    /* 先定位高占空比需抛弃相：避免该相因下桥采样窗不足踩轨时误置 saturated 触发假故障 */
    unsigned discard_idx = 3U;
    if (s_board_spec.current_topology == CURRENT_TOPO_3SHUNT_LOWSIDE && last_duty != NULL)
    {
        unsigned high_idx = 0U;
        if (last_duty[1] > last_duty[high_idx])
        {
            high_idx = 1U;
        }
        if (last_duty[2] > last_duty[high_idx])
        {
            high_idx = 2U;
        }
        if (last_duty[high_idx] > s_board_spec.max_3shunt_duty)
        {
            discard_idx = high_idx;
        }
    }

    float i_abc[3];
    bool saturated = false;
    for (unsigned ch = 0U; ch < 3U; ++ch)
    {
        uint16_t raw = raw_adc[s_board_spec.phase_adc_map[ch]];
        if (ch != discard_idx && (raw == 0U || raw >= s_board_spec.adc_full_scale))
        {
            saturated = true;
        }
        i_abc[ch] = ((float)raw - offsets->phase_offset_counts[ch]) * a_per_lsb *
                    (float)s_board_spec.phase_sign[ch];
    }

    /* 三下桥高占空比两相重构：以基尔霍夫电流定律重构最高占空比相（零取模查表） */
    if (discard_idx < 3U)
    {
        static const uint8_t s_other[3][2] = {{1U, 2U}, {2U, 0U}, {0U, 1U}};
        i_abc[discard_idx] = -(i_abc[s_other[discard_idx][0]] + i_abc[s_other[discard_idx][1]]);
    }

    out->ia_a = i_abc[0];
    out->ib_a = i_abc[1];
    out->ic_a = i_abc[2];
    out->valid = !saturated && offsets->ready;
}

float Board_ComputeBrakeResistorDuty(float vbus_v)
{
    if (!s_board_spec.has_brake_resistor || !isfinite(vbus_v) ||
        vbus_v <= s_board_spec.brake_turn_on_v)
    {
        return 0.0f;
    }
    float span = fmaxf(s_board_spec.brake_full_on_v - s_board_spec.brake_turn_on_v, 0.5f);
    return MathFast_Clamp((vbus_v - s_board_spec.brake_turn_on_v) / span, 0.0f, 1.0f);
}

bool Board_ConvertMosfetTemp(uint16_t raw_adc, float *out_c)
{
    (void)raw_adc;
    (void)out_c;
    return false; /* YG ESC v1 未装配独立功率管 NTC */
}

bool Board_ConvertMotorTemp(uint16_t raw_adc, float *out_c)
{
    if (out_c == NULL || raw_adc < YG_V1_NTC_RAIL_MARGIN ||
        raw_adc > (uint16_t)(YG_V1_ADC_SINGLE_MAX - (float)YG_V1_NTC_RAIL_MARGIN))
    {
        return false;
    }
    /* 零 libm 依赖快速多项式 ln() 换算 NTC 绕组温度（R25=10kΩ, B=3950K, Rpull=1kΩ） */
    float counts = (float)raw_adc;
    float ratio =
        YG_V1_NTC_PULLDOWN_OHM * (YG_V1_ADC_SINGLE_MAX - counts) / (counts * YG_V1_NTC_R25_OHM);
    union
    {
        float f;
        uint32_t u;
    } v = {.f = ratio};
    int32_t exp = (int32_t)((v.u >> 23U) & 0xFFU) - 127;
    v.u = (v.u & 0x007FFFFFU) | 0x3F800000U;
    if (v.f > 1.41421356f)
    {
        v.f *= 0.5f;
        ++exp;
    }
    float u = (v.f - 1.0f) / (v.f + 1.0f);
    float u2 = u * u;
    float ln_ratio = (float)exp * 0.69314718f +
                     2.0f * u * (1.0f + u2 * (0.33333334f + u2 * (0.2f + u2 * 0.14285715f)));
    float temp_c = 1.0f / (1.0f / 298.15f + ln_ratio / YG_V1_NTC_BETA_K) - 273.15f;
    if (!isfinite(temp_c) || temp_c < YG_V1_NTC_MIN_C || temp_c > YG_V1_NTC_MAX_C)
    {
        return false;
    }
    *out_c = temp_c;
    return true;
}
