#include "board_spec.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>

/*
 * [维1] Vector Mini ST (STM32G431) 功率板物理描述：
 * - 对齐现役板卡模拟链路：6 mΩ 低侧分流 × 10x 运放，Vbus 10 kΩ / 1 kΩ 分压 (36.3 V 满量程)。
 * - 硬件 ADC2 注入组开启 4x 过采样不右移（0..16380），保留完整 14-bit 电流/母线分辨率。
 * - 无母线电流采样、无独立功率管/电机 NTC、无泄放电阻；相电流硬红线 12 A。
 */
#define MINI_G431_ADC_OS4_MAX 16380U

static const BoardSpec s_board_spec = {
    .board_id = 0x0102U,
    .hw_revision = 1U,
    .axis_count = 1U,
    .max_pwm_freq_hz = 25000U,
    .deadtime_ns = 250U,

    .current_topology = CURRENT_TOPO_3SHUNT_LOWSIDE,
    .adc_vref_v = 3.3f,
    .adc_full_scale = MINI_G431_ADC_OS4_MAX,
    .phase_shunt_ohm = 0.006f,
    .phase_amp_gain = 10.0f,
    .phase_sign = {1, 1, 1}, /* 实板自检验证：A/B/C 正向微脉冲对应 ADC 码值上升（流入绕组为正） */
    .phase_adc_map = {MCU_ADC_IA, MCU_ADC_IB, MCU_ADC_IC},
    .offset_min_counts = 7200U, /* 对应单次 1800..2300，4x 累加不右移 */
    .offset_max_counts = 9200U,
    .offset_sample_target = 64U,
    .min_duty = 0.03f,
    .max_duty = 0.95f,
    .max_3shunt_duty = 0.86f,

    .vbus_scale_v_per_lsb = (3.3f / (float)MINI_G431_ADC_OS4_MAX) * 11.0f,
    .vbus_offset_v = 0.0f,
    .has_ibus_sense = false,
    .ibus_scale_a_per_lsb = 0.0f,
    .has_mosfet_temp = false,
    .has_motor_temp = false,
    .has_brake_resistor = false,
    .has_smart_gate_driver = false,
    .can_fd_capable = true,

    .abs_max_phase_current_a = 12.0f, /* 小功率板硬红线：强行钳位任何大电机参数 */
    .abs_max_bus_current_a = 12.0f,
    .abs_max_bus_voltage_v = 34.5f,
    .abs_min_bus_voltage_v = 9.0f,
    .abs_max_mosfet_temp_c = 95.0f,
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
    if (offsets != NULL)
    {
        offsets->phase_offset_counts[0] = 0.0f;
        offsets->phase_offset_counts[1] = 0.0f;
        offsets->phase_offset_counts[2] = 0.0f;
        offsets->ibus_offset_counts = 0.0f;
        offsets->sample_count = 0U;
        offsets->ready = false;
    }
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
    if (++offsets->sample_count >= s_board_spec.offset_sample_target)
    {
        float inv_n = 1.0f / (float)offsets->sample_count;
        offsets->phase_offset_counts[0] *= inv_n;
        offsets->phase_offset_counts[1] *= inv_n;
        offsets->phase_offset_counts[2] *= inv_n;
        offsets->ready = true;
    }
    return offsets->ready;
}

#define MINI_G431_A_PER_LSB (3.3f / ((float)MINI_G431_ADC_OS4_MAX * 0.006f * 10.0f))

PLAT_FAST_FUNC void Board_ConvertElectrical(uint8_t axis,
                             const uint16_t raw_adc[],
                             const float last_duty[3],
                             const BoardOffsetState *offsets,
                             BoardElectricalSample *out)
{
    (void)axis;
    const float a_per_lsb = MINI_G431_A_PER_LSB;

    out->vbus_v = (float)raw_adc[MCU_ADC_VBUS] * s_board_spec.vbus_scale_v_per_lsb;
    out->ibus_a = NAN;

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

    bool saturated = false;
    float i_abc[3];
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

    /* 三下桥高占空比两相重构：舍弃下桥采样窗不足的最高占空比相（零取模查表） */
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
    (void)vbus_v;
    return 0.0f;
}

bool Board_ConvertMosfetTemp(uint16_t raw_adc, float *out_c)
{
    (void)raw_adc;
    (void)out_c;
    return false; /* Vector Mini ST 未装配独立功率管 NTC */
}

bool Board_ConvertMotorTemp(uint16_t raw_adc, float *out_c)
{
    (void)raw_adc;
    (void)out_c;
    return false;
}
