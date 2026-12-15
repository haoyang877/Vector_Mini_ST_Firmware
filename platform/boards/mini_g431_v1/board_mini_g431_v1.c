#include "board_spec.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>

/* [维1] Mini G431 紧凑功率板（无母线采样/无电机NTC/无泄放电阻/12A硬红线） */
static const BoardSpec s_board_spec = {
    .board_id = 0x0102U,
    .hw_revision = 1U,
    .axis_count = 1U,
    .max_pwm_freq_hz = 25000U,
    .deadtime_ns = 250U,

    .current_topology = CURRENT_TOPO_3SHUNT_LOWSIDE,
    .adc_vref_v = 3.3f,
    .adc_full_scale = 4095U,
    .phase_shunt_ohm = 0.005f,
    .phase_amp_gain = 16.0f,
    .phase_sign = {1, 1, 1},
    .phase_adc_map = {MCU_ADC_IA, MCU_ADC_IB, MCU_ADC_IC},
    .offset_min_counts = 1800U,
    .offset_max_counts = 2300U,
    .offset_sample_target = 64U,
    .min_duty = 0.03f,
    .max_duty = 0.95f,
    .max_3shunt_duty = 0.86f,

    .vbus_scale_v_per_lsb = 36.0f / 4095.0f,
    .vbus_offset_v = 0.0f,
    .has_ibus_sense = false,
    .ibus_scale_a_per_lsb = 0.0f,
    .has_mosfet_temp = true,
    .has_motor_temp = false,
    .has_brake_resistor = false,
    .has_smart_gate_driver = false,
    .can_fd_capable = true,

    .abs_max_phase_current_a = 12.0f, /* 小功率板硬红线：强行钳位任何大电机参数 */
    .abs_max_bus_current_a = 12.0f,
    .abs_max_bus_voltage_v = 32.0f,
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

void Board_ResetOffsets(BoardOffsetState *offsets)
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

bool Board_AccumulateOffsets(uint8_t axis, const uint16_t raw_adc[], BoardOffsetState *offsets)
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

void Board_ConvertElectrical(uint8_t axis,
                             const uint16_t raw_adc[],
                             const float last_duty[3],
                             const BoardOffsetState *offsets,
                             BoardElectricalSample *out)
{
    (void)axis;
    (void)last_duty;
    const float a_per_lsb =
        s_board_spec.adc_vref_v / ((float)s_board_spec.adc_full_scale *
                                   s_board_spec.phase_shunt_ohm * s_board_spec.phase_amp_gain);

    out->vbus_v = (float)raw_adc[MCU_ADC_VBUS] * s_board_spec.vbus_scale_v_per_lsb;
    out->ibus_a = NAN;
    bool saturated = false;
    float i_abc[3];
    for (unsigned ch = 0U; ch < 3U; ++ch)
    {
        uint16_t raw = raw_adc[s_board_spec.phase_adc_map[ch]];
        if (raw == 0U || raw >= s_board_spec.adc_full_scale)
        {
            saturated = true;
        }
        i_abc[ch] = ((float)raw - offsets->phase_offset_counts[ch]) * a_per_lsb *
                    (float)s_board_spec.phase_sign[ch];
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
    if (out_c == NULL || raw_adc < 50U || raw_adc > 4045U)
    {
        return false;
    }
    *out_c = 25.0f + ((float)raw_adc - 2048.0f) * 0.05f;
    return true;
}

bool Board_ConvertMotorTemp(uint16_t raw_adc, float *out_c)
{
    (void)raw_adc;
    (void)out_c;
    return false;
}
