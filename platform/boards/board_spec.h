#ifndef BOARD_SPEC_H
#define BOARD_SPEC_H

#include "platform_types.h"

/*
 * [维1] 硬件功率板契约：
 * - 与芯片解耦：同 MCU 换不同功率板只需新增一份 BoardSpec 常量描述与换算表。
 * - 不进用户参数区：既提供原始码→SI 物理量换算，也充当全系统安全硬钳位天花板。
 */

typedef enum
{
    CURRENT_TOPO_3SHUNT_LOWSIDE = 0, /* 三下桥电阻：高占空比自动两相重构第三相 */
    CURRENT_TOPO_2SHUNT_LOWSIDE = 1, /* 两下桥电阻：固定由 Ia + Ib + Ic = 0 重构第三相 */
    CURRENT_TOPO_3INLINE = 2,        /* 三相在线采样：全占空比有效 */
} CurrentSenseTopology;

typedef struct BoardSpec
{
    uint16_t board_id;
    uint8_t hw_revision;
    uint8_t axis_count; /* 1 = 单轴，2 = 双轴 */
    uint32_t max_pwm_freq_hz;
    uint16_t deadtime_ns;

    /* 电流采样前端 */
    CurrentSenseTopology current_topology;
    float adc_vref_v;
    uint16_t adc_full_scale; /* 4095 (12b) 或 65535 (16b) */
    float phase_shunt_ohm;
    float phase_amp_gain;
    int8_t phase_sign[3];       /* +1 / -1，适配运放反相 */
    uint8_t phase_adc_map[3];   /* 物理相序映射（0=A, 1=B, 2=C） */
    uint16_t offset_min_counts; /* 合法静态零偏下界 */
    uint16_t offset_max_counts; /* 合法静态零偏上界 */
    uint16_t offset_sample_target;
    float min_duty;
    float max_duty;
    float max_3shunt_duty; /* 超过此占空比启用两相重构第三相 */

    /* 母线、温度与硬件能力位（替代跨板 #ifdef） */
    float vbus_scale_v_per_lsb;
    float vbus_offset_v; /* 母线前端固定零偏补偿 (V) */
    bool has_ibus_sense;
    float ibus_scale_a_per_lsb;
    bool has_mosfet_temp;
    bool has_motor_temp;
    bool has_brake_resistor;
    bool has_smart_gate_driver;
    bool can_fd_capable;

    /* 板级硬件安全硬红线（任何电机/用户参数不得突破） */
    float abs_max_phase_current_a;
    float abs_max_bus_current_a;
    float abs_max_bus_voltage_v;
    float abs_min_bus_voltage_v;
    float abs_max_mosfet_temp_c;
    float brake_turn_on_v; /* 母线泄放开启电压 */
    float brake_full_on_v; /* 母线泄放全开电压 */
} BoardSpec;

/* 单拍换算后的 SI 物理量（Board 层 → Kernel 层唯一电气输入） */
typedef struct
{
    float ia_a;
    float ib_a;
    float ic_a;
    float vbus_v;
    float ibus_a; /* 无母线电流采样时为 NAN */
    bool valid;   /* ADC 饱和或原始码非法时为 false */
} BoardElectricalSample;

/* 单轴静态零偏采集状态（仅运行期使用，永不落盘） */
typedef struct
{
    float phase_offset_counts[3];
    float ibus_offset_counts;
    uint16_t sample_count;
    bool ready;
} BoardOffsetState;

const BoardSpec *Board_GetSpec(void);              /* [ATOMIC] */
PlatformStatus Board_PowerStageInit(uint8_t axis); /* [INIT] 初始化智能栅驱/引脚 */
uint32_t Board_ReadGateDriverFault(uint8_t axis);  /* [CTRL_ISR] 0=正常 */
void Board_ClearGateDriverFault(uint8_t axis);     /* [CTRL_ISR] */

void Board_ResetOffsets(BoardOffsetState *offsets); /* [INIT/CTRL_ISR] */
bool Board_AccumulateOffsets(uint8_t axis,
                             const uint16_t raw_adc[],
                             BoardOffsetState *offsets); /* [FAST_ISR] 仅关波态采集 */

void Board_ConvertElectrical(uint8_t axis,
                             const uint16_t raw_adc[],
                             const float last_duty[3],
                             const BoardOffsetState *offsets,
                             BoardElectricalSample *out); /* [FAST_ISR] */

float Board_ComputeBrakeResistorDuty(float vbus_v);           /* [FAST_ISR] 0.0..1.0 */
bool Board_ConvertMosfetTemp(uint16_t raw_adc, float *out_c); /* [CTRL_ISR] */
bool Board_ConvertMotorTemp(uint16_t raw_adc, float *out_c);  /* [CTRL_ISR] */

#endif /* BOARD_SPEC_H */
