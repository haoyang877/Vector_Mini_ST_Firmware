#include "safety_guard.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static uint32_t lowest_set_bit(uint32_t mask)
{
    return mask & (0U - mask);
}

void Safety_Init(SafetyGuard *guard, const SafetyLimits *limits)
{
    if (guard == NULL || limits == NULL)
    {
        return;
    }
    memset(guard, 0, sizeof(*guard));
    guard->limits = *limits;
}

uint32_t Safety_EvalFast(SafetyGuard *guard,
                         float ia_a,
                         float ib_a,
                         float ic_a,
                         float vbus_v,
                         float ibus_a,
                         bool sample_valid,
                         bool hw_bkin_active,
                         bool sensor_required,
                         bool sensor_valid)
{
    uint32_t tripped = FAULT_BIT_NONE;

    if (hw_bkin_active)
    {
        tripped |= FAULT_BIT_HW_OVERCURRENT;
    }

    if (!sample_valid || !isfinite(vbus_v) || !isfinite(ia_a) || !isfinite(ib_a) || !isfinite(ic_a))
    {
        tripped |= FAULT_BIT_SW_OVERCURRENT;
    }
    else
    {
        float peak_phase_a = fmaxf(fabsf(ia_a), fmaxf(fabsf(ib_a), fabsf(ic_a)));
        bool over_phase = peak_phase_a > guard->limits.max_phase_current_a;
        bool over_bus = isfinite(ibus_a) && (fabsf(ibus_a) > guard->limits.max_bus_current_a);
        if (over_phase || over_bus)
        {
            if (++guard->oc_debounce_ticks >= 2U)
            {
                tripped |= FAULT_BIT_SW_OVERCURRENT;
            }
        }
        else
        {
            guard->oc_debounce_ticks = 0U;
        }

        if (vbus_v > guard->limits.max_bus_voltage_v)
        {
            if (++guard->ov_debounce_ticks >= 3U)
            {
                tripped |= FAULT_BIT_OVERVOLTAGE;
            }
        }
        else
        {
            guard->ov_debounce_ticks = 0U;
        }

        if (vbus_v < guard->limits.min_bus_voltage_v)
        {
            if (++guard->uv_debounce_ticks >= 5U)
            {
                tripped |= FAULT_BIT_UNDERVOLTAGE;
            }
        }
        else
        {
            guard->uv_debounce_ticks = 0U;
        }
    }

    if (sensor_required && !sensor_valid)
    {
        tripped |= FAULT_BIT_ROTOR_SENSOR;
    }

    return tripped;
}

uint32_t Safety_EvalSlow(SafetyGuard *guard,
                         float iq_rms_a,
                         float dt_s,
                         float mosfet_temp_c,
                         float motor_temp_c,
                         bool motor_temp_valid,
                         bool in_run_state,
                         uint32_t now_ms,
                         float *out_derate_ratio)
{
    uint32_t tripped = FAULT_BIT_NONE;
    uint32_t warnings = FAULT_BIT_NONE;
    float derate = 1.0f;

    /* 1. I^2*t 绕组热积算：允许短时峰值力矩，持续超额定电流按时间常数累积并触发保护 */
    float rated = guard->limits.rated_current_a > 0.1f ? guard->limits.rated_current_a : 1.0f;
    float tau = guard->limits.thermal_tau_s > 0.5f ? guard->limits.thermal_tau_s : 20.0f;
    float load_sq = (iq_rms_a * iq_rms_a) / (rated * rated);
    float delta_energy = (load_sq - 1.0f) * (dt_s / tau);
    guard->i2t_energy = MathFast_Clamp(guard->i2t_energy + delta_energy, 0.0f, 1.5f);
    if (guard->i2t_energy >= 1.0f)
    {
        tripped |= FAULT_BIT_THERMAL_I2T;
    }
    else if (guard->i2t_energy >= 0.75f)
    {
        warnings |= FAULT_BIT_THERMAL_I2T;
        derate = fminf(derate, 1.0f - 2.0f * (guard->i2t_energy - 0.75f));
    }

    /* 2. MOSFET 功率管温度保护与线性降额 */
    if (isfinite(mosfet_temp_c))
    {
        if (mosfet_temp_c >= guard->limits.mosfet_fault_c)
        {
            tripped |= FAULT_BIT_MOSFET_OVERTEMP;
        }
        else if (mosfet_temp_c >= guard->limits.mosfet_warn_c)
        {
            warnings |= FAULT_BIT_MOSFET_OVERTEMP;
            float span = fmaxf(guard->limits.mosfet_fault_c - guard->limits.mosfet_warn_c, 1.0f);
            derate =
                fminf(derate, 1.0f - 0.5f * ((mosfet_temp_c - guard->limits.mosfet_warn_c) / span));
        }
    }

    /* 3. 电机绕组温度保护与线性降额 */
    if (motor_temp_valid && isfinite(motor_temp_c))
    {
        if (motor_temp_c >= guard->limits.motor_fault_c)
        {
            tripped |= FAULT_BIT_MOTOR_OVERTEMP;
        }
        else if (motor_temp_c >= guard->limits.motor_warn_c)
        {
            warnings |= FAULT_BIT_MOTOR_OVERTEMP;
            float span = fmaxf(guard->limits.motor_fault_c - guard->limits.motor_warn_c, 1.0f);
            derate =
                fminf(derate, 1.0f - 0.5f * ((motor_temp_c - guard->limits.motor_warn_c) / span));
        }
    }

    /* 4. 上位机通信看门狗（仅 RUN 态且配置超时 > 0 时生效） */
    if (in_run_state && guard->limits.comm_timeout_ms > 0U)
    {
        if (!guard->comm_watchdog_armed)
        {
            guard->last_comm_ms = now_ms;
            guard->comm_watchdog_armed = true;
        }
        else if ((uint32_t)(now_ms - guard->last_comm_ms) > guard->limits.comm_timeout_ms)
        {
            tripped |= FAULT_BIT_COMM_TIMEOUT;
        }
    }
    else
    {
        guard->comm_watchdog_armed = false;
    }

    guard->warning_bits = warnings;
    if (out_derate_ratio != NULL)
    {
        *out_derate_ratio = MathFast_Clamp(derate, 0.25f, 1.0f);
    }
    return tripped;
}

void Safety_FeedCommWatchdog(SafetyGuard *guard, uint32_t now_ms)
{
    if (guard != NULL)
    {
        guard->last_comm_ms = now_ms;
        guard->comm_watchdog_armed = true;
    }
}

void Safety_LatchAndFreeze(SafetyGuard *guard,
                           uint32_t fault_bits,
                           const FaultFreezeFrame *candidate)
{
    if (guard == NULL || fault_bits == FAULT_BIT_NONE)
    {
        return;
    }
    uint32_t mask = Mcu_CriticalEnter();
    bool is_first_fault = (guard->latched_faults == FAULT_BIT_NONE);
    guard->latched_faults |= fault_bits;
    if (is_first_fault && candidate != NULL)
    {
        FaultFreezeFrame frame = *candidate;
        frame.magic_version = FREEZE_FRAME_MAGIC_V1;
        frame.fault_mask = guard->latched_faults;
        frame.first_fault_bit = lowest_set_bit(fault_bits);
        frame.crc32 = 0U;
        frame.crc32 = MathFast_Crc32(&frame, offsetof(FaultFreezeFrame, crc32));
        guard->freeze_frame = frame;
        guard->freeze_valid = true;
    }
    Mcu_CriticalExit(mask);
}

FaultSeverity Safety_GetSeverity(uint32_t fault_bits)
{
    if (fault_bits == FAULT_BIT_NONE)
    {
        return FAULT_SEV_WARNING;
    }
    const uint32_t hard_kill_mask = FAULT_BIT_HW_OVERCURRENT | FAULT_BIT_SW_OVERCURRENT |
                                    FAULT_BIT_OVERVOLTAGE | FAULT_BIT_UNDERVOLTAGE |
                                    FAULT_BIT_MOSFET_OVERTEMP | FAULT_BIT_GATE_DRIVER |
                                    FAULT_BIT_ROTOR_SENSOR | FAULT_BIT_LOAD_COLLISION;
    if ((fault_bits & hard_kill_mask) != 0U)
    {
        return FAULT_SEV_HARD_KILL;
    }
    return FAULT_SEV_SOFT_STOP;
}

bool Safety_ReadFreezeFrame(const SafetyGuard *guard, FaultFreezeFrame *out)
{
    if (guard == NULL || out == NULL)
    {
        return false;
    }
    uint32_t mask = Mcu_CriticalEnter();
    bool valid = guard->freeze_valid;
    if (valid)
    {
        *out = guard->freeze_frame;
    }
    Mcu_CriticalExit(mask);
    return valid;
}

bool Safety_TryClearFaults(SafetyGuard *guard, uint32_t active_conditions)
{
    if (guard == NULL || active_conditions != FAULT_BIT_NONE)
    {
        return false;
    }
    uint32_t mask = Mcu_CriticalEnter();
    guard->latched_faults = FAULT_BIT_NONE;
    guard->ov_debounce_ticks = 0U;
    guard->uv_debounce_ticks = 0U;
    guard->oc_debounce_ticks = 0U;
    if (guard->i2t_energy >= 0.9f)
    {
        guard->i2t_energy = 0.5f;
    }
    Mcu_CriticalExit(mask);
    return true;
}
