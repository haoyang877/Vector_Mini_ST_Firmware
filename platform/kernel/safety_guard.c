#include "safety_guard.h"
#include "critical_section.h"
#include "math_fast.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define SAFETY_COLD PLAT_COLD_FUNC

#define SAFETY_I2T_WARN_LEVEL 0.75f /* 过载热降额起点，同时兼任 I2t 跳闸复归回差门限 */
#define SAFETY_I2T_TRIP_LEVEL 1.0f  /* 过载热跳闸与能量钳位上限（关波复归时长严格为 0.25*tau） */

static uint32_t lowest_set_bit(uint32_t mask)
{
    return mask & (0U - mask);
}

SAFETY_COLD void Safety_Init(SafetyGuard *guard, const SafetyLimits *limits)
{
    if (guard == NULL || limits == NULL)
    {
        return;
    }
    memset(guard, 0, sizeof(*guard));
    guard->limits = *limits;
}

PLAT_FAST_FUNC uint32_t Safety_EvalFast(SafetyGuard *guard,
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

    if (!sample_valid || !isfinite(vbus_v) || !isfinite(ia_a + ib_a + ic_a))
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

static SAFETY_COLD float eval_temp_channel(float temp_c,
                                           float warn_c,
                                           float fault_c,
                                           uint32_t fault_bit,
                                           uint32_t *tripped,
                                           uint32_t *warnings,
                                           float derate)
{
    if (!isfinite(temp_c))
    {
        return derate;
    }
    if (temp_c >= fault_c)
    {
        *tripped |= fault_bit;
    }
    else if (temp_c >= warn_c)
    {
        *warnings |= fault_bit;
        float span = fmaxf(fault_c - warn_c, 1.0f);
        derate = fminf(derate, 1.0f - 0.5f * ((temp_c - warn_c) / span));
    }
    return derate;
}

SAFETY_COLD uint32_t Safety_EvalSlow(SafetyGuard *guard,
                                     float i_rms_sq_a2,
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

    /* 1. I^2*t 绕组热积算（直收 id^2+iq^2，消除外环每拍 sqrtf 往返开销；能量钳于 [0, 1.0]） */
    float rated = guard->limits.rated_current_a > 0.1f ? guard->limits.rated_current_a : 1.0f;
    float tau = guard->limits.thermal_tau_s > 0.5f ? guard->limits.thermal_tau_s : 20.0f;
    float load_sq = fmaxf(i_rms_sq_a2, 0.0f) / (rated * rated);
    float delta_energy = (load_sq - 1.0f) * (dt_s / tau);
    guard->i2t_energy =
        MathFast_Clamp(guard->i2t_energy + delta_energy, 0.0f, SAFETY_I2T_TRIP_LEVEL);
    bool i2t_latched = ((guard->latched_faults & FAULT_BIT_THERMAL_I2T) != 0U);
    if (guard->i2t_energy >= SAFETY_I2T_TRIP_LEVEL ||
        (i2t_latched && guard->i2t_energy >= SAFETY_I2T_WARN_LEVEL))
    {
        tripped |= FAULT_BIT_THERMAL_I2T;
    }
    else if (guard->i2t_energy >= SAFETY_I2T_WARN_LEVEL)
    {
        warnings |= FAULT_BIT_THERMAL_I2T;
        derate = fminf(
            derate,
            1.0f - 0.5f * ((guard->i2t_energy - SAFETY_I2T_WARN_LEVEL) /
                           (SAFETY_I2T_TRIP_LEVEL - SAFETY_I2T_WARN_LEVEL)));
    }

    /* 2. MOSFET 功率管与电机绕组双温保护及线性降额 */
    derate = eval_temp_channel(mosfet_temp_c,
                               guard->limits.mosfet_warn_c,
                               guard->limits.mosfet_fault_c,
                               FAULT_BIT_MOSFET_OVERTEMP,
                               &tripped,
                               &warnings,
                               derate);
    if (motor_temp_valid)
    {
        derate = eval_temp_channel(motor_temp_c,
                                   guard->limits.motor_warn_c,
                                   guard->limits.motor_fault_c,
                                   FAULT_BIT_MOTOR_OVERTEMP,
                                   &tripped,
                                   &warnings,
                                   derate);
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

SAFETY_COLD void Safety_LatchAndFreeze(SafetyGuard *guard,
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
        FaultFreezeFrame *frame = &guard->freeze_frame;
        *frame = *candidate;
        frame->magic_version = FREEZE_FRAME_MAGIC_V1;
        frame->fault_mask = guard->latched_faults;
        frame->first_fault_bit = lowest_set_bit(fault_bits);
        frame->crc32 = 0U;
        frame->crc32 = MathFast_Crc32(frame, offsetof(FaultFreezeFrame, crc32));
        guard->freeze_valid = true;
    }
    Mcu_CriticalExit(mask);
}

SAFETY_COLD FaultSeverity Safety_GetSeverity(uint32_t fault_bits)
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

SAFETY_COLD bool Safety_ReadFreezeFrame(const SafetyGuard *guard, FaultFreezeFrame *out)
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

SAFETY_COLD bool Safety_TryClearFaults(SafetyGuard *guard, uint32_t active_conditions)
{
    if (guard == NULL || active_conditions != FAULT_BIT_NONE)
    {
        return false;
    }
    uint32_t mask = Mcu_CriticalEnter();
    /* 已锁存 I2t 故障须待绕组自然冷却至复归回差门限以下，严禁通过清故障篡改或削减热记忆 */
    if (((guard->latched_faults & FAULT_BIT_THERMAL_I2T) != 0U) &&
        guard->i2t_energy >= SAFETY_I2T_WARN_LEVEL)
    {
        Mcu_CriticalExit(mask);
        return false;
    }
    guard->latched_faults = FAULT_BIT_NONE;
    guard->ov_debounce_ticks = 0U;
    guard->uv_debounce_ticks = 0U;
    guard->oc_debounce_ticks = 0U;
    Mcu_CriticalExit(mask);
    return true;
}
