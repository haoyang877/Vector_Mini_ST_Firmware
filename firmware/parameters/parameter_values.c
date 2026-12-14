#include "parameter_values.h"
#include "can_bitrate.h"
#include "control_math.h"
#include "motor_axis_profile.h"

/* 精简参数读写与范围校验表；写入仅在停机独占前台调用，失败不改写原配置。 */
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "board_config.h"
#include "application_config.h"

enum
{
    FIELD_CHECK_NONE = 0U,
    FIELD_CHECK_POSITIVE = 1U,
    FIELD_CHECK_NONNEGATIVE = 2U,
    FIELD_BOUND_NONE = 0U,
    FIELD_BOUND_PI_KP = 1U,
    FIELD_BOUND_CURRENT_KI = 2U,
    FIELD_BOUND_SPEED_KI = 3U,
    FIELD_BOUND_POS_KP = 4U,
    FIELD_BOUND_POS_KD = 5U,
    FIELD_BOUND_SPEED = 6U,
    FIELD_BOUND_CURRENT = 7U,
    FIELD_BOUND_ACCEL = 8U,
    FIELD_BOUND_DECEL = 9U,
    FIELD_BOUND_POS_SPEED = 10U,
    FIELD_BOUND_FF = 11U
};

static const uint32_t s_scales[] = {1000U, 1000000U, 1000000000U};
static const float s_gain_max[] = {0.0f,
                                   PARAMETER_PI_KP_MAX,
                                   PARAMETER_CURRENT_KI_MAX,
                                   PARAMETER_SPEED_KI_MAX,
                                   CASCADE_POSITION_KP_MAX_PER_S,
                                   CASCADE_POSITION_KD_MAX};

typedef struct
{
    uint8_t id;
    uint8_t writable;
    uint8_t scale_index;
    uint8_t rule;
    uint16_t offset;
} ScalarField;

#define SCALE_INDEX(scale) ((scale) == 1000U ? 0U : (scale) == 1000000U ? 1U : 2U)
#define FIELD_RULE(check, bound) ((uint8_t)(((bound) << 4U) | (check)))
#define RO_F(id, field, scale, check)                                                              \
    {(id),                                                                                         \
     0U,                                                                                           \
     SCALE_INDEX(scale),                                                                           \
     FIELD_RULE((check), FIELD_BOUND_NONE),                                                        \
     (uint16_t)offsetof(MotorConfiguration, field)}
#define RW_F(id, field, scale, check, bound)                                                       \
    {(id),                                                                                         \
     1U,                                                                                           \
     SCALE_INDEX(scale),                                                                           \
     FIELD_RULE((check), (bound)),                                                                 \
     (uint16_t)offsetof(MotorConfiguration, field)}

static const ScalarField s_fields[] = {
    RW_F(1U, application.speed_limit_rad_s, 1000U, FIELD_CHECK_POSITIVE, FIELD_BOUND_SPEED),
    RW_F(2U, application.current_limit_a, 1000U, FIELD_CHECK_POSITIVE, FIELD_BOUND_CURRENT),
    RO_F(6U, model.motor_flux_wb, 1000000000U, FIELD_CHECK_POSITIVE),
    RO_F(7U, model.motor_phase_resistance_ohm, 1000000U, FIELD_CHECK_POSITIVE),
    RO_F(8U, model.motor_d_inductance_h, 1000000000U, FIELD_CHECK_POSITIVE),
    RO_F(9U, model.motor_q_inductance_h, 1000000000U, FIELD_CHECK_POSITIVE),
    RW_F(11U, model.id_kp, 1000U, FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_PI_KP),
    RW_F(12U, model.id_ki, 1000U, FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_CURRENT_KI),
    RW_F(13U, model.iq_kp, 1000U, FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_PI_KP),
    RW_F(14U, model.iq_ki, 1000U, FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_CURRENT_KI),
    RW_F(16U, application.speed_kp, 1000000U, FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_PI_KP),
    RW_F(17U, application.speed_ki, 1000000U, FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_SPEED_KI),
    RW_F(
        19U, application.speed_acceleration_rad_s2, 1000U, FIELD_CHECK_POSITIVE, FIELD_BOUND_ACCEL),
    RW_F(
        20U, application.speed_deceleration_rad_s2, 1000U, FIELD_CHECK_POSITIVE, FIELD_BOUND_DECEL),
    RW_F(21U, application.cascade_position_kp, 1000000U, FIELD_CHECK_NONE, FIELD_BOUND_POS_KP),
    RW_F(22U, application.cascade_position_kd, 1000000U, FIELD_CHECK_NONE, FIELD_BOUND_POS_KD),
    RW_F(23U,
         application.position_maximum_speed_rad_s,
         1000U,
         FIELD_CHECK_NONE,
         FIELD_BOUND_POS_SPEED),
    RW_F(24U, application.position_acceleration_rad_s2, 1000U, FIELD_CHECK_NONE, FIELD_BOUND_ACCEL),
    RW_F(25U, application.position_deceleration_rad_s2, 1000U, FIELD_CHECK_NONE, FIELD_BOUND_DECEL),
    RO_F(26U, application.position_error_window_rad, 1000U, FIELD_CHECK_NONE),
    RO_F(0x44U, device.phase_a_offset_counts, 1000U, FIELD_CHECK_NONE),
    RO_F(0x45U, device.phase_b_offset_counts, 1000U, FIELD_CHECK_NONE),
    RO_F(0x46U, device.phase_c_offset_counts, 1000U, FIELD_CHECK_NONE),
    RW_F(0x69U,
         application.speed_feedforward.gain_a_per_rad_s2,
         1000000U,
         FIELD_CHECK_NONE,
         FIELD_BOUND_FF),
    RW_F(0x6AU,
         application.speed_feedforward.acceleration_limit_rad_s2,
         1000U,
         FIELD_CHECK_NONE,
         FIELD_BOUND_FF),
    RW_F(0x6BU,
         application.speed_feedforward.jerk_limit_rad_s3,
         1000U,
         FIELD_CHECK_NONE,
         FIELD_BOUND_FF),
    RW_F(0x6CU,
         application.speed_feedforward.current_limit_a,
         1000U,
         FIELD_CHECK_NONE,
         FIELD_BOUND_FF),
};

bool ParameterValue_ConfigurationValid(const MotorConfiguration *configuration)
{
    if (configuration == NULL || !configuration->application.axis_profile_valid ||
        !SpeedFeedforward_IsValid(&configuration->application.speed_feedforward) ||
        configuration->model.motor_pole_pairs <= 0 ||
        !(configuration->application.current_limit_a <=
          CURRENT_SENSE_PROFILE_COMMAND_LIMIT_MAX_A) ||
        !isfinite(configuration->model.calibration_current_a) ||
        !(configuration->model.calibration_current_a > 0.0f &&
          configuration->model.calibration_current_a <= CURRENT_SENSE_PROFILE_CALIB_LIMIT_MAX_A))
    {
        return false;
    }
    for (unsigned i = 0U; i < sizeof(s_fields) / sizeof(s_fields[0]); ++i)
    {
        uint8_t check = s_fields[i].rule & 0x03U;
        if (check == FIELD_CHECK_NONE)
        {
            continue;
        }
        float value;
        memcpy(&value, (const uint8_t *)configuration + s_fields[i].offset, sizeof(value));
        if (!isfinite(value) || (check == FIELD_CHECK_NONNEGATIVE ? value < 0.0f : value <= 0.0f))
        {
            return false;
        }
    }
    return true;
}

static const ScalarField *find_field(uint8_t id)
{
    for (unsigned i = 0U; i < sizeof(s_fields) / sizeof(s_fields[0]); ++i)
    {
        if (s_fields[i].id == id)
        {
            return &s_fields[i];
        }
    }
    return NULL;
}

static ParameterStatus encode_float(float value, uint32_t scale, uint32_t *raw)
{
    float s = value * (float)scale;
    if (!isfinite(s) || fabsf(s) >= 2147483648.0f)
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    *raw = (uint32_t)Math_RoundInt(s);
    return PARAMETER_OK;
}

ParameterStatus ParameterValue_Read(const MotorConfiguration *configuration,
                                    uint8_t parameter_id,
                                    uint8_t *value_type,
                                    uint32_t *raw_value)
{
    if (configuration == NULL || value_type == NULL || raw_value == NULL)
    {
        return PARAMETER_BAD_FIELD;
    }
    const ScalarField *field = find_field(parameter_id);
    if (field != NULL)
    {
        float scaled_value;
        memcpy(&scaled_value, (const uint8_t *)configuration + field->offset, sizeof(scaled_value));
        *value_type = PARAMETER_VALUE_I32;
        return encode_float(scaled_value, s_scales[field->scale_index], raw_value);
    }
    *value_type = PARAMETER_VALUE_U32;
    switch (parameter_id)
    {
    case 3U:
        *raw_value = configuration->device.node_id;
        return PARAMETER_OK;
    case 4U:
        *raw_value = 1U;
        return PARAMETER_OK;
    case 5U:
        if (configuration->model.motor_pole_pairs <= 0)
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        *raw_value = (uint32_t)configuration->model.motor_pole_pairs;
        return PARAMETER_OK;
    case 10U:
        *value_type = PARAMETER_VALUE_I32;
        return encode_float((configuration->model.motor_d_inductance_h +
                             configuration->model.motor_q_inductance_h) *
                                0.5f,
                            1000000000U,
                            raw_value);
    case 0x40U:
        *raw_value = configuration->device.encoder.electrical_zero_q15;
        return PARAMETER_OK;
    case 0x41U:
        *raw_value = configuration->device.encoder.mechanical_zero_q15;
        return PARAMETER_OK;
    case 0x42U:
        *raw_value = configuration->device.encoder.reverse;
        return PARAMETER_OK;
    case 0x43U:
        *raw_value =
            (configuration->device.encoder.calib_flag & ENC_CALIB_ALL) == ENC_CALIB_ALL ? 1U : 0U;
        return PARAMETER_OK;
    case 0x4CU:
        *raw_value = CURRENT_SENSE_SHUNT_MILLIOHM;
        return PARAMETER_OK;
    case 0x4DU:
        *raw_value = configuration->configuration_confirmed ? 1U : 0U;
        return PARAMETER_OK;
    case 0x4EU:
        *raw_value = (uint32_t)configuration->configuration_source;
        return PARAMETER_OK;
    case 0x68U:
        *raw_value = configuration->application.speed_feedforward.enabled ? 1U : 0U;
        return PARAMETER_OK;
#if BSP_ENABLED_CAN_BITRATE_CONFIG
    case CAN_BITRATE_PARAMETER_ID:
        *raw_value = CanBitrate_Value(configuration->device.can_bitrate_profile);
        return PARAMETER_OK;
#endif
    default:
        return PARAMETER_UNSUPPORTED;
    }
}

static float speed_ceiling(const MotorConfiguration *configuration)
{
    float limit = configuration->application.speed_ceiling_rad_s;
    if (!isfinite(limit) || limit <= 0.0f)
    {
        return 0.0f;
    }
    if (configuration->preset == NULL && configuration->application.axis_profile.magic != 0U)
    {
        limit = fminf(limit, configuration->application.axis_profile.maximum_speed_rad_s);
    }
    return limit;
}

/* 处理 U32 类型的 CAN 波特率（0x71）、配置确认（0x4D）与速度前馈总开关（0x68）。 */
static ParameterStatus apply_u32_parameter(MotorConfiguration *configuration,
                                           uint8_t parameter_id,
                                           uint8_t value_type,
                                           uint32_t raw_value)
{
    if (value_type != PARAMETER_VALUE_U32)
    {
        return PARAMETER_BAD_FIELD;
    }
#if BSP_ENABLED_CAN_BITRATE_CONFIG
    if (parameter_id == CAN_BITRATE_PARAMETER_ID)
    {
        uint8_t profile = CanBitrate_Profile(raw_value);
        if (profile == UINT8_MAX)
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        configuration->device.can_bitrate_profile = profile;
        return PARAMETER_OK;
    }
#endif
    bool enable = raw_value == 1U;
    bool valid = parameter_id == 0x4DU
                     ? (!enable || ParameterValue_ConfigurationValid(configuration))
                     : SpeedFeedforward_IsValid(&configuration->application.speed_feedforward);
    if (raw_value > 1U || !valid)
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    if (parameter_id == 0x4DU)
    {
        configuration->configuration_confirmed = enable;
        configuration->configuration_source = MOTOR_CONFIGURATION_ACTIVE;
    }
    else
    {
        configuration->application.speed_feedforward.enabled = enable;
    }
    return PARAMETER_OK;
}

ParameterStatus ParameterValue_Apply(MotorConfiguration *configuration,
                                     uint8_t parameter_id,
                                     uint8_t value_type,
                                     uint32_t raw_value)
{
    if (configuration == NULL)
    {
        return PARAMETER_BAD_FIELD;
    }
    /* 路径 1：U32 特殊开关与波特率参数。 */
    if ((BSP_ENABLED_CAN_BITRATE_CONFIG && parameter_id == CAN_BITRATE_PARAMETER_ID) ||
        parameter_id == 0x4DU || parameter_id == 0x68U)
    {
        return apply_u32_parameter(configuration, parameter_id, value_type, raw_value);
    }
    const ScalarField *field = find_field(parameter_id);
    if (field == NULL)
    {
        /* 可读但不在可写标量表中的 ID（如节点号/极对数）统一返回 DENIED，未定义 ID 返回 UNSUPPORTED。 */
        uint8_t dummy_type;
        uint32_t dummy_value;
        return ParameterValue_Read(configuration, parameter_id, &dummy_type, &dummy_value) ==
                       PARAMETER_OK
                   ? PARAMETER_DENIED
                   : PARAMETER_UNSUPPORTED;
    }
    if (!field->writable)
    {
        return PARAMETER_DENIED;
    }
    if (value_type != PARAMETER_VALUE_I32)
    {
        return PARAMETER_BAD_FIELD;
    }
    int32_t signed_raw;
    memcpy(&signed_raw, &raw_value, sizeof(signed_raw));
    float scaled_value = (float)signed_raw / (float)s_scales[field->scale_index];
    uint8_t bound = field->rule >> 4U;

    /* 路径 2：速度前馈参数需在候选副本上整体通过交叉校验，避免半更新破坏一致性。 */
    if (bound == FIELD_BOUND_FF)
    {
        SpeedFeedforwardConfig candidate = configuration->application.speed_feedforward;
        size_t member_offset =
            field->offset - offsetof(MotorConfiguration, application.speed_feedforward);
        memcpy((uint8_t *)&candidate + member_offset, &scaled_value, sizeof(scaled_value));
        if (!SpeedFeedforward_IsValid(&candidate))
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        configuration->application.speed_feedforward = candidate;
        return PARAMETER_OK;
    }

    /* 路径 3：按规则表解析动态上限并提交标量浮点字段。 */
    float upper_limit = 0.0f;
    bool strictly_positive = true;
    switch (bound)
    {
    case FIELD_BOUND_PI_KP:
    case FIELD_BOUND_CURRENT_KI:
    case FIELD_BOUND_SPEED_KI:
    case FIELD_BOUND_POS_KP:
    case FIELD_BOUND_POS_KD:
        upper_limit = s_gain_max[bound];
        strictly_positive = false;
        break;
    case FIELD_BOUND_ACCEL:
    case FIELD_BOUND_DECEL:
        upper_limit = configuration->preset == NULL
                          ? PARAM_APP_POSITION_ACCEL_MAX_RAD_S2
                          : (bound == FIELD_BOUND_ACCEL
                                 ? configuration->preset->control->acceleration_rad_s2
                                 : configuration->preset->control->deceleration_rad_s2);
        /* 按 mrad/s² 整数四舍五入上限精确判界，允许回写读回的取整上限（如 Roll 3142），同时严格拒绝 +1 越界。 */
        if (signed_raw <= 0 || upper_limit <= 0.0f ||
            signed_raw > Math_RoundInt(upper_limit * 1000.0f))
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        scaled_value = fminf(scaled_value, upper_limit);
        break;
    case FIELD_BOUND_SPEED:
        upper_limit = speed_ceiling(configuration);
        break;
    case FIELD_BOUND_CURRENT:
        upper_limit = CURRENT_SENSE_PROFILE_COMMAND_LIMIT_MAX_A;
        if (configuration->preset != NULL)
        {
            upper_limit = fminf(upper_limit, configuration->preset->control->maximum_current_a);
        }
        break;
    case FIELD_BOUND_POS_SPEED:
        upper_limit =
            fminf(configuration->application.speed_limit_rad_s, speed_ceiling(configuration));
        if (configuration->application.axis_profile.magic != 0U)
        {
            upper_limit =
                fminf(upper_limit, configuration->application.axis_profile.maximum_speed_rad_s);
        }
        if (configuration->preset == NULL)
        {
            upper_limit = fminf(upper_limit, PARAM_APP_POSITION_RESTORE_SPEED_MAX_RAD_S);
        }
        break;
    default:
        return PARAMETER_DENIED;
    }
    if ((strictly_positive ? scaled_value <= 0.0f : scaled_value < 0.0f) ||
        scaled_value > upper_limit)
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    memcpy((uint8_t *)configuration + field->offset, &scaled_value, sizeof(scaled_value));
    if (bound == FIELD_BOUND_SPEED)
    {
        configuration->application.position_maximum_speed_rad_s =
            fminf(configuration->application.position_maximum_speed_rad_s, scaled_value);
    }
    return PARAMETER_OK;
}
