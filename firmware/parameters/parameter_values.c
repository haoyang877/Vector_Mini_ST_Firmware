#include "parameter_values.h"
#include "can_bitrate.h"
#include "motor_axis_profile.h"
#include "scaled_integer.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "board_config.h"
#include "application_config.h"

/* 单一标量元数据表：合并缩放、权限、配置合法性校验标志与固定增益上界索引。 */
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
    FIELD_BOUND_POS_KD = 5U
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
    uint8_t access;
    uint8_t scale_index;
    uint8_t rule; /* 低 2 位为配置校验标志，高 4 位为固定增益上界索引。 */
    uint16_t offset;
} ScalarField;

#define SCALE_INDEX(scale) ((scale) == 1000U ? 0U : (scale) == 1000000U ? 1U : 2U)
#define FIELD_RULE(check, bound) ((uint8_t)(((bound) << 4U) | (check)))
#define READ_FIELD(id, field, scale)                                                               \
    (id), PARAMETER_ACCESS_READ, SCALE_INDEX(scale), offsetof(MotorConfiguration, field)
#define WRITE_FIELD(id, field, scale)                                                              \
    (id), PARAMETER_ACCESS_READ | PARAMETER_ACCESS_WRITE_IDLE, SCALE_INDEX(scale),                 \
        offsetof(MotorConfiguration, field)
#define CAL_FIELD(id, field, scale)                                                                \
    (id), PARAMETER_ACCESS_READ | PARAMETER_ACCESS_CALIBRATION, SCALE_INDEX(scale),                \
        offsetof(MotorConfiguration, field)

/* 保持三参数宏形式与共享参数目录契约一致，附加单事实源校验/上界元数据。 */
#define SCALAR_ENTRY(id_val, access_val, scale_idx, offset_val, check, bound)                      \
    {(id_val), (access_val), (scale_idx), FIELD_RULE((check), (bound)), (uint16_t)(offset_val)}
#define SPEC(macro_call, check, bound) SCALAR_ENTRY(macro_call, check, bound)

static const ScalarField s_fields[] = {
    SPEC(WRITE_FIELD(1U, application.speed_limit_rad_s, 1000U),
         FIELD_CHECK_POSITIVE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(2U, application.current_limit_a, 1000U),
         FIELD_CHECK_POSITIVE,
         FIELD_BOUND_NONE),
    SPEC(READ_FIELD(6U, model.motor_flux_wb, 1000000000U), FIELD_CHECK_POSITIVE, FIELD_BOUND_NONE),
    SPEC(READ_FIELD(7U, model.motor_phase_resistance_ohm, 1000000U),
         FIELD_CHECK_POSITIVE,
         FIELD_BOUND_NONE),
    SPEC(READ_FIELD(8U, model.motor_d_inductance_h, 1000000000U),
         FIELD_CHECK_POSITIVE,
         FIELD_BOUND_NONE),
    SPEC(READ_FIELD(9U, model.motor_q_inductance_h, 1000000000U),
         FIELD_CHECK_POSITIVE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(11U, model.id_kp, 1000U), FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_PI_KP),
    SPEC(WRITE_FIELD(12U, model.id_ki, 1000U), FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_CURRENT_KI),
    SPEC(WRITE_FIELD(13U, model.iq_kp, 1000U), FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_PI_KP),
    SPEC(WRITE_FIELD(14U, model.iq_ki, 1000U), FIELD_CHECK_NONNEGATIVE, FIELD_BOUND_CURRENT_KI),
    SPEC(WRITE_FIELD(16U, application.speed_kp, 1000000U),
         FIELD_CHECK_NONNEGATIVE,
         FIELD_BOUND_PI_KP),
    SPEC(WRITE_FIELD(17U, application.speed_ki, 1000000U),
         FIELD_CHECK_NONNEGATIVE,
         FIELD_BOUND_SPEED_KI),
    SPEC(WRITE_FIELD(19U, application.speed_acceleration_rad_s2, 1000U),
         FIELD_CHECK_POSITIVE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(20U, application.speed_deceleration_rad_s2, 1000U),
         FIELD_CHECK_POSITIVE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(21U, application.cascade_position_kp, 1000000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_POS_KP),
    SPEC(WRITE_FIELD(22U, application.cascade_position_kd, 1000000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_POS_KD),
    SPEC(WRITE_FIELD(23U, application.position_maximum_speed_rad_s, 1000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(24U, application.position_acceleration_rad_s2, 1000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(25U, application.position_deceleration_rad_s2, 1000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
    SPEC(READ_FIELD(26U, application.position_error_window_rad, 1000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
    SPEC(CAL_FIELD(0x44U, device.phase_a_offset_counts, 1000U), FIELD_CHECK_NONE, FIELD_BOUND_NONE),
    SPEC(CAL_FIELD(0x45U, device.phase_b_offset_counts, 1000U), FIELD_CHECK_NONE, FIELD_BOUND_NONE),
    SPEC(CAL_FIELD(0x46U, device.phase_c_offset_counts, 1000U), FIELD_CHECK_NONE, FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(0x69U, application.speed_feedforward.gain_a_per_rad_s2, 1000000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(0x6AU, application.speed_feedforward.acceleration_limit_rad_s2, 1000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(0x6BU, application.speed_feedforward.jerk_limit_rad_s3, 1000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
    SPEC(WRITE_FIELD(0x6CU, application.speed_feedforward.current_limit_a, 1000U),
         FIELD_CHECK_NONE,
         FIELD_BOUND_NONE),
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

/* 返回的描述符属于只读常量表，不含可变控制对象地址。 */
static const ScalarField *find_field(uint8_t id)
{
    for (unsigned index = 0U; index < sizeof(s_fields) / sizeof(s_fields[0]); ++index)
    {
        if (s_fields[index].id == id)
        {
            return &s_fields[index];
        }
    }
    return NULL;
}

/* 参数端点只接受精确半值；遥测编码另保留最小值作为无效哨兵。 */
static ParameterStatus encode_float(float value, uint32_t scale, uint32_t *raw)
{
    ScaledInteger rounded;
    if (!ScaledInteger_Round(value, scale, &rounded))
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    uint32_t limit = rounded.negative ? 0x80000000U : 0x7fffffffU;
    if (rounded.magnitude > limit || (rounded.magnitude == limit && !rounded.exact_half))
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    *raw = rounded.negative ? 0U - rounded.magnitude : rounded.magnitude;
    return PARAMETER_OK;
}

static ParameterStatus read_discrete_parameter(const MotorConfiguration *configuration,
                                               uint32_t revision,
                                               uint8_t parameter_id,
                                               ParameterValue *candidate)
{
    switch (parameter_id)
    {
    case 0U:
        candidate->raw_value = revision;
        break;
    case 3U:
        candidate->raw_value = configuration->device.node_id;
        break;
    case 4U:
        candidate->raw_value = 1U;
        break;
    case 5U:
        if (configuration->model.motor_pole_pairs <= 0)
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        candidate->raw_value = (uint32_t)configuration->model.motor_pole_pairs;
        break;
    case 10U:
        candidate->value_type = PARAMETER_VALUE_I32;
        if (encode_float((configuration->model.motor_d_inductance_h +
                          configuration->model.motor_q_inductance_h) *
                             0.5f,
                         1000000000.0f,
                         &candidate->raw_value) != PARAMETER_OK)
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        break;
    case 0x40U:
        candidate->raw_value = configuration->device.encoder.electrical_zero_q15;
        break;
    case 0x41U:
        candidate->raw_value = configuration->device.encoder.mechanical_zero_q15;
        break;
    case 0x42U:
        candidate->raw_value = configuration->device.encoder.reverse;
        break;
    case 0x43U:
        /* 参数目录定义的是完整有效布尔值，不能把部分标志 0x01 解释为有效。 */
        candidate->raw_value =
            (configuration->device.encoder.calib_flag & ENC_CALIB_ALL) == ENC_CALIB_ALL ? 1U : 0U;
        break;
    case 0x4CU:
        candidate->raw_value = CURRENT_SENSE_SHUNT_MILLIOHM;
        break;
    case 0x4DU:
        candidate->raw_value = configuration->configuration_confirmed ? 1U : 0U;
        candidate->access |= PARAMETER_ACCESS_WRITE_IDLE;
        break;
#if BSP_ENABLED_CAN_BITRATE_CONFIG
    case 0x71U:
        candidate->raw_value = CanBitrate_Value(configuration->device.can_bitrate_profile);
        candidate->access |= PARAMETER_ACCESS_WRITE_IDLE;
        break;
#endif
    case 0x4EU:
        candidate->raw_value = (uint32_t)configuration->configuration_source;
        break;
    case 0x68U:
        candidate->raw_value = configuration->application.speed_feedforward.enabled ? 1U : 0U;
        candidate->access |= PARAMETER_ACCESS_WRITE_IDLE;
        break;
    default:
        return PARAMETER_UNSUPPORTED;
    }
    if (parameter_id >= 0x40U && parameter_id <= 0x4BU)
    {
        candidate->access |= PARAMETER_ACCESS_CALIBRATION;
    }
    return PARAMETER_OK;
}

ParameterStatus ParameterValue_Read(const MotorConfiguration *configuration,
                                    uint32_t revision,
                                    uint8_t parameter_id,
                                    ParameterValue *value)
{
    if (value == NULL)
    {
        return PARAMETER_INVALID_ARGUMENT;
    }
    *value = (ParameterValue){0};
    if (configuration == NULL)
    {
        return PARAMETER_INVALID_ARGUMENT;
    }
    ParameterValue candidate = {
        parameter_id, PARAMETER_VALUE_U32, PARAMETER_ACCESS_READ, 0U, revision, 0U};
    const ScalarField *field = find_field(parameter_id);
    if (field != NULL)
    {
        float si_value;
        memcpy(&si_value, (const uint8_t *)configuration + field->offset, sizeof(si_value));
        ParameterStatus status =
            encode_float(si_value, s_scales[field->scale_index], &candidate.raw_value);
        if (status != PARAMETER_OK)
        {
            return status;
        }
        candidate.value_type = PARAMETER_VALUE_I32;
        candidate.access = field->access;
    }
    else
    {
        ParameterStatus status =
            read_discrete_parameter(configuration, revision, parameter_id, &candidate);
        if (status != PARAMETER_OK)
        {
            return status;
        }
    }
    *value = candidate;
    return PARAMETER_OK;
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

static bool decode_scalar(const MotorConfiguration *configuration,
                          const ScalarField *field,
                          uint32_t raw,
                          float *value)
{
    uint32_t scale = s_scales[field->scale_index];
    int32_t signed_raw;
    memcpy(&signed_raw, &raw, sizeof(signed_raw));
    *value = (float)signed_raw / (float)scale;
    if (field->id != 19U && field->id != 20U && field->id != 24U && field->id != 25U)
    {
        return true;
    }

    float maximum = PARAM_APP_POSITION_ACCEL_MAX_RAD_S2;
    if (configuration->preset != NULL)
    {
        maximum = field->id == 19U || field->id == 24U
                      ? configuration->preset->control.acceleration_rad_s2
                      : configuration->preset->control.deceleration_rad_s2;
    }
    uint32_t encoded_maximum;
    if (signed_raw <= 0 || maximum <= 0.0f ||
        encode_float(maximum, scale, &encoded_maximum) != PARAMETER_OK || raw > encoded_maximum)
    {
        return false;
    }
    if (*value > maximum)
    {
        /* 产品上限向上舍入时，仅读回的那一档映射到原始物理上限。 */
        *value = maximum;
    }
    return true;
}

bool ParameterValue_MatchesRequest(const MotorConfiguration *configuration,
                                   const ParameterWriteRequest *request)
{
    if (request->parameter_id == CAN_BITRATE_PARAMETER_ID)
    {
        return BSP_ENABLED_CAN_BITRATE_CONFIG && request->value_type == PARAMETER_VALUE_U32 &&
               request->raw_value == CanBitrate_Value(configuration->device.can_bitrate_profile);
    }
    if (request->parameter_id == 0x4DU || request->parameter_id == 0x68U)
    {
        bool active = request->parameter_id == 0x4DU
                          ? configuration->configuration_confirmed
                          : configuration->application.speed_feedforward.enabled;
        return request->value_type == PARAMETER_VALUE_U32 && request->raw_value <= 1U &&
               active == (request->raw_value == 1U);
    }
    const ScalarField *field = find_field(request->parameter_id);
    if (field == NULL || request->value_type != PARAMETER_VALUE_I32)
    {
        return false;
    }
    float current, decoded;
    memcpy(&current, (const uint8_t *)configuration + field->offset, sizeof(current));
    return decode_scalar(configuration, field, request->raw_value, &decoded) && current == decoded;
}

static bool is_read_only_parameter_id(uint8_t id)
{
    static const uint8_t s_read_only_ids[] = {
        0U, 3U, 4U, 5U, 10U, 0x40U, 0x41U, 0x42U, 0x43U, 0x4BU, 0x4CU, 0x4EU, 0x4FU, 0x50U, 0x51U};
    return memchr(s_read_only_ids, id, sizeof(s_read_only_ids)) != NULL;
}

static ParameterStatus apply_discrete_parameter(MotorConfiguration *configuration,
                                                const ParameterWriteRequest *request)
{
    uint8_t id = request->parameter_id;
    if (request->value_type != PARAMETER_VALUE_U32)
    {
        return PARAMETER_BAD_TYPE;
    }
    if (BSP_ENABLED_CAN_BITRATE_CONFIG && id == CAN_BITRATE_PARAMETER_ID)
    {
        uint8_t profile = CanBitrate_Profile(request->raw_value);
        if (profile == UINT8_MAX)
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        configuration->device.can_bitrate_profile = profile;
        return PARAMETER_OK;
    }
    bool enable = request->raw_value == 1U;
    bool valid = id == 0x4DU
                     ? (!enable || ParameterValue_ConfigurationValid(configuration))
                     : SpeedFeedforward_IsValid(&configuration->application.speed_feedforward);
    if (request->raw_value > 1U || !valid)
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    if (id == 0x4DU)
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

static ParameterStatus
apply_scalar_parameter(MotorConfiguration *configuration, const ScalarField *field, float si_value)
{
    uint8_t id = field->id;
    if (id >= 0x69U && id <= 0x6CU)
    {
        SpeedFeedforwardConfig candidate = configuration->application.speed_feedforward;
        size_t offset = field->offset - offsetof(MotorConfiguration, application.speed_feedforward);
        memcpy((uint8_t *)&candidate + offset, &si_value, sizeof(si_value));
        if (!SpeedFeedforward_IsValid(&candidate))
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        configuration->application.speed_feedforward = candidate;
        return PARAMETER_OK;
    }
    uint8_t bound = field->rule >> 4U;
    if (bound != FIELD_BOUND_NONE)
    {
        if (si_value < 0.0f || si_value > s_gain_max[bound])
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        memcpy((uint8_t *)configuration + field->offset, &si_value, sizeof(si_value));
        return PARAMETER_OK;
    }
    switch (id)
    {
    case 19U:
    case 20U:
    case 24U:
    case 25U:
        memcpy((uint8_t *)configuration + field->offset, &si_value, sizeof(si_value));
        return PARAMETER_OK;
    case 1U:
        if (si_value <= 0.0f || si_value > speed_ceiling(configuration))
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        configuration->application.speed_limit_rad_s = si_value;
        configuration->application.position_maximum_speed_rad_s =
            fminf(configuration->application.position_maximum_speed_rad_s, si_value);
        return PARAMETER_OK;
    case 2U:
    {
        float limit = CURRENT_SENSE_PROFILE_COMMAND_LIMIT_MAX_A;
        if (configuration->application.axis_profile.magic == MOTOR_AXIS_PROFILE_NUMERIC_MAGIC)
        {
            MotorJointControlConfig config;
            if (!MotorAxisProfile_Resolve(&configuration->application.axis_profile, &config))
            {
                return PARAMETER_OUT_OF_RANGE;
            }
            limit = fminf(limit, config.maximum_current_a);
        }
        if (si_value <= 0.0f || si_value > limit)
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        configuration->application.current_limit_a = si_value;
        return PARAMETER_OK;
    }
    case 23U:
        if (si_value <= 0.0f || si_value > configuration->application.speed_limit_rad_s ||
            si_value > speed_ceiling(configuration) ||
            (configuration->application.axis_profile.magic != 0U &&
             si_value > configuration->application.axis_profile.maximum_speed_rad_s) ||
            (configuration->preset == NULL &&
             si_value > PARAM_APP_POSITION_RESTORE_SPEED_MAX_RAD_S))
        {
            return PARAMETER_OUT_OF_RANGE;
        }
        configuration->application.position_maximum_speed_rad_s = si_value;
        return PARAMETER_OK;
    default:
        return PARAMETER_READ_ONLY;
    }
}

ParameterStatus ParameterValue_Apply(MotorConfiguration *configuration,
                                     const ParameterWriteRequest *request)
{
    if (configuration == NULL || request == NULL)
    {
        return PARAMETER_INVALID_ARGUMENT;
    }
    uint8_t id = request->parameter_id;
    if ((BSP_ENABLED_CAN_BITRATE_CONFIG && id == CAN_BITRATE_PARAMETER_ID) || id == 0x4DU ||
        id == 0x68U)
    {
        return apply_discrete_parameter(configuration, request);
    }
    const ScalarField *field = find_field(id);
    if (field == NULL)
    {
        return is_read_only_parameter_id(id) ? PARAMETER_READ_ONLY : PARAMETER_UNSUPPORTED;
    }
    if ((field->access & PARAMETER_ACCESS_WRITE_IDLE) == 0U)
    {
        return PARAMETER_READ_ONLY;
    }
    if (request->value_type != PARAMETER_VALUE_I32)
    {
        return PARAMETER_BAD_TYPE;
    }
    float si_value;
    if (!decode_scalar(configuration, field, request->raw_value, &si_value))
    {
        return PARAMETER_OUT_OF_RANGE;
    }
    return apply_scalar_parameter(configuration, field, si_value);
}
