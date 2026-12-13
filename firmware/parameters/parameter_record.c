#include "parameter_record.h"
#include "can_bitrate.h"

#include <math.h>
#include <string.h>
#include <stddef.h>
#include "crc32.h"
#include "parameter_values.h"
#include "motor_sensing.h"

/* 参数读写与默认值：限值取自平台感测契约，数值换算不访问硬件。 */
#include "motor_axis_profile.h"
#include "application_config.h"
#include "control_math.h"

static uint32_t record_crc(const void *record, uint32_t bytes)
{
    uint32_t offset = (uint32_t)offsetof(InterfaceParam, record_crc32);
    uint32_t crc = Crc32_Compute(record, offset, 0U);
    uint32_t tail = offset + sizeof(uint32_t);
    return Crc32_Compute((const uint8_t *)record + tail, bytes - tail, crc);
}

uint32_t ParameterRecord_RecordCrc(const InterfaceParam *param)
{
    return record_crc(param, sizeof(*param));
}

typedef char
    Schema14Layout[(offsetof(InterfaceParam, can_bitrate_record) == CAN_BITRATE_RECORD_OFFSET &&
                    offsetof(InterfaceParam, record_crc32) == CAN_BITRATE_RECORD_CRC_OFFSET &&
                    sizeof(InterfaceParam) == CAN_BITRATE_BASE_RECORD_BYTES &&
                    offsetof(InterfaceParam, hall_sin_off_counts) == 2188U &&
                    offsetof(InterfaceParam, hall_tag_status) == 2204U &&
                    offsetof(InterfaceParam, reserved) == 2240U &&
                    offsetof(InterfaceParam, speed_feedforward_enabled) == 2268U &&
                    sizeof(InterfaceParam) == 2288U)
                       ? 1
                       : -1];

/* 高24位识别 Hall v1，低字节 bit7 成功、bit0..6 为标定故障。旧槽为0/1。 */
#define PARAM_HALL_V1 0x48410100U
#define PARAM_HALL_SUCCESS 0x80U

void ParameterRecord_StoreLinearHall(InterfaceParam *param, const LinearHall *hall)
{
    if (!hall->calibration_success && hall->calibration_faults == 0U)
    {
        return;
    }
    param->hall_sin_off_counts = hall->sin_off_counts;
    param->hall_cos_off_counts = hall->cos_off_counts;
    param->hall_sin_amp = hall->sin_amp;
    param->hall_cos_amp = hall->cos_amp;
    param->hall_tag_status = PARAM_HALL_V1 | hall->calibration_faults |
                             (hall->calibration_success ? PARAM_HALL_SUCCESS : 0U);
    param->record_crc32 = ParameterRecord_RecordCrc(param);
}

void ParameterRecord_RestoreLinearHall(const InterfaceParam *param, LinearHall *hall)
{
    uint32_t status = param->hall_tag_status;
    bool success = (status & PARAM_HALL_SUCCESS) != 0U;
    uint8_t faults = (uint8_t)(status & 0x7fU);
    if ((status & 0xffffff00U) != PARAM_HALL_V1 || success != (faults == 0U) ||
        !LinearHall_CoefficientsInRange(param->hall_sin_off_counts, param->hall_sin_amp) ||
        !LinearHall_CoefficientsInRange(param->hall_cos_off_counts, param->hall_cos_amp))
    {
        return;
    }
    hall->sin_off_counts = param->hall_sin_off_counts;
    hall->cos_off_counts = param->hall_cos_off_counts;
    hall->sin_amp = param->hall_sin_amp;
    hall->cos_amp = param->hall_cos_amp;
    hall->calibration_success = success;
    hall->calibration_faults = faults;
}

/* OEN1 兼容读取；OEN2 为128点，OEN3 将1024点表与输出相位整体保存。 */
#define PARAM_OUTPUT_ENCODER_V1 0x314e454fU
#define PARAM_OUTPUT_ENCODER_V2 0x324e454fU
typedef char OutputEncoderLayout[(sizeof(OutputEncoderRecord) == 2084U &&
                                  offsetof(OutputEncoderRecord, hall_lut_status) == 28U &&
                                  offsetof(OutputEncoderRecord, crc32) == 2080U &&
                                  offsetof(MotorAxisRecord, output) == 2288U &&
                                  sizeof(MotorAxisRecord) == 4372U)
                                     ? 1
                                     : -1];

void ParameterRecord_StoreOutputEncoder(MotorAxisRecord *record,
                                        const OutputEncoder *encoder,
                                        const LinearHall *hall)
{
    /* 维护区由前台独占；原位编码，避免完整OEN3记录成为栈临时量。 */
    memset(&record->output, 0, sizeof(record->output));
    record->output.magic = PARAM_OUTPUT_ENCODER_V3;
    record->output.motor_crc32 = record->motor.record_crc32;
    record->output.params = encoder->params;
    if (hall != NULL)
    {
        record->output.hall_lut_status = hall->lut_status;
        memcpy(record->output.hall_lut_q15, hall->lut_q15, sizeof(hall->lut_q15));
    }
    record->output.crc32 = Crc32_Compute(&record->output, offsetof(OutputEncoderRecord, crc32), 0U);
}

bool ParameterRecord_RestoreOutputEncoder(const MotorAxisRecord *record,
                                          OutputEncoder *encoder,
                                          LinearHall *hall)
{
    const OutputEncoderRecord *r = &record->output;
    const OutputEncoderParams *p = &r->params;
    bool legacy = r->magic == PARAM_OUTPUT_ENCODER_V1;
    bool small = r->magic == PARAM_OUTPUT_ENCODER_V2;
    uint32_t bytes = legacy ? 28U : small ? 288U : (uint32_t)offsetof(OutputEncoderRecord, crc32);
    uint32_t crc;
    memcpy(&crc, (const uint8_t *)r + bytes, sizeof(crc));
    if ((!legacy && !small && r->magic != PARAM_OUTPUT_ENCODER_V3) ||
        r->motor_crc32 != record->motor.record_crc32 || crc != Crc32_Compute(r, bytes, 0U) ||
        p->gear_ratio != encoder->params.gear_ratio || p->gear_ratio < 1.0f ||
        p->gear_ratio != floorf(p->gear_ratio) || !isfinite(p->phase_rad) ||
        fabsf(p->phase_rad) > _PI || !isfinite(p->zero_rad) || p->zero_rad < 0.0f ||
        p->zero_rad >= _2PI || (p->direction != 1 && p->direction != -1) ||
        ((p->status & 0x7fU) > OUTPUT_ENCODER_CAL_RELATION) || (p->status & ~0x183U) != 0U ||
        ((p->status & OUTPUT_ENCODER_CAL_OK) != 0U && (p->status & 0x7fU) != 0U))
    {
        return false;
    }
    if (!legacy && (r->hall_lut_status != 0U && r->hall_lut_status != LINEAR_HALL_LUT_OK &&
                    r->hall_lut_status != LINEAR_HALL_LUT_COVERAGE &&
                    r->hall_lut_status != LINEAR_HALL_LUT_MAPPING))
    {
        return false;
    }
    if (!legacy && r->hall_lut_status == LINEAR_HALL_LUT_OK)
    {
        if (hall == NULL || !hall->calibration_success)
        {
            return false;
        }
        if (small)
        {
            for (unsigned i = 0U; i < 128U; ++i)
            {
                /* 展开后的八个子段仍须各至少一个Q15计数。 */
                if (512 + r->hall_lut_q15[(i + 1U) & 127U] - r->hall_lut_q15[i] < 8)
                {
                    return false;
                }
            }
        }
        else if (!LinearHall_LutIsMonotonic(r->hall_lut_q15))
        {
            return false;
        }
    }
    if (hall != NULL)
    {
        hall->lut_status = legacy ? 0U : r->hall_lut_status;
        memset(hall->lut_q15, 0, sizeof(hall->lut_q15));
        if (hall->lut_status == LINEAR_HALL_LUT_OK)
        {
            if (small)
            {
                for (unsigned i = 0U; i < LINEAR_HALL_LUT_SIZE; ++i)
                {
                    int32_t a = r->hall_lut_q15[i >> 3U];
                    int32_t b = r->hall_lut_q15[((i >> 3U) + 1U) & 127U];
                    hall->lut_q15[i] = (int16_t)(a + (b - a) * (int32_t)(i & 7U) / 8);
                }
            }
            else
            {
                memcpy(hall->lut_q15, r->hall_lut_q15, sizeof(hall->lut_q15));
            }
        }
    }
    encoder->params = *p;
    return true;
}

/* 应用包络来自编译配置；有效轴记录只收窄，通信地址不参与控制限值。 */
static float application_speed_ceiling_rad_s(const MotorAxisProfile *profile, bool valid)
{
    float limit = PARAM_APP_SPEED_CEILING_RAD_S;
    if (valid && profile->magic != 0U && isfinite(profile->maximum_speed_rad_s) &&
        profile->maximum_speed_rad_s > 0.0f)
    {
        limit = fminf(limit, profile->maximum_speed_rad_s);
    }
    return limit;
}

typedef struct
{
    uint16_t cfg_offset;
    uint16_t rec_offset;
    float default_value;
} FloatRecordField;

#define FLOAT_FIELD(cfg_field, rec_field, def_val)                                                 \
    {(uint16_t)offsetof(MotorConfiguration, cfg_field),                                            \
     (uint16_t)offsetof(InterfaceParam, rec_field),                                                \
     (def_val)}

/* 单一事实源：前 7 项为下载时原样拷贝的设备偏置与电机基础模型，其余 20 项为可覆盖/限幅控制参数。 */
static const FloatRecordField s_float_fields[] = {
    FLOAT_FIELD(device.phase_a_offset_counts, currentoffset_a, PARAM_HW_CURRENT_OFFSET_A_COUNTS),
    FLOAT_FIELD(device.phase_b_offset_counts, currentoffset_b, PARAM_HW_CURRENT_OFFSET_B_COUNTS),
    FLOAT_FIELD(device.phase_c_offset_counts, currentoffset_c, PARAM_HW_CURRENT_OFFSET_C_COUNTS),
    FLOAT_FIELD(model.motor_phase_resistance_ohm,
                motor_phase_resistance_ohm,
                PARAM_MOTOR_PHASE_RESISTANCE_OHM),
    FLOAT_FIELD(model.motor_d_inductance_h, motor_d_inductance_h, PARAM_MOTOR_D_INDUCTANCE_H),
    FLOAT_FIELD(model.motor_q_inductance_h, motor_q_inductance_h, PARAM_MOTOR_Q_INDUCTANCE_H),
    FLOAT_FIELD(model.motor_flux_wb, motor_flux_wb, PARAM_MOTOR_FLUX_WB),
    FLOAT_FIELD(model.calibration_current_a, calibration_current_a, PARAM_MOTOR_CALIB_CURRENT_A),
    FLOAT_FIELD(model.id_kp, id_kp, PARAM_MOTOR_DEFAULT_ID_KP),
    FLOAT_FIELD(model.id_ki, id_ki, PARAM_MOTOR_DEFAULT_ID_KI),
    FLOAT_FIELD(model.iq_kp, iq_kp, PARAM_MOTOR_DEFAULT_IQ_KP),
    FLOAT_FIELD(model.iq_ki, iq_ki, PARAM_MOTOR_DEFAULT_IQ_KI),
    FLOAT_FIELD(application.current_limit_a, current_limit_a, PARAM_APP_DEFAULT_CURRENT_LIMIT_A),
    FLOAT_FIELD(
        application.speed_limit_rad_s, speed_limit_rad_s, PARAM_APP_DEFAULT_SPEED_LIMIT_RAD_S),
    FLOAT_FIELD(application.speed_acceleration_rad_s2,
                speed_acceleration_rad_s2,
                PARAM_APP_SPEED_ACCEL_RAD_S2),
    FLOAT_FIELD(application.speed_deceleration_rad_s2,
                speed_deceleration_rad_s2,
                PARAM_APP_SPEED_DECEL_RAD_S2),
    FLOAT_FIELD(application.speed_kp, speed_kp, PARAM_APP_SPEED_KP),
    FLOAT_FIELD(application.speed_ki, speed_ki, PARAM_APP_SPEED_KI),
    FLOAT_FIELD(application.position_acceleration_rad_s2,
                position_acceleration_rad_s2,
                PARAM_APP_POSITION_ACCEL_RAD_S2),
    FLOAT_FIELD(application.position_deceleration_rad_s2,
                position_deceleration_rad_s2,
                PARAM_APP_POSITION_DECEL_RAD_S2),
    FLOAT_FIELD(application.position_maximum_speed_rad_s,
                position_maximum_speed_rad_s,
                PARAM_APP_POSITION_MAX_SPEED_RAD_S),
    FLOAT_FIELD(application.cascade_position_kp, cascade_pos_kp, PARAM_APP_CASCADE_POSITION_KP),
    FLOAT_FIELD(application.cascade_position_kd, cascade_pos_kd, PARAM_APP_CASCADE_POSITION_KD),
    FLOAT_FIELD(application.speed_feedforward.gain_a_per_rad_s2,
                speed_feedforward_gain_a_per_rad_s2,
                PARAM_APP_FEEDFORWARD_GAIN_A_PER_RAD_S2),
    FLOAT_FIELD(application.speed_feedforward.acceleration_limit_rad_s2,
                speed_feedforward_acceleration_rad_s2,
                PARAM_APP_FEEDFORWARD_ACCEL_RAD_S2),
    FLOAT_FIELD(application.speed_feedforward.jerk_limit_rad_s3,
                speed_feedforward_jerk_rad_s3,
                PARAM_APP_FEEDFORWARD_JERK_RAD_S3),
    FLOAT_FIELD(application.speed_feedforward.current_limit_a,
                speed_feedforward_current_limit_a,
                PARAM_APP_FEEDFORWARD_CURRENT_LIMIT_A),
};

#define DIRECT_DOWNLOAD_FLOAT_COUNT 7U
#define OUTER_DOWNLOAD_FLOAT_START 14U
#define OUTER_DOWNLOAD_FLOAT_COUNT 9U

static void
copy_float_fields(void *dst, const void *src, unsigned start, unsigned count, bool upload)
{
    for (unsigned i = start; i < start + count; ++i)
    {
        uint16_t dst_off = upload ? s_float_fields[i].rec_offset : s_float_fields[i].cfg_offset;
        uint16_t src_off = upload ? s_float_fields[i].cfg_offset : s_float_fields[i].rec_offset;
        memcpy((uint8_t *)dst + dst_off, (const uint8_t *)src + src_off, sizeof(float));
    }
}

static void apply_joint_control_gains(MotorApplicationConfig *app,
                                      const MotorJointControlConfig *control)
{
    app->cascade_position_kp = control->position_kp;
    app->cascade_position_kd = control->position_kd;
    app->speed_kp = control->speed_kp;
    app->speed_ki = control->speed_ki;
    app->position_acceleration_rad_s2 = control->acceleration_rad_s2;
    app->position_deceleration_rad_s2 = control->deceleration_rad_s2;
}

/* 启动装配关节外环基线；不覆盖单台模型、电流标定或已保存的轴包络。 */
static bool param_apply_joint_profile(MotorConfiguration *configuration)
{
    MotorJointControlConfig config;
    if (configuration == NULL || !configuration->application.axis_profile_valid)
    {
        return false;
    }
    if (configuration->application.axis_profile.magic != MOTOR_AXIS_PROFILE_NUMERIC_MAGIC)
    {
        return true;
    }
    if (!isfinite(configuration->application.speed_limit_rad_s) ||
        configuration->application.speed_limit_rad_s <= 0.0f ||
        !isfinite(configuration->application.current_limit_a) ||
        configuration->application.current_limit_a <= 0.0f ||
        !MotorAxisProfile_Resolve(&configuration->application.axis_profile, &config))
    {
        return false;
    }
    MotorApplicationConfig *app = &configuration->application;
    apply_joint_control_gains(app, &config);
    app->position_maximum_speed_rad_s =
        fminf(app->axis_profile.maximum_speed_rad_s, app->speed_limit_rad_s);
    app->current_limit_a = fminf(app->current_limit_a, config.maximum_current_a);
    return true;
}

/* 配置确认绑定节点、AXS 修订和电气模型。型号错配不能沿用原编码器标定。 */
static void bind_preset(MotorConfiguration *configuration, const MotorAxisPreset *preset)
{
    const MotorElectricalPreset *m = preset->electrical;
    MotorModelConfig *model = &configuration->model;
    configuration->preset = preset;
    model->motor_pole_pairs = m->pole_pairs;
    model->motor_phase_resistance_ohm = m->resistance_ohm;
    model->motor_d_inductance_h = model->motor_q_inductance_h = m->inductance_h;
    model->motor_flux_wb = m->flux_wb;
    model->id_kp = model->iq_kp = m->id_kp;
    model->id_ki = model->iq_ki = m->id_ki;
}

void ParameterRecord_ApplyDefaults(MotorConfiguration *configuration)
{
    configuration->preset = NULL;
    configuration->application.speed_feedforward.enabled = PARAM_APP_FEEDFORWARD_ENABLED;
    memset(&configuration->application.axis_profile,
           0,
           sizeof(configuration->application.axis_profile));
    configuration->configuration_confirmed = false;
    configuration->configuration_source = MOTOR_CONFIGURATION_DEFAULTS;
    configuration->device.can_bitrate_profile =
        BSP_ENABLED_CAN_BITRATE_CONFIG ? CAN_BITRATE_DEFAULT_PROFILE : 0U;
    /* 未装配的产品板不注册整车 CAN 地址。 */
    configuration->device.node_id =
        APP_ENABLED_PRODUCT_AXIS_PROFILES ? UINT8_MAX : PARAM_DEVICE_CAN_NODE_ID;
    configuration->application.axis_profile_valid = !APP_ENABLED_PRODUCT_AXIS_PROFILES;
    configuration->application.speed_ceiling_rad_s = PARAM_APP_SPEED_CEILING_RAD_S;
    configuration->model.motor_pole_pairs = PARAM_MOTOR_POLE_PAIRS;
    configuration->device.encoder.electrical_zero_q15 = PARAM_DEVICE_ENCODER_ELECTRICAL_ZERO_Q15;
    configuration->device.encoder.mechanical_zero_q15 = PARAM_DEVICE_ENCODER_MECHANICAL_ZERO_Q15;
    configuration->device.encoder.calib_flag = PARAM_DEVICE_ENCODER_CALIB_FLAG;
    configuration->device.encoder.reverse = PARAM_DEVICE_ENCODER_REVERSE;
    memset(configuration->device.encoder.linearization_lut_q15,
           0,
           sizeof(configuration->device.encoder.linearization_lut_q15));
    for (unsigned i = 0U; i < sizeof(s_float_fields) / sizeof(s_float_fields[0]); ++i)
    {
        memcpy((uint8_t *)configuration + s_float_fields[i].cfg_offset,
               &s_float_fields[i].default_value,
               sizeof(float));
    }
    /* 默认应用保持低速；统一上限不代表首次配置的活动速度。 */
    configuration->application.speed_limit_rad_s =
        Math_Min(configuration->application.speed_ceiling_rad_s,
                 configuration->application.speed_limit_rad_s);
}

bool ParameterRecord_CreateAxis(uint8_t node_id,
                                float minimum_rad,
                                float maximum_rad,
                                float speed_rad_s,
                                MotorConfiguration *configuration)
{
    if (configuration == NULL)
    {
        return false;
    }
    ParameterRecord_ApplyDefaults(configuration);
    const MotorAxisPreset *p = MotorAxisProfile_ForNode(node_id);
    MotorAxisProfile axis;
    if (p == NULL ||
        !MotorAxisProfile_CreateJoint(
            &axis, p->joint, MOTOR_PRODUCT_AXIS_REVISION, minimum_rad, maximum_rad, speed_rad_s))
    {
        return false;
    }
    bind_preset(configuration, p);
    configuration->model.calibration_current_a = p->calibration_limit_a;
    configuration->device.node_id = node_id;
    MotorApplicationConfig *app = &configuration->application;
    app->axis_profile = axis;
    app->axis_profile_valid = true;
    app->current_limit_a =
        fminf(p->control.maximum_current_a, CURRENT_SENSE_PROFILE_COMMAND_LIMIT_MAX_A);
    app->speed_ceiling_rad_s = app->speed_limit_rad_s = app->position_maximum_speed_rad_s =
        speed_rad_s;
    app->speed_feedforward.current_limit_a =
        fminf(app->current_limit_a, app->speed_feedforward.current_limit_a);
    app->speed_feedforward.acceleration_limit_rad_s2 = p->control.acceleration_rad_s2;
    apply_joint_control_gains(app, &p->control);
    app->speed_acceleration_rad_s2 = p->control.acceleration_rad_s2;
    app->speed_deceleration_rad_s2 = p->control.deceleration_rad_s2;
    return true;
}

void ParameterRecord_Upload(InterfaceParam *param, const MotorConfiguration *configuration)
{
    memset(param, 0, sizeof(*param));
    param->node_id = (float)configuration->device.node_id;
    if (BSP_ENABLED_CAN_BITRATE_CONFIG &&
        configuration->device.can_bitrate_profile != CAN_BITRATE_DEFAULT_PROFILE)
    {
        param->can_bitrate_record =
            CAN_BITRATE_RECORD_V1 | configuration->device.can_bitrate_profile;
    }
    param->motor_pole_pairs = (float)configuration->model.motor_pole_pairs;
    param->encoder_electrical_zero_q15 = configuration->device.encoder.electrical_zero_q15;
    param->encoder_mechanical_zero_q15 = configuration->device.encoder.mechanical_zero_q15;
    param->encoder_calib_flag = configuration->device.encoder.calib_flag;
    param->encoder_reverse = configuration->device.encoder.reverse;
    memcpy(param->encoder_linearization_lut_q15,
           configuration->device.encoder.linearization_lut_q15,
           sizeof(param->encoder_linearization_lut_q15));
    copy_float_fields(
        param, configuration, 0U, sizeof(s_float_fields) / sizeof(s_float_fields[0]), true);
    param->current_sense_shunt_milliohm = CURRENT_SENSE_SHUNT_MILLIOHM;
    param->schema_version = PARAM_SCHEMA_VERSION;
    param->magic_word = MAGIC_WORD;
    param->configuration_flags = configuration->configuration_confirmed ? 1U : 0U;
    param->axis_profile = configuration->application.axis_profile;
    param->speed_feedforward_enabled =
        configuration->application.speed_feedforward.enabled ? 1U : 0U;
    param->record_crc32 = ParameterRecord_RecordCrc(param);
}

static __attribute__((noinline)) bool fail_default(MotorConfiguration *configuration,
                                                   MotorConfigurationSource source)
{
    ParameterRecord_ApplyDefaults(configuration);
    configuration->configuration_source = source;
    return false;
}

static __attribute__((noinline)) float
clamp_or_default(float value, float maximum, float fallback, bool allow_zero)
{
    if (!isfinite(value) || (allow_zero ? value < 0.0f : value <= 0.0f))
    {
        return fallback;
    }
    return fminf(value, maximum);
}

static __attribute__((noinline)) bool valid_gain_in_range(float value, float maximum)
{
    return isfinite(value) && value >= 0.0f && value <= maximum;
}

static bool validate_download_record(const void *record,
                                     uint32_t size_bytes,
                                     MotorConfiguration *configuration,
                                     const MotorAxisPreset **preset_out)
{
    const InterfaceParam *param = record;
    if (record == NULL || size_bytes < offsetof(InterfaceParam, magic_word) + sizeof(uint32_t))
    {
        return fail_default(configuration, MOTOR_CONFIGURATION_CORRUPT);
    }
    if (param->magic_word != MAGIC_WORD || param->schema_version != PARAM_SCHEMA_VERSION)
    {
        return fail_default(configuration,
                            param->magic_word == UINT32_MAX && param->schema_version == UINT32_MAX
                                ? MOTOR_CONFIGURATION_DEFAULTS
                                : MOTOR_CONFIGURATION_UNSUPPORTED);
    }
    if (size_bytes < sizeof(*param) || param->record_crc32 != ParameterRecord_RecordCrc(param) ||
        param->configuration_flags > 1U || !isfinite(param->motor_pole_pairs) ||
        param->motor_pole_pairs < 1.0f || param->motor_pole_pairs >= 2147483648.0f ||
        !isfinite(param->node_id) || param->node_id < 1.0f || param->node_id >= 255.0f ||
        param->node_id != (float)(uint8_t)param->node_id)
    {
        return fail_default(configuration, MOTOR_CONFIGURATION_CORRUPT);
    }
    configuration->preset = NULL;
    const MotorAxisPreset *preset = NULL;
    MotorAxisProfile *axis = &configuration->application.axis_profile;
    if (APP_ENABLED_PRODUCT_AXIS_PROFILES)
    {
        preset = MotorAxisProfile_ForNode((uint8_t)param->node_id);
        if (preset == NULL || !MotorAxisProfile_Restore(&param->axis_profile, axis) ||
            axis->magic != MOTOR_AXIS_PROFILE_NUMERIC_MAGIC ||
            axis->identity.numeric.config_revision != MOTOR_PRODUCT_AXIS_REVISION ||
            axis->identity.numeric.joint_type != preset->joint ||
            axis->maximum_speed_rad_s > preset->speed_ceiling_rad_s ||
            param->motor_pole_pairs != (float)preset->electrical->pole_pairs ||
            param->motor_phase_resistance_ohm != preset->electrical->resistance_ohm ||
            param->motor_d_inductance_h != preset->electrical->inductance_h ||
            param->motor_q_inductance_h != preset->electrical->inductance_h ||
            param->motor_flux_wb != preset->electrical->flux_wb)
        {
            return fail_default(configuration, MOTOR_CONFIGURATION_UNSUPPORTED);
        }
    }
    else if (param->axis_profile.magic == MOTOR_AXIS_PROFILE_NUMERIC_MAGIC &&
             param->axis_profile.identity.numeric.config_revision == MOTOR_PRODUCT_AXIS_REVISION)
    {
        return fail_default(configuration, MOTOR_CONFIGURATION_UNSUPPORTED);
    }
    SpeedFeedforwardConfig feedforward = {param->speed_feedforward_enabled == 1U,
                                          param->speed_feedforward_gain_a_per_rad_s2,
                                          param->speed_feedforward_acceleration_rad_s2,
                                          param->speed_feedforward_jerk_rad_s3,
                                          param->speed_feedforward_current_limit_a};
    if (param->encoder_reverse > 1U ||
        (param->encoder_calib_flag & ~(ENC_CALIB_ALL | ENC_CALIB_MECHANICAL_ZERO)) != 0U ||
        param->speed_feedforward_enabled > 1U || !SpeedFeedforward_IsValid(&feedforward))
    {
        return fail_default(configuration, MOTOR_CONFIGURATION_CORRUPT);
    }
    configuration->application.speed_feedforward = feedforward;
    *preset_out = preset;
    return true;
}

static void apply_current_and_gain_settings(MotorConfiguration *configuration,
                                            const InterfaceParam *param,
                                            const MotorAxisPreset *preset,
                                            bool current_sense_profile_changed)
{
    /* A scaling change invalidates saved current-domain defaults, but not calibration data. */
    configuration->model.calibration_current_a =
        current_sense_profile_changed ? PARAM_MOTOR_CALIB_CURRENT_A
                                      : clamp_or_default(param->calibration_current_a,
                                                         CURRENT_SENSE_PROFILE_CALIB_LIMIT_MAX_A,
                                                         PARAM_MOTOR_CALIB_CURRENT_A,
                                                         true);
    configuration->application.current_limit_a =
        current_sense_profile_changed ? PARAM_APP_DEFAULT_CURRENT_LIMIT_A
                                      : clamp_or_default(param->current_limit_a,
                                                         CURRENT_SENSE_PROFILE_COMMAND_LIMIT_MAX_A,
                                                         PARAM_APP_DEFAULT_CURRENT_LIMIT_A,
                                                         false);
    /* 电流PI整定独立于观测器模型；原记录的R/L与标定仍原样装载。 */
    if (preset != NULL)
    {
        bind_preset(configuration, preset);
        configuration->model.calibration_current_a =
            fminf(configuration->model.calibration_current_a, preset->calibration_limit_a);
        configuration->application.current_limit_a =
            fminf(configuration->application.current_limit_a, preset->control.maximum_current_a);
        /* 产品运行限速取当前预设；旧AXS速度仍保留为位置模式包络。 */
        configuration->application.speed_ceiling_rad_s = preset->speed_ceiling_rad_s;
    }
    else if (CURRENT_LOOP_USE_IDENTIFIED_GAINS)
    {
        configuration->model.id_kp = PARAM_MOTOR_DEFAULT_ID_KP;
        configuration->model.iq_kp = PARAM_MOTOR_DEFAULT_IQ_KP;
        configuration->model.id_ki = PARAM_MOTOR_DEFAULT_ID_KI;
        configuration->model.iq_ki = PARAM_MOTOR_DEFAULT_IQ_KI;
    }
    else
    {
        configuration->model.id_kp =
            configuration->model.motor_d_inductance_h * CURRENT_LOOP_BANDWIDTH_RAD_S;
        configuration->model.id_ki =
            configuration->model.motor_phase_resistance_ohm * CURRENT_LOOP_BANDWIDTH_RAD_S;
        configuration->model.iq_kp =
            configuration->model.motor_q_inductance_h * CURRENT_LOOP_BANDWIDTH_RAD_S;
        configuration->model.iq_ki = configuration->model.id_ki;
    }
    /* 已保存的显式整定在模型默认装配后生效。零增益是合法的关闭整定。 */
    if (!current_sense_profile_changed && valid_gain_in_range(param->id_kp, PARAMETER_PI_KP_MAX) &&
        valid_gain_in_range(param->iq_kp, PARAMETER_PI_KP_MAX) &&
        valid_gain_in_range(param->id_ki, PARAMETER_CURRENT_KI_MAX) &&
        valid_gain_in_range(param->iq_ki, PARAMETER_CURRENT_KI_MAX))
    {
        configuration->model.id_kp = param->id_kp;
        configuration->model.iq_kp = param->iq_kp;
        configuration->model.id_ki = param->id_ki;
        configuration->model.iq_ki = param->iq_ki;
    }
}

static void apply_outer_loop_settings(MotorConfiguration *configuration,
                                      const InterfaceParam *param,
                                      const MotorAxisPreset *preset)
{
    MotorApplicationConfig *app = &configuration->application;
    bool restore_geared_speed =
        preset != NULL && (preset->joint == MOTOR_JOINT_PITCH || preset->joint == MOTOR_JOINT_YAW);
    float raw_ceiling =
        preset == NULL ? PARAM_APP_SPEED_CEILING_RAD_S : preset->speed_ceiling_rad_s;
    app->speed_limit_rad_s =
        isfinite(param->speed_limit_rad_s) && param->speed_limit_rad_s > 0.0f &&
                (restore_geared_speed || param->speed_limit_rad_s <= raw_ceiling)
            ? fminf(param->speed_limit_rad_s, app->speed_ceiling_rad_s)
            : fminf(app->speed_ceiling_rad_s, PARAM_APP_DEFAULT_SPEED_LIMIT_RAD_S);
    float position_speed_limit =
        fminf(app->speed_limit_rad_s, PARAM_APP_POSITION_RESTORE_SPEED_MAX_RAD_S);
    if (preset == NULL)
    {
        app->axis_profile_valid = param_apply_joint_profile(configuration);
        copy_float_fields(
            configuration, param, OUTER_DOWNLOAD_FLOAT_START, OUTER_DOWNLOAD_FLOAT_COUNT, false);
        app->position_maximum_speed_rad_s =
            fminf(param->position_maximum_speed_rad_s, position_speed_limit);
        return;
    }
    copy_float_fields(configuration, param, OUTER_DOWNLOAD_FLOAT_START, 4U, false);

    app->position_acceleration_rad_s2 = fminf(clamp_or_default(param->position_acceleration_rad_s2,
                                                               PARAM_APP_POSITION_ACCEL_MAX_RAD_S2,
                                                               PARAM_APP_POSITION_ACCEL_RAD_S2,
                                                               false),
                                              preset->control.acceleration_rad_s2);
    app->position_deceleration_rad_s2 = fminf(clamp_or_default(param->position_deceleration_rad_s2,
                                                               PARAM_APP_POSITION_ACCEL_MAX_RAD_S2,
                                                               PARAM_APP_POSITION_DECEL_RAD_S2,
                                                               false),
                                              preset->control.deceleration_rad_s2);
    app->position_maximum_speed_rad_s =
        clamp_or_default(param->position_maximum_speed_rad_s,
                         position_speed_limit,
                         fminf(PARAM_APP_POSITION_MAX_SPEED_RAD_S, position_speed_limit),
                         false);
    app->cascade_position_kp = clamp_or_default(
        param->cascade_pos_kp, CASCADE_POSITION_KP_MAX_PER_S, PARAM_APP_CASCADE_POSITION_KP, true);
    app->cascade_position_kd = clamp_or_default(
        param->cascade_pos_kd, CASCADE_POSITION_KD_MAX, PARAM_APP_CASCADE_POSITION_KD, true);
    /* 仅将已知 Roll 历史默认组合迁移到当前整定，启动不回写 Flash。 */
    if (preset->joint == MOTOR_JOINT_ROLL)
    {
        if ((app->speed_kp == 0.05f && app->speed_ki == 0.5f) ||
            (app->speed_kp == 0.5f && app->speed_ki == 1.0f))
        {
            app->speed_kp = preset->control.speed_kp;
            app->speed_ki = preset->control.speed_ki;
        }
        if (app->cascade_position_kp == 8.0f && app->cascade_position_kd == 2.0f)
        {
            app->cascade_position_kp = preset->control.position_kp;
            app->cascade_position_kd = preset->control.position_kd;
        }
    }
    /* 旧轮记录的 0/0 表示当时未启用位置环，启动时采用车轮保持增益。 */
    if (MotorAxisProfile_IsContinuousWheel(&app->axis_profile) &&
        app->cascade_position_kp == 0.0f && app->cascade_position_kd == 0.0f)
    {
        app->cascade_position_kp = preset->control.position_kp;
    }
    app->speed_acceleration_rad_s2 =
        fminf(app->speed_acceleration_rad_s2, preset->control.acceleration_rad_s2);
    app->speed_deceleration_rad_s2 =
        fminf(app->speed_deceleration_rad_s2, preset->control.deceleration_rad_s2);
    if (isfinite(param->position_maximum_speed_rad_s) && param->position_maximum_speed_rad_s > 0.0f)
    {
        app->position_maximum_speed_rad_s =
            fminf(app->axis_profile.maximum_speed_rad_s,
                  fminf(app->speed_limit_rad_s, param->position_maximum_speed_rad_s));
    }
    app->speed_feedforward.current_limit_a =
        fminf(app->current_limit_a, app->speed_feedforward.current_limit_a);
    app->speed_feedforward.acceleration_limit_rad_s2 =
        fminf(app->speed_feedforward.acceleration_limit_rad_s2,
              fminf(app->speed_acceleration_rad_s2, app->speed_deceleration_rad_s2));
}

void ParameterRecord_Download(const void *record,
                              uint32_t size_bytes,
                              MotorConfiguration *configuration)
{
    const MotorAxisPreset *preset = NULL;
    if (!validate_download_record(record, size_bytes, configuration, &preset))
    {
        return;
    }
    const InterfaceParam *param = record;
    bool current_sense_profile_changed =
        param->current_sense_shunt_milliohm != CURRENT_SENSE_SHUNT_MILLIOHM;
    /* 与 Loader 共用 node_id 字段；应用轴身份不能改写设备地址。 */
    configuration->device.node_id = (uint8_t)param->node_id;
    configuration->device.can_bitrate_profile =
        BSP_ENABLED_CAN_BITRATE_CONFIG ? CanBitrate_FromRecord(param->can_bitrate_record) : 0U;
    configuration->application.axis_profile_valid =
        preset != NULL ||
        MotorAxisProfile_Load(&param->axis_profile, &configuration->application.axis_profile);
    configuration->application.speed_ceiling_rad_s = application_speed_ceiling_rad_s(
        &configuration->application.axis_profile, configuration->application.axis_profile_valid);
    copy_float_fields(configuration, param, 0U, DIRECT_DOWNLOAD_FLOAT_COUNT, false);
    configuration->model.motor_pole_pairs = (int32_t)param->motor_pole_pairs;
    configuration->device.encoder.electrical_zero_q15 = param->encoder_electrical_zero_q15;
    configuration->device.encoder.mechanical_zero_q15 = param->encoder_mechanical_zero_q15;
    configuration->device.encoder.calib_flag = param->encoder_calib_flag;
    configuration->device.encoder.reverse = param->encoder_reverse;
    memcpy(configuration->device.encoder.linearization_lut_q15,
           param->encoder_linearization_lut_q15,
           sizeof(configuration->device.encoder.linearization_lut_q15));
    apply_current_and_gain_settings(configuration, param, preset, current_sense_profile_changed);
    apply_outer_loop_settings(configuration, param, preset);
    configuration->configuration_source = MOTOR_CONFIGURATION_STORED;
    configuration->configuration_confirmed =
        param->configuration_flags == 1U && !current_sense_profile_changed;
    if (!ParameterValue_ConfigurationValid(configuration) ||
        !MotorDeviceOffsets_InRange(&configuration->device))
    {
        (void)fail_default(configuration, MOTOR_CONFIGURATION_CORRUPT);
    }
}

uint32_t ParameterRecord_CoordinateCrc(const MotorAxisRecord *record)
{
    typedef struct
    {
        uint16_t offset;
        uint16_t length;
    } CrcSlice;
    static const CrcSlice s_slices[] = {
        {(uint16_t)offsetof(MotorAxisRecord, motor.motor_pole_pairs),
         (uint16_t)sizeof(record->motor.motor_pole_pairs)},
        {(uint16_t)offsetof(MotorAxisRecord, motor.encoder_electrical_zero_q15),
         (uint16_t)(offsetof(InterfaceParam, id_kp) -
                    offsetof(InterfaceParam, encoder_electrical_zero_q15))},
        {(uint16_t)offsetof(MotorAxisRecord, motor.hall_sin_off_counts), 20U},
        {(uint16_t)offsetof(MotorAxisRecord, output.magic), (uint16_t)sizeof(record->output.magic)},
        {(uint16_t)offsetof(MotorAxisRecord, output.params),
         (uint16_t)sizeof(record->output.params)},
        {(uint16_t)offsetof(MotorAxisRecord, output.hall_lut_status),
         (uint16_t)(sizeof(record->output.hall_lut_status) + sizeof(record->output.hall_lut_q15))},
    };
    uint32_t crc = 0U;
    const uint8_t *base = (const uint8_t *)record;
    for (unsigned i = 0U; i < sizeof(s_slices) / sizeof(s_slices[0]); ++i)
    {
        crc = Crc32_Compute(base + s_slices[i].offset, s_slices[i].length, crc);
    }
    return crc;
}
