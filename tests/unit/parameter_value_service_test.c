/* 参数夹具跟随真实精简服务：单位编码、范围与拒绝无副作用，不访问硬件。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "parameter_values.h"
#include "application_config.h"
#include "motor_types.h"

static void read_units_and_identity(void)
{
    MotorConfiguration motor = {0};
    uint8_t value_type = 0U;
    uint32_t raw_value = 0U;

    motor.device.node_id = 3U;
    motor.application.speed_ceiling_rad_s = 20.0f;
    motor.application.speed_limit_rad_s = 20.0f;
    motor.application.current_limit_a = 1.25f;
    MotorConfiguration before = motor;
    assert(ParameterValue_Read(&motor, 1U, &value_type, &raw_value) == PARAMETER_OK);
    assert(value_type == PARAMETER_VALUE_I32 && raw_value == 20000U);
    assert(ParameterValue_Read(&motor, 2U, &value_type, &raw_value) == PARAMETER_OK);
    assert(value_type == PARAMETER_VALUE_I32 && raw_value == 1250U);
    assert(ParameterValue_Read(&motor, 3U, &value_type, &raw_value) == PARAMETER_OK);
    assert(value_type == PARAMETER_VALUE_U32 && raw_value == 3U);
    assert(memcmp(&motor, &before, sizeof(motor)) == 0);
}

static void read_errors_reject_cleanly(void)
{
    MotorConfiguration motor = {0};
    uint8_t value_type = 0U;
    uint32_t raw_value = 0U;
    const float invalid_values[] = {NAN, INFINITY, 3.0e9f};

    for (unsigned index = 0U; index < sizeof(invalid_values) / sizeof(invalid_values[0]); ++index)
    {
        motor.application.speed_limit_rad_s = invalid_values[index];
        assert(ParameterValue_Read(&motor, 1U, &value_type, &raw_value) == PARAMETER_OUT_OF_RANGE);
    }
    assert(ParameterValue_Read(&motor, 0xFFU, &value_type, &raw_value) == PARAMETER_UNSUPPORTED);
    assert(ParameterValue_Read(NULL, 1U, &value_type, &raw_value) == PARAMETER_BAD_FIELD);
    assert(ParameterValue_Read(&motor, 1U, NULL, &raw_value) == PARAMETER_BAD_FIELD);
    assert(ParameterValue_Read(&motor, 1U, &value_type, NULL) == PARAMETER_BAD_FIELD);
}

static void write_rejection_preserves_configuration(void)
{
    MotorConfiguration motor = {0};

    motor.application.speed_limit_rad_s = 2.0f;
    motor.application.current_limit_a = 1.25f;
    motor.model.motor_flux_wb = 0.01f;
    MotorConfiguration before = motor;
    assert(ParameterValue_Apply(&motor, 2U, PARAMETER_VALUE_U32, 1000U) == PARAMETER_BAD_FIELD);
    assert(ParameterValue_Apply(&motor, 2U, PARAMETER_VALUE_I32, 0U) == PARAMETER_OUT_OF_RANGE);
    assert(ParameterValue_Apply(&motor, 2U, PARAMETER_VALUE_I32, UINT32_MAX) ==
           PARAMETER_OUT_OF_RANGE);
    assert(ParameterValue_Apply(&motor, 6U, PARAMETER_VALUE_I32, 1000U) == PARAMETER_DENIED);
    assert(ParameterValue_Apply(&motor, 0xFFU, PARAMETER_VALUE_I32, 1000U) ==
           PARAMETER_UNSUPPORTED);
    assert(memcmp(&motor, &before, sizeof(motor)) == 0);
    assert(ParameterValue_Apply(&motor, 2U, PARAMETER_VALUE_I32, 1000U) == PARAMETER_OK);
    before.application.current_limit_a = 1.0f;
    assert(memcmp(&motor, &before, sizeof(motor)) == 0);
}

static void configuration_confirmation(void)
{
    MotorConfiguration motor = {.application.axis_profile_valid = true,
                                .model.motor_pole_pairs = 21,
                                .model.motor_phase_resistance_ohm = 1.0f,
                                .model.motor_d_inductance_h = 0.001f,
                                .model.motor_q_inductance_h = 0.001f,
                                .model.motor_flux_wb = 0.01f,
                                .application.current_limit_a = 1.0f,
                                .model.calibration_current_a = 1.0f,
                                .application.speed_limit_rad_s = 1.0f,
                                .application.speed_acceleration_rad_s2 = 1.0f,
                                .application.speed_deceleration_rad_s2 = 1.0f};
    uint8_t value_type = 0U;
    uint32_t raw_value = 0U;
    motor.application.speed_feedforward = (SpeedFeedforwardConfig)PARAM_APP_FEEDFORWARD_INITIALIZER;
    assert(ParameterValue_ConfigurationValid(&motor));
    assert(ParameterValue_Read(&motor, 0x4DU, &value_type, &raw_value) == PARAMETER_OK);
    assert(value_type == PARAMETER_VALUE_U32 && raw_value == 0U);
    MotorConfiguration before = motor;
    assert(ParameterValue_Apply(&motor, 0x4DU, PARAMETER_VALUE_U32, 2U) == PARAMETER_OUT_OF_RANGE);
    assert(memcmp(&motor, &before, sizeof(motor)) == 0);
    motor.model.motor_flux_wb = NAN;
    before = motor;
    assert(ParameterValue_Apply(&motor, 0x4DU, PARAMETER_VALUE_U32, 1U) == PARAMETER_OUT_OF_RANGE);
    assert(memcmp(&motor, &before, sizeof(motor)) == 0);
    motor.model.motor_flux_wb = 0.01f;
    assert(ParameterValue_Apply(&motor, 0x4DU, PARAMETER_VALUE_U32, 1U) == PARAMETER_OK);
    assert(motor.configuration_confirmed && motor.device.encoder.calib_flag == 0U);
    assert(ParameterValue_Read(&motor, 0x4EU, &value_type, &raw_value) == PARAMETER_OK);
    assert(value_type == PARAMETER_VALUE_U32 && raw_value == MOTOR_CONFIGURATION_ACTIVE);
    assert(ParameterValue_Apply(&motor, 0x4DU, PARAMETER_VALUE_U32, 0U) == PARAMETER_OK);
    assert(!motor.configuration_confirmed);
}

/* 地址仅属于设备；应用包络已经装配，在线值服务不再据地址选择轮子策略。 */
static void device_address_does_not_select_application(void)
{
    MotorConfiguration motor = {0};
    motor.application.speed_ceiling_rad_s = 20.0f;
    motor.application.speed_limit_rad_s = 2.0f;
    motor.application.position_maximum_speed_rad_s = 1.0f;
    motor.device.node_id = 3U;
    assert(ParameterValue_Apply(&motor, 1U, PARAMETER_VALUE_I32, 15000U) == PARAMETER_OK);
    assert(motor.application.speed_limit_rad_s == 15.0f);
    MotorApplicationConfig application = motor.application;
    motor.device.node_id = 99U;
    uint8_t value_type = 0U;
    uint32_t raw_value = 0U;
    assert(ParameterValue_Read(&motor, 3U, &value_type, &raw_value) == PARAMETER_OK);
    assert(raw_value == 99U);
    assert(ParameterValue_Apply(&motor, 1U, PARAMETER_VALUE_I32, 15000U) == PARAMETER_OK);
    assert(memcmp(&application, &motor.application, sizeof(application)) == 0);
    MotorConfiguration before = motor;
    assert(ParameterValue_Apply(&motor, 1U, PARAMETER_VALUE_I32, 21000U) == PARAMETER_OUT_OF_RANGE);
    assert(memcmp(&before, &motor, sizeof(motor)) == 0);
    motor.application.speed_ceiling_rad_s = NAN;
    before = motor;
    assert(ParameterValue_Apply(&motor, 1U, PARAMETER_VALUE_I32, 1000U) == PARAMETER_OUT_OF_RANGE);
    assert(memcmp(&before, &motor, sizeof(motor)) == 0);
}

/* 整个候选配置通过校验后才能写入，拒绝不得部分改变其他字段或确认状态。 */
static void feedforward_values(void)
{
    const struct
    {
        uint8_t id;
        uint32_t raw, invalid_raw;
    } values[] = {{0x69U, 50000U, 200001U},
                  {0x6AU, 15000U, 0U},
                  {0x6BU, 150000U, 2000001U},
                  {0x6CU, 1000U, 10001U}};
    MotorConfiguration motor = {.configuration_confirmed = true, .device.node_id = 7U};
    motor.application.speed_feedforward = (SpeedFeedforwardConfig)PARAM_APP_FEEDFORWARD_INITIALIZER;
    uint8_t value_type = 0U;
    uint32_t raw_value = 0U;
    for (unsigned index = 0U; index < sizeof(values) / sizeof(values[0]); ++index)
    {
        uint8_t id = values[index].id;
        assert(ParameterValue_Apply(&motor, id, PARAMETER_VALUE_I32, values[index].raw) ==
               PARAMETER_OK);
        assert(ParameterValue_Read(&motor, id, &value_type, &raw_value) == PARAMETER_OK);
        assert(raw_value == values[index].raw && value_type == PARAMETER_VALUE_I32);
        MotorConfiguration before = motor;
        assert(ParameterValue_Apply(&motor, id, PARAMETER_VALUE_I32, values[index].invalid_raw) ==
               PARAMETER_OUT_OF_RANGE);
        assert(memcmp(&before, &motor, sizeof(motor)) == 0);
        assert(ParameterValue_Apply(&motor, id, PARAMETER_VALUE_I32, UINT32_MAX) ==
               PARAMETER_OUT_OF_RANGE);
        assert(memcmp(&before, &motor, sizeof(motor)) == 0);
        assert(ParameterValue_Apply(&motor, id, PARAMETER_VALUE_U32, values[index].raw) ==
               PARAMETER_BAD_FIELD);
        assert(memcmp(&before, &motor, sizeof(motor)) == 0);
    }
    assert(motor.application.speed_feedforward.gain_a_per_rad_s2 == 0.05f);
    assert(motor.application.speed_feedforward.acceleration_limit_rad_s2 == 15.0f);
    assert(motor.application.speed_feedforward.jerk_limit_rad_s3 == 150.0f);
    assert(motor.application.speed_feedforward.current_limit_a == 1.0f);
    assert(motor.configuration_confirmed && motor.device.node_id == 7U);

    assert(ParameterValue_Apply(&motor, 0x68U, PARAMETER_VALUE_U32, 1U) == PARAMETER_OK);
    assert(ParameterValue_Read(&motor, 0x68U, &value_type, &raw_value) == PARAMETER_OK);
    assert(raw_value == 1U && value_type == PARAMETER_VALUE_U32);
    MotorConfiguration before = motor;
    assert(ParameterValue_Apply(&motor, 0x68U, PARAMETER_VALUE_U32, 2U) == PARAMETER_OUT_OF_RANGE);
    assert(memcmp(&before, &motor, sizeof(motor)) == 0);
    assert(ParameterValue_Apply(&motor, 0x68U, PARAMETER_VALUE_I32, 0U) == PARAMETER_BAD_FIELD);
    assert(memcmp(&before, &motor, sizeof(motor)) == 0);

    for (uint8_t id = 0x60U; id <= 0x66U; ++id)
    {
        assert(ParameterValue_Read(&motor, id, &value_type, &raw_value) == PARAMETER_UNSUPPORTED);
        assert(ParameterValue_Apply(&motor, id, PARAMETER_VALUE_I32, 3000U) ==
               PARAMETER_UNSUPPORTED);
        assert(memcmp(&before, &motor, sizeof(motor)) == 0);
    }

    /* 合法单字段也不能绕过前馈完整性校验。 */
    for (unsigned index = 0U; index < sizeof(values) / sizeof(values[0]); ++index)
    {
        motor.application.speed_feedforward =
            (SpeedFeedforwardConfig)PARAM_APP_FEEDFORWARD_INITIALIZER;
        if (values[index].id == 0x6AU)
        {
            motor.application.speed_feedforward.jerk_limit_rad_s3 = NAN;
        }
        else
        {
            motor.application.speed_feedforward.acceleration_limit_rad_s2 = NAN;
        }
        before = motor;
        assert(ParameterValue_Apply(
                   &motor, values[index].id, PARAMETER_VALUE_I32, values[index].raw) ==
               PARAMETER_OUT_OF_RANGE);
        assert(memcmp(&before, &motor, sizeof(motor)) == 0);
    }
    before = motor;
    assert(ParameterValue_Apply(&motor, 0x68U, PARAMETER_VALUE_U32, 0U) == PARAMETER_OUT_OF_RANGE);
    assert(memcmp(&before, &motor, sizeof(motor)) == 0);
    motor.application.speed_feedforward = (SpeedFeedforwardConfig)PARAM_APP_FEEDFORWARD_INITIALIZER;
    assert(ParameterValue_Apply(&motor, 0x68U, PARAMETER_VALUE_U32, 0U) == PARAMETER_OK);
    assert(!motor.application.speed_feedforward.enabled);
}

/* 配置对象与运行对象相邻放置，配置写入不得越界破坏运行目标或故障快照。 */
static void configuration_write_preserves_runtime(void)
{
    struct
    {
        MotorConfiguration configuration;
        MotorControlState runtime;
    } axis = {0};
    unsigned char runtime_before[sizeof(axis.runtime)];
    memset(&axis.runtime, 0xA5, sizeof(axis.runtime));
    memcpy(runtime_before, &axis.runtime, sizeof(runtime_before));
    axis.configuration.application.speed_ceiling_rad_s = 20.0f;
    axis.configuration.application.speed_limit_rad_s = 2.0f;
    axis.configuration.application.position_maximum_speed_rad_s = 1.0f;
    assert(ParameterValue_Apply(&axis.configuration, 1U, PARAMETER_VALUE_I32, 15000U) ==
           PARAMETER_OK);
    assert(axis.configuration.application.speed_limit_rad_s == 15.0f);
    assert(memcmp(runtime_before, &axis.runtime, sizeof(runtime_before)) == 0);
}

int main(void)
{
    configuration_write_preserves_runtime();
    device_address_does_not_select_application();
    configuration_confirmation();
    read_units_and_identity();
    read_errors_reject_cleanly();
    write_rejection_preserves_configuration();
    feedforward_values();
    puts("PASS parameter value service");
    return 0;
}
