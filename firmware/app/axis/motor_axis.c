#include "motor_axis.h"
#include "application_config.h"
#include "bsp_encoder.h"
#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "bsp_system.h"
#include "encoder_calibration.h"
#include "motor_sensing.h"
#include "bsp_flash.h"
#include "parameter_record.h"
#include "encoder_feedback.h"
#include "foc.h"
#include "motor_fault.h"
#include "pi_controller.h"
#include "motor_control.h"
#include "motor_state_machine.h"
#include "flux_observer.h"
#include "sensorless_startup.h"
#include "linear_hall.h"
#include <math.h>
#include <string.h>
#include <stddef.h>

/* 当前产品各有一组板级 PWM 和一个参数区；模拟轴可显式绑定独立端点。 */
static const MotorAxisHardware s_board_hardware = {
    .power = {BspPwm_Enable,
              BspPwm_Disable,
              BspPwm_ArePhasesDisabled,
              BspPwm_SetDuty,
              BspPwm_SelectPhases},
    .read_record = BspFlash_Read,
    .write_record = BspFlash_Write,
};

/* 初始化、监督、外环及参数维护属于冷路径，AT32 优先节省 Flash；20 kHz 快环保持 -Otime。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma push
#pragma O2
#pragma Ospace
#endif

static void load_axis_configuration(MotorAxis *axis)
{
    /* 固定启动暂存区与停机保存共用；装载失败沿用默认值。 */
    if (axis->hardware->read_record(&axis->calibration.storage.record,
                                    sizeof(axis->calibration.storage.record)) == BSP_OK)
    {
        ParameterRecord_Download(&axis->calibration.storage.record.motor,
                                 sizeof(axis->calibration.storage.record.motor),
                                 &axis->configuration);
        axis->parameters.stored_record_crc = axis->calibration.storage.record.motor.record_crc32;
    }
    else
    {
        ParameterRecord_ApplyDefaults(&axis->configuration);
    }
#if BSP_ENABLED_LINEAR_HALL
    LinearHall_Init(&axis->linear_hall);
    if (axis->configuration.configuration_source == MOTOR_CONFIGURATION_STORED &&
        MotorAxisPreset_HasLinearHall(axis->configuration.preset))
    {
        ParameterRecord_RestoreLinearHall(&axis->calibration.storage.record.motor,
                                          &axis->linear_hall);
    }
#endif
    float ratio =
        axis->configuration.preset != NULL ? axis->configuration.preset->gear_ratio : 1.0f;
    OutputEncoder_Init(&axis->output_encoder, ratio);
    /* 直驱旧记录可直接沿用已有电机机械零位；减速轴须重新标定对应关系。 */
    if (ratio == 1.0f &&
        (axis->configuration.device.encoder.calib_flag & ENC_CALIB_MECHANICAL_ZERO) != 0U)
    {
        axis->output_encoder.params.zero_rad =
            (float)axis->configuration.device.encoder.mechanical_zero_q15 *
            (6.283185307f / 65536.0f);
        axis->output_encoder.params.status |= OUTPUT_ENCODER_ZERO_SET;
    }
    bool output_record_valid = false;
    if (axis->configuration.configuration_source == MOTOR_CONFIGURATION_STORED)
    {
        output_record_valid = ParameterRecord_RestoreOutputEncoder(
            &axis->calibration.storage.record, &axis->output_encoder, &axis->linear_hall);
    }
    axis->parameters.revision = 1U;
    axis->parameters.saved_revision =
        output_record_valid &&
                axis->calibration.storage.record.output.magic == PARAM_OUTPUT_ENCODER_V3
            ? 1U
            : 0U;
    axis->parameters.save_status = PARAMETER_OK;
}

void MotorAxis_Init(MotorAxis *axis)
{
    if (axis->hardware == NULL)
    {
        axis->hardware = &s_board_hardware;
    }
    axis->foc.set_duty = axis->hardware->power.set_duty;
    axis->calibration.write_record = axis->hardware->write_record;
    axis->foc.bus_voltage_filter_alpha = 0.05f;
    axis->foc.bus_current_filter_alpha = 0.05f;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    axis->foc.bus_voltage_filtered_v = NAN;
#endif
    load_axis_configuration(axis);
    axis->calibration.parameters = &axis->parameters;
    MotorCurrentOffsets_Init(
        &axis->current_offsets, &axis->configuration, &axis->foc, BSP_ENABLED_BUS_CURRENT != 0);
    axis->current_offsets.phases_disabled = axis->hardware->power.phases_disabled;
    axis->calibration.drive = (EncoderCalibrationControl){&axis->configuration,
                                                          &axis->foc,
                                                          &axis->motor,
                                                          &axis->rotor_encoder,
                                                          &axis->observer,
                                                          &axis->startup};
    axis->calibration.state_machine = &axis->state_machine;
    axis->calibration.outer = &axis->outer;
    axis->calibration.hall = &axis->linear_hall;
    axis->calibration.output = &axis->output_encoder;
    axis->calibration.record = &axis->calibration.storage.record;
    const MotorStateMachineBindings bindings = {.configuration = &axis->configuration,
                                                .parameter_revision = &axis->parameters.revision,
                                                .motor = &axis->motor,
                                                .foc = &axis->foc,
                                                .speed_pi = &axis->speed_pi,
                                                .rotor_encoder = &axis->rotor_encoder,
                                                .sensorless_startup = &axis->startup,
                                                .outer = &axis->outer,
                                                .calibration = &axis->calibration.session,
                                                .motor_temperature = &axis->motor_temperature,
                                                .output = &axis->output_feedback,
                                                .power = &axis->hardware->power};
    MotorStateMachine_Init(&axis->state_machine, &bindings);
    Encoder_InitFeedback(&axis->configuration.device.encoder,
                         &axis->configuration.model.motor_pole_pairs,
                         &axis->configuration.application.axis_profile,
                         &axis->configuration.application.axis_profile_valid,
                         &axis->rotor_encoder);

    FluxObserver_InitConfigured(&axis->observer, &axis->configuration);
    if (axis->configuration.preset != NULL)
    {
        axis->rotor_encoder.speed_pll_hz = axis->configuration.preset->electrical->speed_pll_hz;
    }
    SensorlessStartup_Reset(&axis->startup);
    Foc_ResetCurrent(&axis->foc);
    PiController_Reset(&axis->speed_pi);
    Foc_ConfigureControllers(&axis->configuration, &axis->foc, &axis->speed_pi);
    Foc_UpdateCurrentLimits(&axis->foc);
    axis->speed_pi.output_min = -1.0f;
    axis->speed_pi.output_max = 1.0f;

    axis->configuration.application.position_error_window_rad = PARAM_APP_POSITION_ERROR_WINDOW_RAD;
    axis->motor.position_velocity_filtered_rad_s = 0.0f;

    MotorOuterLoop_RequestReset(&axis->outer);

    /* 状态机初始化已禁用控制；无轴记录时继续锁存参数故障。 */
    if (!axis->configuration.application.axis_profile_valid)
    {
        MotorFault_Report(&axis->motor, MOTOR_FAULT_INVALID_PARAMETERS);
    }
}

void MotorAxis_SupervisorTick(MotorAxis *axis)
{
#if BSP_ENABLED_MOTOR_TEMPERATURE
    if (axis->state_machine.supervisor_ticks % 20U == 0U)
    {
        float celsius = NAN;
        bool measured = BspAdc_ReadMotorTemperature(&celsius);
        uint32_t now_ms = BspSystem_TimeMs();
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        /* 转换在临界区外完成；遥测、首因与清错事务串行提交。 */
        uint32_t mask = BspSystem_EnterCritical();
#endif
        if (measured)
        {
            axis->motor_temperature.celsius = celsius;
            axis->motor_temperature.sample_ms = now_ms;
            axis->motor_temperature.valid = isfinite(celsius);
        }
        else
        {
            celsius = NAN;
#if MOTOR_FIVE_PROTECTIONS_ENABLED
            axis->motor_temperature.valid = false;
#endif
        }
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        const MotorProtectionSample sample = {
            .kind = MOTOR_PROTECTION_SAMPLE_TEMPERATURE,
            .value.temperature = {.celsius = celsius, .time_ms = now_ms}};
        if (MotorFault_Update(&axis->state_machine.recovery, &axis->motor, &sample))
        {
            axis->hardware->power.disable();
        }
        BspSystem_ExitCritical(mask);
#endif
    }
#endif
    MotorStateMachine_SupervisorTick(&axis->state_machine);
#if OUTER_LOOP_DIVIDER == SUPERVISOR_DIVIDER
    MotorAxis_OuterTick(axis);
#endif
}

static void update_outer_loop_encoder_feedback(MotorAxis *axis)
{
    Encoder_UpdateSlowEstimate(&axis->rotor_encoder);
#if BSP_ENABLED_LINEAR_HALL
    if (MotorAxisPreset_HasLinearHall(axis->configuration.preset))
    {
        uint8_t slot = axis->hall_published_slot;
        axis->hall_read_slot = slot;
        BspSystem_MemoryBarrier();
        OutputEncoderCalibSample sample = axis->hall_samples[slot];
        float sin_counts = (float)sample.sin_counts;
        float cos_counts = (float)sample.cos_counts;
        if (MotorStateMachine_GetCalibrationType(&axis->state_machine) ==
                MOTOR_CALIBRATION_ENCODER_LINEARIZATION &&
            EncoderCalibration_GetPhase(&axis->calibration.session) == CS_OBS_SAMPLE_CW)
        {
            LinearHall_CalibrationSample(&axis->calibration.hall_sweep, sin_counts, cos_counts);
            OutputEncoder_CalibSample(&axis->calibration.storage.output_calibration,
                                      (uint16_t)sample.motor_counts,
                                      sample.sin_counts,
                                      sample.cos_counts);
        }
        LinearHall_Update(&axis->linear_hall, sin_counts, cos_counts);
    }
#endif
    /* 等待现有上电采样窗口结束，避免传感器启动初值参与首次辨圈。 */
    if (!axis->current_offsets.complete || !Encoder_IsOnline(&axis->rotor_encoder) ||
        (axis->configuration.device.encoder.calib_flag & ENC_CALIB_LINEARIZED) == 0U ||
        (axis->output_encoder.params.status & OUTPUT_ENCODER_CAL_OK) == 0U ||
        axis->state_machine.state == MOTOR_STATE_CALIBRATION)
    {
        return;
    }
    uint16_t motor_q15 = axis->rotor_encoder.linearized_q15;
    if (OutputEncoder_IsReady(&axis->output_encoder))
    {
        OutputEncoder_Update(&axis->output_encoder, motor_q15);
    }
    else if (axis->output_encoder.params.gear_ratio == 1.0f ||
             (axis->linear_hall.calibration_success && isfinite(axis->linear_hall.val.sin_cal) &&
              isfinite(axis->linear_hall.val.cos_cal) &&
              (axis->linear_hall.val.sin_cal != 0.0f || axis->linear_hall.val.cos_cal != 0.0f)))
    {
        OutputEncoder_Locate(&axis->output_encoder, motor_q15, axis->linear_hall.val.angle_rad);
    }
}

__attribute__((noinline)) static void update_outer_telemetry(MotorAxis *axis)
{
    uint32_t sample_counter = axis->state_machine.fast_sample_ticks;
    if (sample_counter == axis->output_feedback.sample_counter)
    {
        return;
    }
    uint16_t flags = 0U;
#if BSP_ENABLED_LINEAR_HALL
    if (MotorAxisPreset_HasLinearHall(axis->configuration.preset))
    {
        flags |= 1U << 4;
        const LinearHallSample *hall = &axis->linear_hall.val;
        if (axis->linear_hall.calibration_success &&
            (axis->linear_hall.lut_status & LINEAR_HALL_LUT_OK) != 0U &&
            isfinite(hall->sin_counts) && isfinite(hall->cos_counts) && hall->sin_counts > 0.0f &&
            hall->sin_counts < 4095.0f && hall->cos_counts > 0.0f && hall->cos_counts < 4095.0f &&
            (hall->sin_cal != 0.0f || hall->cos_cal != 0.0f) && isfinite(hall->angle_rad))
        {
            flags |= 1U;
        }
    }
#endif
    OutputEncoder *output = &axis->output_encoder;
    float output_speed_rad_s = NAN;
    if (output->ready && Encoder_IsOnline(&axis->rotor_encoder) &&
        (output->params.status & OUTPUT_ENCODER_CAL_OK) != 0U &&
        (axis->configuration.device.encoder.calib_flag & ENC_CALIB_ALL) == ENC_CALIB_ALL &&
        axis->state_machine.state != MOTOR_STATE_CALIBRATION)
    {
        flags |= 1U << 1;
        output_speed_rad_s = axis->rotor_encoder.mechanical_velocity_continuous_rad_s *
                             ((float)output->params.direction / output->params.gear_ratio);
    }
    output->speed_rad_s = output_speed_rad_s;
    flags |= ((output->params.status & OUTPUT_ENCODER_ZERO_SET) != 0U) ? (1U << 2) : 0U;
    flags |= ((output->params.status & OUTPUT_ENCODER_CAL_OK) != 0U) ? (1U << 3) : 0U;
    float angle = fmodf(axis->linear_hall.val.angle_rad - output->params.zero_rad, 6.283185307f);
    if (angle < 0.0f)
    {
        angle += 6.283185307f;
    }
    MotorOutputTelemetry *fb = &axis->output_feedback;
    fb->hall_position_rad = angle;
    fb->tracked_position_rad = output->position_rad;
    fb->speed_rad_s = output->speed_rad_s;
    fb->zero_rad = output->params.zero_rad;
    fb->gear_ratio = output->params.gear_ratio;
    fb->sample_ms = BspSystem_TimeMs();
    fb->sample_counter = sample_counter;
    fb->flags = flags;
    fb->direction = output->params.direction;
}

void MotorAxis_OuterTick(MotorAxis *axis)
{
    update_outer_loop_encoder_feedback(axis);
    MotorOuterWork *work = &axis->outer_work;
    MotorStateMachine_ReadOuterInputs(&axis->state_machine, work);
    if (work->allowed)
    {
        MotorOuterLoop_SlowTick(&axis->outer,
                                &axis->configuration,
                                &work->motor,
                                &work->speed_pi,
                                &axis->rotor_encoder);
    }
    update_outer_telemetry(axis);
    MotorStateMachine_CommitOuterResult(&axis->state_machine, work);
}

#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma pop
#endif

void MotorAxis_OuterOverrun(MotorAxis *axis)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    axis->state_machine.outer_warnings |= MOTOR_WARNING_OUTER_DELAY;
#else
    (void)axis;
#endif
}

void MotorAxis_SampleFast(MotorAxis *axis)
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    uint32_t sample_cycles = BspSystem_CycleCount();
#endif
    /* 编码器传输与采样和观测器计算重叠。 */
    BspEncoder_Begin();

    MotorVoltage_Update(&axis->foc);
#if !MOTOR_FIVE_PROTECTIONS_ENABLED
    Foc_UpdateCurrentLimits(&axis->foc);
#endif
    /* 自检暂未实现；上电零偏采样在空闲且输出关闭时继续完成。 */
    if (axis->state_machine.state == MOTOR_STATE_IDLE ||
        (MOTOR_FIVE_PROTECTIONS_ENABLED && axis->state_machine.state == MOTOR_STATE_FAULT &&
         axis->motor.control_mode == MOTOR_CONTROL_NONE && axis->hardware->power.phases_disabled()))
    {
        (void)MotorCurrentOffsets_Calibrate(
            &axis->current_offsets, &axis->configuration, &axis->motor);
    }
    if (axis->current_offsets.complete)
    {
        MotorCurrent_Update(&axis->foc);
    }

#if MOTOR_FIVE_PROTECTIONS_ENABLED
    const MotorProtectionSample sample = {
        .kind = MOTOR_PROTECTION_SAMPLE_ELECTRICAL,
        .value.electrical = {.foc = &axis->foc, .cycles = sample_cycles}};
    if (MotorFault_Update(&axis->state_machine.recovery, &axis->motor, &sample))
    {
        axis->hardware->power.disable();
    }
#endif
    bool control_sample_valid =
        !MOTOR_FIVE_PROTECTIONS_ENABLED ||
        (isfinite(axis->foc.bus_voltage_filtered_v) && isfinite(axis->foc.phase_current_a.a) &&
         isfinite(axis->foc.phase_current_a.b) && isfinite(axis->foc.phase_current_a.c));
    if (control_sample_valid)
    {
#if MOTOR_FIVE_PROTECTIONS_ENABLED
        Foc_UpdateCurrentLimits(&axis->foc);
#endif
        Clarke_Transform(&axis->foc.phase_current_a, &axis->foc.current_ab_a);
    }

    /* 编码器闭环使用实测角；标定及无感控制仍更新磁链观测器。 */
    if (control_sample_valid && axis->current_offsets.complete &&
        axis->motor.control_mode != MOTOR_CONTROL_POSITION &&
        axis->motor.control_mode != MOTOR_CONTROL_SPEED)
    {
        float modulation_to_voltage_v = axis->foc.bus_voltage_filtered_v / 1.5f;
        const AlphaBetaVector voltage_ab_v = {axis->foc.mod_ab.alpha * modulation_to_voltage_v,
                                              axis->foc.mod_ab.beta * modulation_to_voltage_v};
        FluxObserver_Update(
            &axis->configuration.model, &axis->foc.current_ab_a, &voltage_ab_v, &axis->observer);
    }

    if (axis->calibration.lut_request_epoch != 0U)
    {
        MotorCalibration_PublishLutFast(&axis->calibration);
    }
    Encoder_Update(&axis->rotor_encoder);
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    /* 本拍角度不可信时不允许继续闭环或标定；空闲保留故障排查和恢复采样。 */
    if (!Encoder_IsOnline(&axis->rotor_encoder) &&
        (axis->state_machine.state == MOTOR_STATE_RUNNING ||
         axis->state_machine.state == MOTOR_STATE_CALIBRATION || axis->state_machine.start_pending))
    {
        MotorFault_Report(&axis->motor, MOTOR_FAULT_ENCODER);
        axis->hardware->power.disable();
    }
#endif
#if BSP_ENABLED_LINEAR_HALL
    if (MotorAxisPreset_HasLinearHall(axis->configuration.preset))
    {
        uint8_t slot = axis->hall_read_slot ^ 1U;
        axis->hall_samples[slot] =
            (OutputEncoderCalibSample){axis->rotor_encoder.directed_q15,
                                       (uint16_t)BspAdc_ReadRawChannel(BSP_ADC_LINEAR_HALL_SIN),
                                       (uint16_t)BspAdc_ReadRawChannel(BSP_ADC_LINEAR_HALL_COS)};
        BspSystem_MemoryBarrier();
        axis->hall_published_slot = slot;
    }
#endif
}

void MotorAxis_ControlFast(MotorAxis *axis)
{
    /* 采样阶段已完成编码器事务，再检查故障并处理本拍启相。 */
    MotorStateMachine_BeginFastTick(&axis->state_machine);

    /* 捕获本拍代际；标定和正常控制互斥执行。 */
    uint32_t work_epoch = axis->state_machine.epoch;
    MotorTaskResult outcome = {MOTOR_TASK_RUNNING, MOTOR_FAULT_NONE};
    bool control_sample_valid =
        !MOTOR_FIVE_PROTECTIONS_ENABLED ||
        (isfinite(axis->foc.bus_voltage_filtered_v) && isfinite(axis->foc.phase_current_a.a) &&
         isfinite(axis->foc.phase_current_a.b) && isfinite(axis->foc.phase_current_a.c));
    /* 测阻有独立无效输入中止，须继续把本拍原始测量交给辨识器。 */
    bool resistance_test = MOTOR_FIVE_PROTECTIONS_ENABLED &&
                           MotorStateMachine_GetCalibrationType(&axis->state_machine) ==
                               MOTOR_CALIBRATION_PHASE_RESISTANCE;
    if (axis->current_offsets.complete && axis->motor.fault_code == MOTOR_FAULT_NONE &&
        (control_sample_valid || resistance_test))
    {
        if (axis->state_machine.state == MOTOR_STATE_RUNNING)
        {
            outcome = MotorControl_Step(&axis->configuration,
                                        &axis->foc,
                                        &axis->motor,
                                        &axis->rotor_encoder,
                                        &axis->observer);
        }
        else if (MotorStateMachine_IsCalibrationRunnable(&axis->state_machine))
        {
            outcome = MotorCalibration_StepFast(&axis->calibration);
        }
        else
        {
            axis->hardware->power.set_duty(0.5f, 0.5f, 0.5f);
        }
    }

    /* 所有分支统一发布，再关断本拍新产生的故障。 */
    MotorStateMachine_FinishFastTick(&axis->state_machine, outcome, work_epoch);
}

#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma push
#pragma O2
#pragma Ospace
#endif

void MotorAxis_ProcessPositionPlan(MotorAxis *axis)
{
    MotorPositionPlan *work = &axis->position_work;
    uint32_t mask = BspSystem_EnterControlCritical();
    bool pending = MotorOuterLoop_TakePositionPlan(&axis->outer, work);
    BspSystem_ExitControlCritical(mask);
    if (pending)
    {
        bool valid = MotorOuterLoop_BuildPositionPlan(work);
        mask = BspSystem_EnterControlCritical();
        bool published = MotorOuterLoop_PublishPositionPlan(&axis->outer, work, valid);
        BspSystem_ExitControlCritical(mask);
        if (published && work->trajectory.recovered_rounded_stop)
        {
            /* 工作副本与查询均由前台独占，诊断复制放在临界区外。 */
            const PositionOtgReference *start = &work->trajectory.reference;
            const float inputs[] = {start->position_rad,
                                    start->speed_rad_s,
                                    start->acceleration_rad_s2,
                                    work->target_rad,
                                    work->limits.speed_rad_s,
                                    work->limits.acceleration_rad_s2,
                                    work->limits.jerk_rad_s3};
            memcpy(axis->last_recovered_plan_inputs, inputs, sizeof(inputs));
            ++axis->recovered_plan_count;
        }
    }
}

#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma pop
#endif
