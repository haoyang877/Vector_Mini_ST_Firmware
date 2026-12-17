#include "app_cyclic.h"
#include "bsp_system.h"
#include "scaled_integer.h"
#include "axis_config.h"
#include <float.h>
#include <math.h>
#include <string.h>

#if BSP_BOARD == BSP_BOARD_AT32F456

static int cyclic_slot(const MotorStateMachine *machine)
{
    const MotorConfiguration *config = machine->drive.configuration;
    if (config == NULL || config->preset == NULL)
    {
        return -1;
    }
    unsigned id = config->device.node_id;
    return id >= 5U && id <= 7U && (unsigned)config->preset->joint == (id - 5U) + MOTOR_JOINT_ROLL
               ? (int)(id - 5U)
               : -1;
}

static bool active_session_valid(const MotorStateMachine *machine)
{
    return machine->state == MOTOR_STATE_RUNNING && !machine->stop_pending &&
           !machine->starts_locked && !machine->parameters_updating &&
           machine->drive.motor->control_mode == MOTOR_CONTROL_POSITION &&
           !machine->drive.motor->host_position_unlimited &&
           machine->drive.motor->fault_code == MOTOR_FAULT_NONE && machine->motion_lease_active &&
           (uint32_t)(BspSystem_TimeMs() - machine->motion_renewed_ms) < PROTOCOL_MOTION_LEASE_MS;
}

/* ARM 只在接管时执行。一次会话绑定一次输出零位与电机坐标。 */
static ProtocolCode arm(MotorStateMachine *machine,
                        uint8_t mode,
                        uint32_t session,
                        uint16_t *detail,
                        const ProtocolMitGains *gains)
{
    PositionStream *stream = &machine->drive.outer->stream;
    const bool terminal_integral = gains != NULL && gains->terminal;
    if (stream->mode != 0U)
    {
        if (stream->session != session || stream->mode != mode || stream->disarming ||
            stream->braking || stream->terminal_integral != terminal_integral)
        {
            return PROTOCOL_RESULT_BUSY;
        }
        return stream->epoch == machine->epoch &&
                       (mode == PROTOCOL_CYCLIC_ARM_SHADOW || active_session_valid(machine))
                   ? PROTOCOL_RESULT_OK
                   : PROTOCOL_RESULT_DENIED;
    }
    if (!session || session == stream->session || cyclic_slot(machine) < 0)
    {
        return PROTOCOL_RESULT_DENIED;
    }
    MotorOutputCoordinates coordinates = {0};
    if (mode == PROTOCOL_CYCLIC_ARM_SHADOW)
    {
        if (machine->state != MOTOR_STATE_IDLE || machine->start_pending ||
            !MotorStateMachine_ArePhasesDisabled(machine))
        {
            return PROTOCOL_RESULT_DENIED;
        }
    }
    else if (!active_session_valid(machine) ||
             !MotorStateMachine_ReadOutputCoordinates(machine, &coordinates) ||
             !isfinite(coordinates.output_position_rad) ||
             !isfinite(coordinates.motor_position_rad) || !(coordinates.gear_ratio >= 1.0f) ||
             !isfinite(coordinates.gear_ratio) ||
             (coordinates.direction != 1 && coordinates.direction != -1))
    {
        return PROTOCOL_RESULT_DENIED;
    }
    int32_t captured = 0;
    float motor_origin = 0.0f;
    float scale = coordinates.gear_ratio * coordinates.direction;
    if (mode != PROTOCOL_CYCLIC_ARM_SHADOW)
    {
        /* 驱动现有闭环参考为交接原点。协议整数固定整个会话，重复ARM返回同一值。 */
        motor_origin = machine->drive.motor->position_reference_rad;
        float output_rad = coordinates.output_position_rad +
                           (motor_origin - coordinates.motor_position_rad) / scale;
        ScaledInteger rounded;
        if (!ScaledInteger_Round(output_rad, 1000000U, &rounded) ||
            rounded.magnitude > (uint32_t)INT32_MAX + (rounded.negative ? 1U : 0U))
        {
            return PROTOCOL_RESULT_OUT_OF_RANGE;
        }
        /* 原闭环可以已经使能但仍在收敛。此时保留原会话和轨迹，允许主控稍后再接管。 */
        const MotorOuterLoop *outer = machine->drive.outer;
        if (outer->plan.state != PLAN_IDLE ||
            !PositionStream_CanTransfer(&outer->position_otg,
                                        machine->drive.motor->position_target_rad,
                                        motor_origin - coordinates.motor_position_rad,
                                        machine->drive.motor->position_velocity_filtered_rad_s,
                                        coordinates.gear_ratio,
                                        false))
        {
            *detail = PROTOCOL_CYCLIC_DETAIL_WAIT_SETTLED;
            return PROTOCOL_RESULT_BUSY;
        }
        captured =
            rounded.negative ? (int32_t)(-(int64_t)rounded.magnitude) : (int32_t)rounded.magnitude;
    }
    memset(stream, 0, sizeof(*stream));
    stream->session = session;
    stream->mode = mode;
    stream->epoch = machine->epoch;
    stream->scale = scale;
    stream->motor_origin_rad = motor_origin;
    stream->captured_output_urad = captured;
    if (gains != NULL)
    {
        stream->iq_per_nm = (scale > 0.0f ? 1.0e6f : -1.0e6f) / (float)gains->torque_per_amp;
        stream->kp_a_rad = ((float)gains->kp * 1.0e-6f) * stream->iq_per_nm / scale;
        stream->kd_a_rad_s = ((float)gains->kd * 1.0e-6f) * stream->iq_per_nm / scale;
        /* MIT 内部闭环运行于原生 4 kHz（250 us），将 µA/s 换算为每 250 us 拍允许的电流变化量（A/tick）。 */
        stream->slew_a_per_tick = (float)gains->current_slew * 1.0e-6f * CASCADE_POSITION_LOOP_TS_S;
        stream->terminal_integral = terminal_integral;
        stream->ki_a_rad_s = ((float)gains->terminal_ki * 1.0e-6f) * stream->iq_per_nm / scale;
        stream->integral_limit_a =
            ((float)gains->terminal_limit * 1.0e-6f) * fabsf(stream->iq_per_nm);
        stream->captured_iq_ma =
            (int32_t)roundf(machine->drive.motor->iq_target_a * copysignf(1000.0f, scale));
    }
    return PROTOCOL_RESULT_OK;
}

static ProtocolCode control(void *context,
                            uint8_t operation,
                            uint32_t session,
                            ProtocolCyclicStatus *status,
                            const ProtocolMitGains *gains)
{
    MotorStateMachine *machine = context;
    uint32_t mask = BspSystem_EnterControlCritical();
    PositionStream *stream = &machine->drive.outer->stream;
    ProtocolCode result = PROTOCOL_RESULT_OK;
    status->detail = 0U;
    if (operation == PROTOCOL_CYCLIC_ARM_SHADOW || operation == PROTOCOL_CYCLIC_ARM_ACTIVE ||
        operation == PROTOCOL_CYCLIC_ARM_MIT)
    {
        result = arm(machine, operation, session, &status->detail, gains);
    }
    else if (operation == PROTOCOL_CYCLIC_DISARM)
    {
        if (!session || session != stream->session)
        {
            result = PROTOCOL_RESULT_DENIED;
        }
        else if (stream->mode != PROTOCOL_CYCLIC_ARM_SHADOW && stream->applied != 0U)
        {
            if (!stream->braking)
            {
                stream->terminal_handback = stream->terminal_integral;
            }
            stream->braking = true;
            stream->disarming = true;
            stream->count = 0U;
            result = PROTOCOL_RESULT_ACCEPTED;
        }
        else
        {
            stream->mode = 0U;
            stream->count = 0U;
        }
    }
    status->mode = stream->mode;
    status->flags =
        (stream->synchronized ? 1U : 0U) | (stream->applied != 0U ? 2U : 0U) |
        (stream->mode != 0U && stream->terminal_integral ? PROTOCOL_CYCLIC_FLAG_MIT_TERMINAL : 0U);
    status->last_sequence =
        stream->applied == 0U
            ? 0U
            : (uint16_t)(stream->sequence - (stream->last_ms - stream->applied_ms));
    status->session = stream->session;
    status->last_execute_tick_ms = stream->applied_ms;
    status->received = stream->received;
    status->applied = stream->applied;
    status->rejected = stream->rejected;
    status->missing = stream->missing;
    status->max_late_us = stream->max_late_us;
    status->captured_reference_output_urad = stream->captured_output_urad;
    status->captured_iq_ma = stream->captured_iq_ma;
    BspSystem_ExitControlCritical(mask);
    return result;
}

static ProtocolCode
stream_control(void *context, uint8_t operation, uint32_t session, ProtocolCyclicStatus *status)
{
    return control(context, operation, session, status, NULL);
}

static ProtocolCode stream_control_mit(void *context,
                                       uint32_t session,
                                       const ProtocolMitGains *gains,
                                       ProtocolCyclicStatus *status)
{
    /* 以会话固定增益，避免高速点任意改变闭环增益或电流量程。 */
    if (gains->kp == 0U || gains->kd == 0U || gains->torque_per_amp < 10000U ||
        gains->current_slew == 0U || gains->terminal_ki > 4000000000U ||
        gains->terminal_limit > 2147000000U ||
        ((gains->terminal_ki == 0U) != (gains->terminal_limit == 0U)))
    {
        return PROTOCOL_RESULT_OUT_OF_RANGE;
    }
    return control(context, PROTOCOL_CYCLIC_ARM_MIT, session, status, gains);
}

static void stream_sync(void *context, uint32_t session, uint32_t master_ms)
{
    MotorStateMachine *machine = context;
    uint32_t mask = BspSystem_EnterControlCritical();
    PositionStream *stream = &machine->drive.outer->stream;
    if (stream->mode != 0U && session == stream->session && machine->epoch == stream->epoch)
    {
        PositionStream_Sync(stream, master_ms, machine->outer_ticks);
    }
    else
    {
        ++stream->rejected;
    }
    BspSystem_ExitControlCritical(mask);
}

static bool reference_allowed(const MotorStateMachine *machine,
                              const PositionStream *stream,
                              const PositionOtgReference *value,
                              float output_rad,
                              uint32_t master_ms)
{
    const MotorApplicationConfig *params = &machine->drive.configuration->application;
    float max_speed =
        fminf(params->axis_profile.maximum_speed_rad_s, params->position_maximum_speed_rad_s);
    float max_accel =
        fminf(params->position_acceleration_rad_s2, params->position_deceleration_rad_s2);
    if (!params->axis_profile_valid ||
        !MotorAxisProfile_TargetWithinBounds(&params->axis_profile, value->position_rad) ||
        fabsf(value->speed_rad_s) > max_speed || fabsf(value->acceleration_rad_s2) > max_accel)
    {
        return false;
    }
    if (stream->received == 0U)
    {
        return value->position_rad == stream->motor_origin_rad && value->speed_rad_s == 0.0f &&
               value->acceleration_rad_s2 == 0.0f;
    }
    uint32_t delta_ms = master_ms - stream->last_ms;
    uint32_t max_step = stream->mode == PROTOCOL_CYCLIC_ARM_MIT ? 15U : 3U;
    if (delta_ms == 0U || delta_ms > max_step)
    {
        return false;
    }
    unsigned tail =
        (stream->head + stream->count + POSITION_STREAM_CAPACITY - 1U) % POSITION_STREAM_CAPACITY;
    const PositionOtgReference *old =
        stream->count ? &stream->points[tail].reference : &stream->previous.reference;
    float dt = (float)delta_ms * 0.001f;
    float quantization = 1.1e-6f * fabsf(stream->scale);
    float rounding =
        4.0f * FLT_EPSILON * (1.0f + fabsf(value->position_rad) + fabsf(old->position_rad));
    /* 主控规划与整形分别舍入绝对输出角。按两个端点的幅值估计舍入误差，
     * 前一端点的幅值至多另差一步位移；转换到电机轴后只补偿位置差。 */
    float wire_magnitude = fabsf(output_rad * stream->scale) + max_speed * dt;
    float wire_rounding = 2.0f * FLT_EPSILON * wire_magnitude;
    return fabsf(value->position_rad - old->position_rad - old->speed_rad_s * dt) <=
               0.5f * max_accel * dt * dt + quantization + rounding + wire_rounding &&
           fabsf(value->speed_rad_s - old->speed_rad_s) <= max_accel * dt + quantization &&
           fabsf(value->acceleration_rad_s2 - old->acceleration_rad_s2) <=
               max_accel / POSITION_OTG_ACCEL_RISE_TIME_S * dt + quantization;
}

static void stream_point(void *context, const ProtocolCyclicPoint *point)
{
    MotorStateMachine *machine = context;
    uint32_t mask = BspSystem_EnterControlCritical();
    PositionStream *stream = &machine->drive.outer->stream;
    int slot = cyclic_slot(machine);
    if (!stream->mode || point->session != stream->session || slot < 0 ||
        stream->epoch != machine->epoch || point->mit != (stream->mode == PROTOCOL_CYCLIC_ARM_MIT))
    {
        ++stream->rejected;
    }
    else
    {
        const ProtocolCyclicAxis *axis = &point->axes[slot];
        float output_rad = axis->position_urad * 1.0e-6f;
        PositionOtgReference ref = {output_rad,
                                    axis->speed_urad_s * 1.0e-6f,
                                    axis->dynamics.acceleration_urad_s2 * 1.0e-6f};
        bool active = stream->mode != PROTOCOL_CYCLIC_ARM_SHADOW;
        float feedforward_nm = 0.0f;
        if (point->mit)
        {
            feedforward_nm = axis->dynamics.feedforward_unm * 1.0e-6f;
            ref.acceleration_rad_s2 = 0.0f;
        }
        if (active)
        {
            /* 先以整数取相对位移，保证首帧严格等于驱动持位参考。 */
            int64_t delta_urad = (int64_t)axis->position_urad - stream->captured_output_urad;
            ref.position_rad =
                stream->motor_origin_rad + (float)delta_urad * (1.0e-6f * stream->scale);
            ref.speed_rad_s *= stream->scale;
            ref.acceleration_rad_s2 *= stream->scale;
        }
        if (active &&
            ((stream->received == 0U && axis->position_urad != stream->captured_output_urad) ||
             !active_session_valid(machine) ||
             !reference_allowed(machine, stream, &ref, output_rad, point->execute_tick_ms)))
        {
            ++stream->rejected;
        }
        else
        {
            (void)PositionStream_Push(stream,
                                      ref,
                                      point->execute_tick_ms,
                                      machine->outer_ticks,
                                      point->sequence,
                                      (point->settled_mask & (1U << slot)) != 0U,
                                      feedforward_nm);
        }
    }
    BspSystem_ExitControlCritical(mask);
}
#endif

void AppCyclic_Init(ProtocolEndpoint *endpoint, MotorStateMachine *machine)
{
#if BSP_BOARD == BSP_BOARD_AT32F456
    if (cyclic_slot(machine) >= 0 && machine->drive.outer != NULL)
    {
        endpoint->cyclic = (ProtocolCyclic){.context = machine,
                                            .control = stream_control,
                                            .control_mit = stream_control_mit,
                                            .sync = stream_sync,
                                            .point = stream_point};
    }
#else
    (void)endpoint;
    (void)machine;
#endif
}

void AppCyclic_PublishMit(ProtocolEndpoint *endpoint, MotorStateMachine *machine)
{
#if BSP_BOARD == BSP_BOARD_AT32F456
    PositionStream *stream = &machine->drive.outer->stream;
    uint32_t mask = BspSystem_EnterControlCritical();
    unsigned index = (stream->feedback_head - stream->feedback_count) & 1U;
    const PositionStreamFeedback *feedback = &stream->feedback[index];
    uint32_t age = machine->outer_ticks - feedback->tick;
    /* 外环更新在提交结果时递增 outer_ticks，前台看到的首个可发送拍为 1。 */
    uint32_t slot = (uint32_t)endpoint->node_id - 4U;
    if (stream->mode != PROTOCOL_CYCLIC_ARM_MIT || stream->feedback_count == 0U ||
        stream->braking || age < slot)
    {
        BspSystem_ExitControlCritical(mask);
        return;
    }
    --stream->feedback_count;
    uint32_t sample = feedback->master_ms;
    uint32_t session = stream->session;
    float q = feedback->position_rad;
    float v = feedback->speed_rad_s;
    float budget = machine->drive.configuration->application.current_limit_a;
    BspSystem_ExitControlCritical(mask);

    /* 拒绝无效位置或不能表示的数值，反馈不影响驱动本地控制。 */
    if (!(fabsf(q) < 2147.4835f && fabsf(v) < 32.768f && budget >= 0.0f && budget < 65.536f))
    {
        return;
    }
    uint8_t data[16];
    YgProtocol_WriteU32Le(data, session);
    YgProtocol_WriteU32Le(data + 4U, sample);
    YgProtocol_WriteU32Le(data + 8U, (uint32_t)(int32_t)(q * 1.0e6f));
    YgProtocol_WriteU16Le(data + 12U, (uint16_t)(int16_t)(v * 1000.0f));
    YgProtocol_WriteU16Le(data + 14U, (uint16_t)(budget * 1000.0f));
    const yg_protocol_message_t message = {
        .version = YG_PROTOCOL_VERSION,
        .source_node = endpoint->node_id,
        .destination_node = PROTOCOL_MASTER_ID,
        .message_type = PROTOCOL_CYCLIC_MIT_FEEDBACK,
        .sequence = (uint16_t)sample,
        .payload_length = sizeof(data),
        .payload = data,
    };
    (void)Protocol_QueueMessage(endpoint, &message, 2U);
#else
    (void)endpoint;
    (void)machine;
#endif
}
