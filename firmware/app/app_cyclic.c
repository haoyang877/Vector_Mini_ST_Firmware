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

/* 一次会话绑定一次输出零位与电机坐标；正常使能、位置闭环和租约仍归原状态机。 */
static ProtocolCode
arm(MotorStateMachine *machine, uint8_t mode, uint32_t session, uint16_t *detail)
{
    PositionStream *stream = &machine->drive.outer->stream;
    if (stream->mode != 0U)
    {
        if (stream->session != session || stream->mode != mode || stream->disarming ||
            stream->braking)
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
    if (mode == PROTOCOL_CYCLIC_ARM_ACTIVE)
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
        if (outer->plan.state != PLAN_IDLE || outer->stop_shaper.tail_ticks != 0U ||
            !PositionStream_CanTransfer(&outer->position_otg,
                                        machine->drive.motor->position_target_rad,
                                        motor_origin - coordinates.motor_position_rad,
                                        machine->drive.motor->position_velocity_filtered_rad_s,
                                        coordinates.gear_ratio))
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
    return PROTOCOL_RESULT_OK;
}

static ProtocolCode
stream_control(void *context, uint8_t operation, uint32_t session, ProtocolCyclicStatus *status)
{
    MotorStateMachine *machine = context;
    uint32_t mask = BspSystem_EnterControlCritical();
    PositionStream *stream = &machine->drive.outer->stream;
    ProtocolCode result = PROTOCOL_RESULT_OK;
    status->detail = 0U;
    if (operation == PROTOCOL_CYCLIC_ARM_SHADOW || operation == PROTOCOL_CYCLIC_ARM_ACTIVE)
    {
        result = arm(machine, operation, session, &status->detail);
    }
    else if (operation == PROTOCOL_CYCLIC_DISARM)
    {
        if (!session || session != stream->session)
        {
            result = PROTOCOL_RESULT_DENIED;
        }
        else if (stream->mode == PROTOCOL_CYCLIC_ARM_ACTIVE && stream->applied != 0U)
        {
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
    status->flags = (stream->synchronized ? 1U : 0U) | (stream->applied != 0U ? 2U : 0U);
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
    BspSystem_ExitControlCritical(mask);
    return result;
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
                              int32_t output_urad,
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
    if (delta_ms == 0U || delta_ms > 3U)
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
    float wire_magnitude =
        fabsf((float)output_urad * 1.0e-6f) * fabsf(stream->scale) + max_speed * dt;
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
        stream->epoch != machine->epoch)
    {
        ++stream->rejected;
    }
    else
    {
        const ProtocolCyclicAxis *axis = &point->axes[slot];
        PositionOtgReference ref = {axis->position_urad * 1.0e-6f,
                                    axis->speed_urad_s * 1.0e-6f,
                                    axis->acceleration_urad_s2 * 1.0e-6f};
        bool active = stream->mode == PROTOCOL_CYCLIC_ARM_ACTIVE;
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
             !reference_allowed(
                 machine, stream, &ref, axis->position_urad, point->execute_tick_ms)))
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
                                      (point->settled_mask & (1U << slot)) != 0U);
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
        endpoint->cyclic = (ProtocolCyclic){machine, stream_control, stream_sync, stream_point};
    }
#else
    (void)endpoint;
    (void)machine;
#endif
}
