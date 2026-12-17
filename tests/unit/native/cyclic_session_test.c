#include "app_cyclic.h"
#include "bsp_system.h"
/* 原生优化构建也要实际检查协议应答和负向用例。 */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t s_ms;
static bool s_phases_off = true;
static MotorOutputCoordinates s_coordinates = {
    .output_position_rad = 0.5f, .motor_position_rad = 2.0f, .gear_ratio = 12.0f, .direction = -1};
uint32_t BspSystem_TimeMs(void)
{
    return s_ms;
}
uint32_t BspSystem_EnterControlCritical(void)
{
    return 0U;
}
void BspSystem_ExitControlCritical(uint32_t saved_state)
{
    (void)saved_state;
}
bool MotorStateMachine_ArePhasesDisabled(const MotorStateMachine *machine)
{
    (void)machine;
    return s_phases_off;
}
bool MotorStateMachine_ReadOutputCoordinates(const MotorStateMachine *machine,
                                             MotorOutputCoordinates *out)
{
    (void)machine;
    *out = s_coordinates;
    return true;
}

/* 同一套线路事件喂三个实际角色，包括影子旁路和定位会话坐标变换。 */
static void test_reference_stream(MotorJointType role, unsigned node)
{
    MotorConfiguration config = {0};
    MotorStateMachine machine = {0};
    MotorOuterLoop outer = {0};
    MotorControlState motor = {0};
    ProtocolEndpoint endpoint = {0};
    ProtocolCyclicStatus status = {0};
    MotorAxisPreset preset = {.joint = role};
    config.device.node_id = node;
    config.preset = &preset;
    config.application.axis_profile_valid = true;
    config.application.axis_profile.maximum_speed_rad_s = 5.0f;
    config.application.position_maximum_speed_rad_s = 5.0f;
    config.application.axis_profile.minimum_position_rad = -3.0f;
    config.application.axis_profile.maximum_position_rad = 3.0f;
    config.application.position_acceleration_rad_s2 = 5.0f;
    config.application.position_deceleration_rad_s2 = 5.0f;
    config.application.position_error_window_rad = 0.001f;
    machine.drive.outer = &outer;
    machine.drive.motor = &motor;
    machine.drive.configuration = &config;
    machine.state = MOTOR_STATE_IDLE;
    machine.outer_ticks = 100;
    AppCyclic_Init(&endpoint, &machine);
    ProtocolCyclic *service = &endpoint.cyclic;
    assert(service->control != NULL);
    assert(service->control(&machine, 2, 21, &status) == PROTOCOL_RESULT_DENIED);
    assert(service->control(&machine, 1, 21, &status) == PROTOCOL_RESULT_OK);
    service->sync(&machine, 21, 0xfffffff0U);
    ProtocolCyclicPoint point = {.session = 21, .sequence = 65535, .execute_tick_ms = 0xfffffff3U};
    unsigned slot = node - 5;
    point.axes[slot].position_urad = 1000000;
    service->point(&machine, &point);
    service->point(&machine, &point);
    point.session = 22;
    service->point(&machine, &point);
    point.session = 21;
    point.sequence = 1;
    point.execute_tick_ms += 2;
    point.axes[slot].position_urad = 3000000;
    service->point(&machine, &point);
    assert(service->control(&machine, 1, 21, &status) == PROTOCOL_RESULT_OK &&
           status.received == 2 && status.rejected == 2);
    assert(service->control(&machine, 3, 22, &status) == PROTOCOL_RESULT_DENIED);
    for (unsigned i = 100; i <= 116; i++)
    {
        PositionStream_Tick(&outer.stream, i);
    }
    assert(fabsf(outer.stream.reference.position_rad - 2.0f) < 1e-5f);
    service->control(&machine, 0, 0, &status);
    assert(status.applied == 1 && status.last_sequence == 65535 && status.missing == 1);
    PositionStream_Tick(&outer.stream, 120);
    PositionStream_Tick(&outer.stream, 121);
    assert(outer.stream.braking);
    service->control(&machine, 0, 0, &status);
    assert(status.applied == 2 && status.last_sequence == 1 && status.missing == 2);
    assert(motor.iq_target_a == 0 && s_phases_off);
    assert(service->control(&machine, 3, 21, &status) == PROTOCOL_RESULT_OK);
    assert(service->control(&machine, 1, 21, &status) == PROTOCOL_RESULT_DENIED);
    s_phases_off = false;
    machine.state = MOTOR_STATE_RUNNING;
    machine.motion_lease_active = true;
    motor.control_mode = MOTOR_CONTROL_POSITION;
    /* 关相影子会话已经退出。仅“旧闭环尚未收敛”可等待，叠加权限或坐标问题仍须拒绝。 */
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_BUSY &&
           status.detail == PROTOCOL_CYCLIC_DETAIL_WAIT_SETTLED && status.mode == 0 &&
           status.session == 21);
    motor.host_position_unlimited = true;
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_DENIED && !status.detail);
    motor.host_position_unlimited = false;
    s_ms = PROTOCOL_MOTION_LEASE_MS;
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_DENIED && !status.detail);
    s_ms = 0;
    s_coordinates.direction = 0;
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_DENIED && !status.detail);
    s_coordinates.direction = -1;
    motor.position_reference_rad = INFINITY;
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_OUT_OF_RANGE &&
           !status.detail);
    /* mrad 反馈会把 0.49951 rad 显示为 0.500 rad；使用握手整数可精确接上原参考。 */
    motor.position_reference_rad = 2.00588f;
    motor.position_target_rad = motor.position_reference_rad;
    outer.position_otg.target_rad = motor.position_target_rad;
    outer.position_otg.finished = true;
    outer.plan.state = PLAN_QUEUED;
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_BUSY);
    outer.plan.state = PLAN_IDLE;
    motor.position_velocity_filtered_rad_s = 0.011f * s_coordinates.gear_ratio;
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_BUSY);
    motor.position_velocity_filtered_rad_s = 0.0f;
    s_coordinates.motor_position_rad = 2.1f;
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_BUSY);
    s_coordinates.motor_position_rad = 2.0f;
    assert(!motor.position_target_reached);
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_OK);
    assert(status.captured_reference_output_urad == 499510);
    assert(service->control(&machine, 2, 22, &status) == PROTOCOL_RESULT_OK &&
           status.captured_reference_output_urad == 499510);
    assert(service->control(&machine, 2, 23, &status) == PROTOCOL_RESULT_BUSY && !status.detail);
    service->sync(&machine, 22, 0);
    point = (ProtocolCyclicPoint){.session = 22, .sequence = 42, .execute_tick_ms = 3};
    point.axes[slot].position_urad = 500000;
    service->point(&machine, &point);
    assert(outer.stream.received == 0);
    point.axes[slot].position_urad = status.captured_reference_output_urad;
    service->point(&machine, &point);
    assert(outer.stream.received == 1 &&
           outer.stream.points[0].reference.position_rad == motor.position_reference_rad);
    point.sequence++;
    point.execute_tick_ms++;
    point.axes[slot].dynamics.acceleration_urad_s2 = 1000;
    service->point(&machine, &point);
    PositionStream_Tick(&outer.stream, 112);
    PositionStream_Tick(&outer.stream, 114);
    assert(outer.stream.applied == 1 &&
           fabsf(outer.stream.reference.acceleration_rad_s2 + 0.006f) < 1e-6f);
    s_ms = PROTOCOL_MOTION_LEASE_MS;
    point.sequence++;
    point.execute_tick_ms++;
    service->point(&machine, &point);
    assert(outer.stream.received == 2);
    assert(service->control(&machine, 3, 22, &status) == PROTOCOL_RESULT_ACCEPTED &&
           outer.stream.braking);
    s_ms = 0;
    s_phases_off = true;
    preset.joint = MOTOR_JOINT_LIFT;
    endpoint = (ProtocolEndpoint){0};
    AppCyclic_Init(&endpoint, &machine);
    assert(endpoint.cyclic.control == NULL);
}
/* 从已消费的前一条线路参考继续收实际 Type202 槽，保留整数相对原点变换。 */
static bool accepts_next_yaw(int32_t origin, ProtocolCyclicAxis previous, ProtocolCyclicAxis next)
{
    MotorAxisPreset preset = {.joint = MOTOR_JOINT_YAW};
    MotorConfiguration config = {.preset = &preset, .device = {.node_id = 7}};
    MotorOuterLoop outer = {0};
    MotorControlState motor = {.control_mode = MOTOR_CONTROL_POSITION};
    MotorStateMachine machine = {.state = MOTOR_STATE_RUNNING, .motion_lease_active = true};
    ProtocolEndpoint endpoint = {0};
    config.application.axis_profile_valid = true;
    config.application.axis_profile.minimum_position_rad = -56.0f;
    config.application.axis_profile.maximum_position_rad = 56.0f;
    config.application.axis_profile.maximum_speed_rad_s = 41.887f;
    config.application.position_maximum_speed_rad_s = 41.887f;
    config.application.position_acceleration_rad_s2 = 41.887f;
    config.application.position_deceleration_rad_s2 = 41.887f;
    machine.drive.configuration = &config;
    machine.drive.outer = &outer;
    machine.drive.motor = &motor;
    AppCyclic_Init(&endpoint, &machine);
    PositionStream *stream = &outer.stream;
    stream->mode = PROTOCOL_CYCLIC_ARM_ACTIVE;
    stream->session = 9U;
    stream->scale = 40.0f;
    stream->captured_output_urad = origin;
    PositionStream_Sync(stream, 0, 0);
    stream->received = 1U;
    stream->previous.reference = (PositionOtgReference){
        (float)((int64_t)previous.position_urad - origin) * (1.0e-6f * stream->scale),
        previous.speed_urad_s * 1.0e-6f * stream->scale,
        previous.dynamics.acceleration_urad_s2 * 1.0e-6f * stream->scale};
    ProtocolCyclicPoint point = {.session = 9U, .sequence = 1U, .execute_tick_ms = 1U};
    point.axes[2] = next;
    endpoint.cyclic.point(&machine, &point);
    return stream->received == 2U && stream->rejected == 0U;
}

static void test_absolute_position_rounding(void)
{
    /* Yaw 负向回零的真实相邻点，局部位置残差 1.778 µrad，v1.13.3 会误拒。 */
    const int32_t origin = 6283000;
    ProtocolCyclicAxis prior = {6252910, 233778, {-1045452}};
    ProtocolCyclicAxis next = {6253142, 232732, {-1045452}};
    assert(accepts_next_yaw(origin, prior, next));
    assert(accepts_next_yaw(-origin,
                            (ProtocolCyclicAxis){-6252910, -233778, {1045452}},
                            (ProtocolCyclicAxis){-6253142, -232732, {1045452}}));
    next.position_urad -= 6;
    assert(!accepts_next_yaw(origin, prior, next));
    next = (ProtocolCyclicAxis){6253142, 237000, {-1045452}};
    assert(!accepts_next_yaw(origin, prior, next));
    next = (ProtocolCyclicAxis){6253142, 232732, {-1000000}};
    assert(!accepts_next_yaw(origin, prior, next));
    /* 同一残差平移到零附近不再适用整圈的余量。 */
    assert(!accepts_next_yaw(0,
                             (ProtocolCyclicAxis){-30090, 233778, {-1045452}},
                             (ProtocolCyclicAxis){-29858, 232732, {-1045452}}));
    /* 线路两端均可接受静止输出；2 mrad 突跳在最宽的单精度间隔处仍被拒。 */
    for (int sign = -1; sign <= 1; sign += 2)
    {
        int32_t edge = sign < 0 ? INT32_MIN : INT32_MAX;
        prior = (ProtocolCyclicAxis){edge, 0, {0}};
        assert(accepts_next_yaw(edge, prior, prior));
        next = (ProtocolCyclicAxis){edge - sign * 2000, 0, {0}};
        assert(!accepts_next_yaw(edge, prior, next));
    }
}

/* 同时跨过两种时标的回绕；重锁只改变新点的时标，已发布的两段插值必须按原拍执行。 */
static void test_bounded_clock_slew(int phase)
{
    const uint32_t master = UINT32_MAX - 70U, local = UINT32_MAX - 300U;
    const int direction = phase > 0 ? 1 : -1;
    PositionStream stream = {.mode = PROTOCOL_CYCLIC_ARM_SHADOW};
    PositionOtgReference reference = {0};
    PositionStream_Sync(&stream, master, local);
    PositionStream_Sync(&stream, master + 50U, local + 200U + phase);
    PositionStream_Sync(&stream, master + 50U, local + 200U);
    PositionStream_Sync(&stream, master + 49U, local + 196U);
    assert(stream.master_ms == master && stream.local_tick == local && stream.rejected == 1U);

    uint32_t now = local + 400U + phase;
    assert(PositionStream_Push(&stream, reference, master + 104U, now, 65535U, true, 0.0f));
    uint32_t old_due = stream.points[0].tick;
    PositionStream_Sync(&stream, master + 100U, now);
    assert(stream.master_ms == master + 100U && stream.local_tick == local + 400U + direction);
    assert(PositionStream_Push(&stream, reference, master + 105U, now, 0, true, 0.0f));
    assert(stream.points[0].tick == old_due && old_due == local + 416U);
    assert(stream.points[1].tick == old_due + 4U + direction);
    uint32_t last_due = stream.points[1].tick;
    for (; now != last_due + 2U; ++now)
    {
        PositionStream_Tick(&stream, now);
    }
    assert(stream.applied == 2U && stream.braking && stream.missing == 1U);

    /* 后续独立同步可渐进消除同一方向的偏移，但不能解除已经触发的断流制动。 */
    for (int i = 2; i <= direction * phase; ++i)
    {
        uint32_t ms = 50U * (uint32_t)(i + 1);
        PositionStream_Sync(&stream, master + ms, local + 4U * ms + phase);
        assert(stream.local_tick == local + 4U * ms + i * direction);
    }
    assert(!PositionStream_Push(
        &stream, reference, stream.master_ms + 4U, stream.local_tick, 1, true, 0.0f));
    assert(stream.braking && stream.applied == 2U && stream.rejected == 2U);
}

yg_protocol_result_t Protocol_QueueMessage(ProtocolEndpoint *endpoint,
                                           const yg_protocol_message_t *message,
                                           uint8_t priority)
{
    (void)endpoint;
    (void)message;
    (void)priority;
    return YG_PROTOCOL_OK;
}

static void test_mit_feedback_and_watchdog(void)
{
    PositionStream stream = {.mode = PROTOCOL_CYCLIC_ARM_MIT, .terminal_integral = true};
    PositionOtgReference reference = {.speed_rad_s = 2.0f};
    PositionStream_Sync(&stream, 100U, 1000U);
    assert(PositionStream_Push(&stream, reference, 101U, 1000U, 1U, false, -0.5f));
    assert(PositionStream_Push(&stream, reference, 102U, 1000U, 2U, false, 0.5f));
    PositionStream_Tick(&stream, 1004U);
    assert(stream.applied == 1U && stream.feedforward_nm == -0.5f);
    /* 中间 250 us 子拍按 4 kHz 线性插值参考与前馈，消除 1 kHz 零阶保持滞后。 */
    PositionStream_Tick(&stream, 1006U);
    assert(fabsf(stream.feedforward_nm) < 1.0e-6f);
    PositionStream_Tick(&stream, 1008U);
    assert(stream.applied == 2U && stream.feedforward_nm == 0.5f);
    for (uint32_t now = 1009U; now < 1068U; ++now)
    {
        PositionStream_Tick(&stream, now);
        assert(!stream.braking);
    }
    /* 队列暂空后最多外推 2 ms（8 拍）至 0.004 rad，15 ms 超时触发断流制动。 */
    assert(fabsf(stream.reference.position_rad - 0.004f) < 1.0e-6f);
    assert(PositionStream_Push(&stream, reference, 117U, 1067U, 17U, false, 0.7f));
    PositionStream_Tick(&stream, 1068U);
    assert(stream.braking && stream.disarming && !stream.terminal_handback &&
           stream.applied == 2U && stream.count == 0U);
}

static void test_inconsistent_sync(void)
{
    PositionStream stream = {0};
    PositionStream_Sync(&stream, 0, 0);
    PositionStream_Sync(&stream, 50, 208);
    PositionStream_Sync(&stream, 100, 392);
    PositionStream_Sync(&stream, 150, 613);
    PositionStream_Sync(&stream, 200, 792);
    PositionStream_Sync(&stream, 250, 989);
    PositionStream_Sync(&stream, 251, 993);
    PositionStream_Sync(&stream, 352, 1397);
    assert(stream.rejected == 7U && stream.master_ms == 0U && stream.local_tick == 0U);
    PositionStream_Sync(&stream, 402, 1604);
    assert(stream.master_ms == 402U && stream.local_tick == 1607U);
    PositionStream_Sync(&stream, 452, 1800);
    assert(stream.master_ms == 402U && stream.local_tick == 1607U && stream.rejected == 8U);
}

static void test_clock_session_isolation(void)
{
    MotorAxisPreset preset = {.joint = MOTOR_JOINT_ROLL};
    MotorConfiguration config = {.device = {.node_id = 5}, .preset = &preset};
    MotorOuterLoop outer = {0};
    MotorStateMachine machine = {.state = MOTOR_STATE_IDLE};
    ProtocolEndpoint endpoint = {0};
    ProtocolCyclicStatus status = {0};
    machine.drive.outer = &outer;
    machine.drive.configuration = &config;
    AppCyclic_Init(&endpoint, &machine);
    ProtocolCyclic *service = &endpoint.cyclic;
    assert(service->control(&machine, 1, 41, &status) == PROTOCOL_RESULT_OK);
    service->sync(&machine, 41, 0);
    machine.outer_ticks = 208;
    service->sync(&machine, 41, 50);
    machine.outer_ticks = 408;
    service->sync(&machine, 99, 100);
    ++machine.epoch;
    service->sync(&machine, 41, 100);
    assert(outer.stream.master_ms == 0 && outer.stream.rejected == 3);
    assert(service->control(&machine, 3, 41, &status) == PROTOCOL_RESULT_OK);
    assert(service->control(&machine, 1, 42, &status) == PROTOCOL_RESULT_OK);
    machine.outer_ticks = 1000;
    service->sync(&machine, 42, 200);
    machine.outer_ticks = 1208;
    service->sync(&machine, 42, 250);
    assert(outer.stream.master_ms == 200 && outer.stream.local_tick == 1000 &&
           outer.stream.rejected == 1);
}

/* 用实际会话回调核对接管所有权、负向坐标换算和重复请求。 */
static void test_mit_terminal_ownership(void)
{
    MotorAxisPreset preset = {.joint = MOTOR_JOINT_ROLL};
    MotorConfiguration config = {.device = {.node_id = 5}, .preset = &preset};
    MotorOuterLoop outer = {0};
    MotorControlState motor = {.control_mode = MOTOR_CONTROL_POSITION,
                               .position_reference_rad = 2.0f,
                               .position_target_rad = 2.0f};
    MotorStateMachine machine = {.state = MOTOR_STATE_RUNNING, .motion_lease_active = true};
    ProtocolEndpoint endpoint = {0};
    ProtocolCyclicStatus status = {0};
    machine.drive.outer = &outer;
    machine.drive.configuration = &config;
    machine.drive.motor = &motor;
    outer.position_otg.finished = true;
    outer.position_otg.target_rad = 2.0f;
    s_coordinates = (MotorOutputCoordinates){.output_position_rad = 0.5f,
                                             .motor_position_rad = 2.0f,
                                             .gear_ratio = 12.0f,
                                             .direction = -1};
    s_ms = 0;
    AppCyclic_Init(&endpoint, &machine);
    ProtocolCyclic *service = &endpoint.cyclic;
    ProtocolMitGains gains = {.kp = 12000000U,
                              .kd = 1200000U,
                              .torque_per_amp = 500000U,
                              .current_slew = 60000000U,
                              .terminal_ki = 12000000U,
                              .terminal = true};
    assert(service->control_mit(&machine, 51, &gains, &status) == PROTOCOL_RESULT_OUT_OF_RANGE);
    gains.terminal_limit = 1000000U;
    assert(service->control_mit(&machine, 51, &gains, &status) == PROTOCOL_RESULT_OK);
    assert(status.flags == PROTOCOL_CYCLIC_FLAG_MIT_TERMINAL && outer.stream.integral_a == 0.0f);
    assert(fabsf(outer.stream.ki_a_rad_s - 2.0f) < 1.0e-6f &&
           fabsf(outer.stream.integral_limit_a - 2.0f) < 1.0e-6f);
    outer.stream.integral_a = 0.1f;
    assert(service->control_mit(&machine, 51, &gains, &status) == PROTOCOL_RESULT_OK &&
           outer.stream.integral_a == 0.1f);
    gains.terminal = false;
    gains.terminal_ki = 0U;
    gains.terminal_limit = 0U;
    assert(service->control_mit(&machine, 51, &gains, &status) == PROTOCOL_RESULT_BUSY);
    assert(service->control(&machine, PROTOCOL_CYCLIC_DISARM, 51, &status) == PROTOCOL_RESULT_OK &&
           status.flags == 0U);
    assert(service->control_mit(&machine, 52, &gains, &status) == PROTOCOL_RESULT_OK &&
           status.flags == 0U && outer.stream.integral_a == 0.0f);
    outer.stream.applied = 1U;
    assert(service->control(&machine, PROTOCOL_CYCLIC_DISARM, 52, &status) ==
               PROTOCOL_RESULT_ACCEPTED &&
           !outer.stream.terminal_handback);
    outer.stream = (PositionStream){
        .mode = PROTOCOL_CYCLIC_ARM_MIT, .session = 53U, .applied = 1U, .terminal_integral = true};
    assert(service->control(&machine, PROTOCOL_CYCLIC_DISARM, 52, &status) ==
               PROTOCOL_RESULT_DENIED &&
           !outer.stream.terminal_handback);
    assert(service->control(&machine, PROTOCOL_CYCLIC_DISARM, 53, &status) ==
               PROTOCOL_RESULT_ACCEPTED &&
           outer.stream.terminal_handback);
    outer.stream = (PositionStream){.mode = PROTOCOL_CYCLIC_ARM_MIT,
                                    .session = 54U,
                                    .applied = 1U,
                                    .braking = true,
                                    .disarming = true,
                                    .terminal_integral = true};
    assert(service->control(&machine, PROTOCOL_CYCLIC_DISARM, 54, &status) ==
               PROTOCOL_RESULT_ACCEPTED &&
           !outer.stream.terminal_handback);
}

/**
 * @brief 验证 MIT 500 Hz（2 ms）下发时的 4 kHz 8 步线性插值、零误计 missing 与真实丢包统计，
 *        以及 1 kHz 流在第 2 帧即丢包时的周期自动回落与丢包补计。
 */
static void test_mit_500hz_stride_and_loss(void)
{
    PositionStream stream = {.mode = PROTOCOL_CYCLIC_ARM_MIT, .terminal_integral = true};
    PositionStream_Sync(&stream, 100U, 1000U);
    PositionOtgReference ref0 = {.position_rad = 0.0f, .speed_rad_s = 1.0f};
    PositionOtgReference ref1 = {.position_rad = 0.002f, .speed_rad_s = 1.0f};
    PositionOtgReference ref2 = {.position_rad = 0.004f, .speed_rad_s = 1.0f};
    PositionOtgReference ref4 = {.position_rad = 0.008f, .speed_rad_s = 1.0f};
    PositionOtgReference ref7 = {.position_rad = 0.014f, .speed_rad_s = 1.0f};

    assert(PositionStream_Push(&stream, ref0, 102U, 1000U, 10U, false, 0.0f));
    assert(PositionStream_Push(&stream, ref1, 104U, 1000U, 12U, false, 0.8f));
    assert(PositionStream_Push(&stream, ref2, 106U, 1000U, 14U, false, 1.6f));
    assert(stream.received == 3U && stream.period_ms == 2U && stream.missing == 0U &&
           stream.rejected == 0U);

    /* 2 ms 间隔内按 4 kHz（8 拍）线性插值：第 1012 拍位于 1008 与 1016 的正中点。 */
    PositionStream_Tick(&stream, 1008U);
    assert(stream.applied == 1U && fabsf(stream.feedforward_nm) < 1.0e-6f);
    PositionStream_Tick(&stream, 1012U);
    assert(fabsf(stream.reference.position_rad - 0.001f) < 1.0e-6f &&
           fabsf(stream.feedforward_nm - 0.4f) < 1.0e-6f);
    PositionStream_Tick(&stream, 1016U);
    assert(stream.applied == 2U && fabsf(stream.feedforward_nm - 0.8f) < 1.0e-6f);

    /* 500 Hz 真实丢 1 帧（step=4 -> missing += 1）与丢 2 帧（step=6 -> missing += 2）。 */
    assert(PositionStream_Push(&stream, ref4, 110U, 1016U, 18U, false, 1.6f));
    assert(stream.missing == 1U && stream.period_ms == 2U);
    assert(PositionStream_Push(&stream, ref7, 116U, 1032U, 24U, false, 1.6f));
    assert(stream.missing == 3U && stream.period_ms == 2U);

    /* 1 kHz 流在第 2 帧就丢包（step=2 后紧跟 step=1）时自动回落至 1 ms 并补计 1 帧丢失。 */
    PositionStream fast = {.mode = PROTOCOL_CYCLIC_ARM_MIT, .terminal_integral = true};
    PositionStream_Sync(&fast, 200U, 2000U);
    assert(PositionStream_Push(&fast, ref0, 202U, 2000U, 1U, false, 0.0f));
    assert(PositionStream_Push(&fast, ref1, 204U, 2000U, 3U, false, 0.2f));
    assert(fast.period_ms == 2U && fast.missing == 0U);
    assert(PositionStream_Push(&fast, ref2, 205U, 2000U, 4U, false, 0.4f));
    assert(fast.period_ms == 1U && fast.missing == 1U);
}

int main(void)
{
    test_reference_stream(MOTOR_JOINT_ROLL, 5);
    test_reference_stream(MOTOR_JOINT_PITCH, 6);
    test_reference_stream(MOTOR_JOINT_YAW, 7);
    test_absolute_position_rounding();
    test_bounded_clock_slew(12);
    test_bounded_clock_slew(-12);
    test_inconsistent_sync();
    test_mit_feedback_and_watchdog();
    test_mit_500hz_stride_and_loss();
    test_clock_session_isolation();
    test_mit_terminal_ownership();
    puts("PASS cyclic session, shadow, future clock, loss, wrap, interpolation, role and lease");
    return 0;
}
