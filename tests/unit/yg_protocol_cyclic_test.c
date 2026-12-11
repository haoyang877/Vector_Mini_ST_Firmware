/* Type 200/201/202 单帧收发、字节序及权限边界。通过装配替身观测路由。 */
#define CYCLIC_TEST_SESSION 0x12345678UL
#define CYCLIC_TEST_TICK 0x10203040UL

typedef struct
{
    unsigned controls, clocks, points;
    bool waiting;
    ProtocolCyclicPoint last;
} CyclicProbe;

static ProtocolCode cyclic_control_probe(void *context,
                                         uint8_t operation,
                                         uint32_t session,
                                         ProtocolCyclicStatus *status)
{
    CyclicProbe *probe = context;
    assert((operation == PROTOCOL_CYCLIC_ARM_SHADOW || operation == PROTOCOL_CYCLIC_ARM_ACTIVE) &&
           session == CYCLIC_TEST_SESSION);
    ++probe->controls;
    if (probe->waiting)
    {
        status->detail = PROTOCOL_CYCLIC_DETAIL_WAIT_SETTLED;
        return PROTOCOL_RESULT_BUSY;
    }
    *status = (ProtocolCyclicStatus){.mode = operation,
                                     .flags = 3U,
                                     .last_sequence = 65534U,
                                     .session = session,
                                     .last_execute_tick_ms = CYCLIC_TEST_TICK,
                                     .received = 19U,
                                     .applied = 17U,
                                     .rejected = 1U,
                                     .missing = 2U,
                                     .max_late_us = 250U,
                                     .captured_reference_output_urad = -123451};
    return PROTOCOL_RESULT_OK;
}

static ProtocolCode cyclic_mit_control_probe(void *context,
                                             uint32_t session,
                                             const ProtocolMitGains *gains,
                                             ProtocolCyclicStatus *status)
{
    assert(gains->kp == 2000000U && gains->kd == 100000U && gains->torque_per_amp == 1000000U &&
           gains->current_slew == 50000000U);
    ProtocolCode result =
        cyclic_control_probe(context, PROTOCOL_CYCLIC_ARM_ACTIVE, session, status);
    status->mode = PROTOCOL_CYCLIC_ARM_MIT;
    status->captured_iq_ma = -200;
    if (gains->terminal)
    {
        assert(gains->terminal_ki == 12500000U && gains->terminal_limit == 900000U);
        status->flags |= PROTOCOL_CYCLIC_FLAG_MIT_TERMINAL;
    }
    else
    {
        assert(gains->terminal_ki == 0U && gains->terminal_limit == 0U);
    }
    return result;
}

static void cyclic_sync_probe(void *context, uint32_t session, uint32_t master_tick_ms)
{
    CyclicProbe *probe = context;
    assert(session == CYCLIC_TEST_SESSION && master_tick_ms == CYCLIC_TEST_TICK - 3U);
    ++probe->clocks;
}

static void cyclic_point_probe(void *context, const ProtocolCyclicPoint *point)
{
    CyclicProbe *probe = context;
    ++probe->points;
    probe->last = *point;
}

static void cyclic_print_frame(const char *name, const BspCanFrame *frame)
{
    printf("CYCLIC %s ", name);
    for (unsigned i = 0U; i < frame->length; ++i)
    {
        printf("%02x", frame->data[i]);
    }
    puts("");
}

static yg_protocol_result_t cyclic_receive(yg_protocol_message_t request, const char *vector)
{
    BspCanFrame frame;
    assert(encode_can_frame(&request, 2U, &frame) == YG_PROTOCOL_OK);
    if (vector != NULL)
    {
        cyclic_print_frame(vector, &frame);
    }
    return handle_can_request(&endpoint, &frame);
}

static void cyclic_expect_error(yg_protocol_message_t request, ProtocolCode code)
{
    BspCanFrame reply;
    yg_protocol_message_t decoded;
    assert(cyclic_receive(request, NULL) == YG_PROTOCOL_OK);
    assert(queue_pop(&endpoint.tx_queue, &reply));
    assert(decode_can_frame(&reply, request.source_node, &decoded) == YG_PROTOCOL_OK);
    assert(decoded.payload_length == 4U && YgProtocol_ReadU16Le(decoded.payload) == code);
}

static void cyclic_position_contract(void)
{
    assert(test_reset_protocol(5U));
    CyclicProbe probe = {0};
    endpoint.cyclic = (ProtocolCyclic){.context = &probe,
                                       .control = cyclic_control_probe,
                                       .control_mit = cyclic_mit_control_probe,
                                       .sync = cyclic_sync_probe,
                                       .point = cyclic_point_probe};
    uint8_t payload[46] = {PROTOCOL_CYCLIC_ARM_SHADOW};
    YgProtocol_WriteU32Le(payload + 4U, CYCLIC_TEST_SESSION);
    yg_protocol_message_t request = {1U,
                                     YG_PROTOCOL_FLAGS_ACK_REQUEST,
                                     2U,
                                     5U,
                                     PROTOCOL_CYCLIC_CONTROL,
                                     65532U,
                                     8U,
                                     0U,
                                     payload};
    cyclic_expect_error(request, PROTOCOL_RESULT_UNSUPPORTED);
    endpoint.device.capabilities.features |= PROTOCOL_FEATURE_CYCLIC_POSITION;
    request.source_node = 3U;
    cyclic_expect_error(request, PROTOCOL_RESULT_FORBIDDEN);
    request.source_node = 2U;
    request.payload_length = 7U;
    cyclic_expect_error(request, PROTOCOL_RESULT_BAD_LENGTH);
    request.payload_length = 8U;
    payload[2] = 1U;
    cyclic_expect_error(request, PROTOCOL_RESULT_BAD_FIELD);
    payload[2] = 0U;
    assert(cyclic_receive(request, "arm_shadow") == YG_PROTOCOL_OK);
    BspCanFrame reply;
    assert(queue_pop(&endpoint.tx_queue, &reply));
    cyclic_print_frame("control_reply", &reply);
    payload[0] = PROTOCOL_CYCLIC_ARM_ACTIVE;
    request.sequence = 300U;
    assert(cyclic_receive(request, "arm_active") == YG_PROTOCOL_OK);
    assert(queue_pop(&endpoint.tx_queue, &reply));
    cyclic_print_frame("active_reply", &reply);
    probe.waiting = true;
    ++request.sequence;
    assert(cyclic_receive(request, NULL) == YG_PROTOCOL_OK);
    assert(queue_pop(&endpoint.tx_queue, &reply));
    assert(YgProtocol_ReadU16Le(reply.data + 10U) == 4U &&
           YgProtocol_ReadU16Le(reply.data + 16U) == PROTOCOL_RESULT_BUSY &&
           YgProtocol_ReadU16Le(reply.data + 18U) == PROTOCOL_CYCLIC_DETAIL_WAIT_SETTLED);
    cyclic_print_frame("active_wait_settled", &reply);
    request.sequence = 65532U;

    request.message_type = PROTOCOL_CYCLIC_SYNC;
    request.flags = 0U;
    request.destination_node = YG_PROTOCOL_BROADCAST_NODE_ID;
    ++request.sequence;
    YgProtocol_WriteU32Le(payload, CYCLIC_TEST_SESSION);
    YgProtocol_WriteU32Le(payload + 4U, CYCLIC_TEST_TICK - 3U);
    assert(cyclic_receive(request, "sync") == YG_PROTOCOL_OK);
    request.message_type = PROTOCOL_CYCLIC_POINT;
    request.payload_length = sizeof(payload);
    ++request.sequence;
    YgProtocol_WriteU32Le(payload + 4U, CYCLIC_TEST_TICK);
    YgProtocol_WriteU16Le(payload + 8U, 4U);
    const int32_t values[] = {-90000, 3000, -411, 100000, -7000, 150000, -500000, 0, 0};
    for (unsigned i = 0U; i < 9U; ++i)
    {
        YgProtocol_WriteU32Le(payload + 10U + 4U * i, (uint32_t)values[i]);
    }
    assert(cyclic_receive(request, "point") == YG_PROTOCOL_OK);
    assert(probe.last.sequence == 65534U && probe.last.session == CYCLIC_TEST_SESSION &&
           probe.last.execute_tick_ms == CYCLIC_TEST_TICK && probe.last.settled_mask == 4U);
    for (unsigned i = 0U; i < 3U; ++i)
    {
        assert(probe.last.axes[i].position_urad == values[3U * i]);
        assert(probe.last.axes[i].speed_urad_s == values[3U * i + 1U]);
        assert(probe.last.axes[i].dynamics.acceleration_urad_s2 == values[3U * i + 2U]);
    }
    request.payload_length = 45U;
    assert(cyclic_receive(request, NULL) != YG_PROTOCOL_OK);
    request.payload_length = 46U;
    payload[8] = 8U;
    assert(cyclic_receive(request, NULL) != YG_PROTOCOL_OK);
    payload[8] = 0U;
    request.reserved = 1U;
    assert(cyclic_receive(request, NULL) != YG_PROTOCOL_OK);
    request.reserved = 0U;
    request.flags = YG_PROTOCOL_FLAGS_ACK_REQUEST;
    assert(cyclic_receive(request, NULL) != YG_PROTOCOL_OK);
    request.flags = 0U;
    request.source_node = 3U;
    assert(cyclic_receive(request, NULL) != YG_PROTOCOL_OK);
    request.source_node = 2U;
    request.destination_node = 5U;
    assert(cyclic_receive(request, NULL) != YG_PROTOCOL_OK);
    request.destination_node = YG_PROTOCOL_BROADCAST_NODE_ID;
    request.message_type = PROTOCOL_STOP;
    assert(cyclic_receive(request, NULL) != YG_PROTOCOL_OK);
    assert(!queue_count(&endpoint.tx_queue) && probe.controls == 3U && probe.clocks == 1U &&
           probe.points == 1U);
    request.message_type = PROTOCOL_CYCLIC_MIT_POINT;
    YgProtocol_WriteU32Le(payload + 18U, (uint32_t)-39000);
    assert(cyclic_receive(request, NULL) == YG_PROTOCOL_ROUTE_NOT_FOUND);
    endpoint.device.capabilities.features |= PROTOCOL_FEATURE_CYCLIC_MIT;
    assert(cyclic_receive(request, "mit_point") == YG_PROTOCOL_OK);
    assert(probe.points == 2U && probe.last.mit &&
           probe.last.axes[0].dynamics.feedforward_unm == -39000);

    request.message_type = PROTOCOL_CYCLIC_CONTROL;
    request.destination_node = 5U;
    request.flags = YG_PROTOCOL_FLAGS_ACK_REQUEST;
    request.payload_length = 24U;
    request.sequence = 301U;
    memset(payload, 0, sizeof(payload));
    payload[0] = PROTOCOL_CYCLIC_ARM_MIT;
    YgProtocol_WriteU32Le(payload + 4U, CYCLIC_TEST_SESSION);
    YgProtocol_WriteU32Le(payload + 8U, 2000000U);
    YgProtocol_WriteU32Le(payload + 12U, 100000U);
    YgProtocol_WriteU32Le(payload + 16U, 1000000U);
    YgProtocol_WriteU32Le(payload + 20U, 50000000U);
    probe.waiting = false;
    assert(cyclic_receive(request, "arm_mit") == YG_PROTOCOL_OK);
    assert(queue_pop(&endpoint.tx_queue, &reply));
    yg_protocol_message_t decoded;
    assert(decode_can_frame(&reply, 2U, &decoded) == YG_PROTOCOL_OK);
    assert(decoded.payload_length == 44U && decoded.payload[4] == PROTOCOL_CYCLIC_ARM_MIT &&
           (int32_t)YgProtocol_ReadU32Le(decoded.payload + 40U) == -200);
    cyclic_print_frame("mit_arm_reply", &reply);

    request.payload_length = 32U;
    ++request.sequence;
    YgProtocol_WriteU32Le(payload + 24U, 12500000U);
    YgProtocol_WriteU32Le(payload + 28U, 900000U);
    const unsigned old_controls = probe.controls;
    assert(cyclic_receive(request, NULL) == YG_PROTOCOL_OK);
    assert(queue_pop(&endpoint.tx_queue, &reply));
    assert(decode_can_frame(&reply, 2U, &decoded) == YG_PROTOCOL_OK);
    assert(decoded.payload_length == 4U && probe.controls == old_controls &&
           YgProtocol_ReadU16Le(decoded.payload) == PROTOCOL_RESULT_UNSUPPORTED);

    endpoint.device.capabilities.features |= PROTOCOL_FEATURE_CYCLIC_MIT_TERMINAL;
    ++request.sequence;
    assert(cyclic_receive(request, "arm_mit_terminal") == YG_PROTOCOL_OK);
    assert(queue_pop(&endpoint.tx_queue, &reply));
    assert(decode_can_frame(&reply, 2U, &decoded) == YG_PROTOCOL_OK);
    assert(decoded.payload_length == 44U && probe.controls == old_controls + 1U &&
           decoded.payload[5] == (3U | PROTOCOL_CYCLIC_FLAG_MIT_TERMINAL));
    cyclic_print_frame("mit_terminal_arm_reply", &reply);

    uint8_t feedback[16];
    YgProtocol_WriteU32Le(feedback, CYCLIC_TEST_SESSION);
    YgProtocol_WriteU32Le(feedback + 4U, CYCLIC_TEST_TICK);
    YgProtocol_WriteU32Le(feedback + 8U, (uint32_t)-90000);
    YgProtocol_WriteU16Le(feedback + 12U, (uint16_t)-9);
    YgProtocol_WriteU16Le(feedback + 14U, 7000U);
    const yg_protocol_message_t sample = {1U,
                                          0U,
                                          5U,
                                          2U,
                                          PROTOCOL_CYCLIC_MIT_FEEDBACK,
                                          (uint16_t)CYCLIC_TEST_TICK,
                                          sizeof(feedback),
                                          0U,
                                          feedback};
    assert(Protocol_QueueMessage(&endpoint, &sample, 2U) == YG_PROTOCOL_OK);
    assert(queue_pop(&endpoint.tx_queue, &reply));
    cyclic_print_frame("mit_feedback", &reply);
    assert(test_reset_protocol(3U));
}
