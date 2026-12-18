#include "proto_yg_cyclic.h"
#include "byte_codec.h"

#include <string.h>

#if CFG_ENABLE_CYCLIC_STREAM

static uint16_t cyclic_res_to_wire(CyclicCtrlResult res)
{
    switch (res)
    {
    case CYCLIC_RES_OK:
        return YG_RES_OK;
    case CYCLIC_RES_ACCEPTED:
        return YG_RES_ACCEPTED;
    case CYCLIC_RES_DENIED:
        return YG_RES_DENIED;
    case CYCLIC_RES_BUSY:
        return YG_RES_BUSY;
    case CYCLIC_RES_OUT_OF_RANGE:
        return YG_RES_OUT_OF_RANGE;
    default:
        return YG_RES_FAILED;
    }
}

bool YgCyclic_CapsEnabled(const DriveService *svc)
{
    uint8_t node_id = YgExt_GetNodeId();
    return svc != NULL && svc->cyclic_control != NULL && node_id >= 5U && node_id <= 7U;
}

void YgCyclic_HandleBroadcast(const DriveService *svc, const yg_protocol_frame_view_t *req)
{
    if (!YgCyclic_CapsEnabled(svc) || req->source_node != YG_MASTER_NODE_ID || req->flags != 0U ||
        req->reserved != 0U)
    {
        return;
    }
    ByteReader rd = ByteReader_Init(req->payload, req->payload_length);
    if (req->message_type == YG_EXT_MSG_CYCLIC_SYNC && svc->cyclic_sync != NULL)
    {
        if (req->payload_length != 8U)
        {
            return;
        }
        uint32_t session = ByteReader_GetU32(&rd);
        uint32_t master_ms = ByteReader_GetU32(&rd);
        if (session == 0U)
        {
            return;
        }
        svc->cyclic_sync(svc->user_ctx, 0U, session, master_ms);
        return;
    }
    bool is_mit = (req->message_type == YG_EXT_MSG_CYCLIC_MIT_POINT);
    if ((req->message_type != YG_EXT_MSG_CYCLIC_POINT && !is_mit) || svc->cyclic_point == NULL ||
        req->payload_length != 46U)
    {
        return;
    }
    CyclicBroadcastPoint pt;
    pt.session = ByteReader_GetU32(&rd);
    pt.execute_tick_ms = ByteReader_GetU32(&rd);
    pt.sequence = req->sequence;
    pt.settled_mask = ByteReader_GetU16(&rd);
    pt.mit = is_mit;
    if (pt.session == 0U || pt.settled_mask > 7U)
    {
        return;
    }
    for (unsigned i = 0U; i < 3U; ++i)
    {
        pt.axes[i].position_urad = ByteReader_GetI32(&rd);
        pt.axes[i].speed_urad_s = ByteReader_GetI32(&rd);
        pt.axes[i].dynamics_u = ByteReader_GetI32(&rd);
    }
    svc->cyclic_point(svc->user_ctx, 0U, &pt);
}

uint32_t YgCyclic_HandleControl(const DriveService *svc,
                                const yg_protocol_frame_view_t *req,
                                uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE])
{
    const uint8_t *p = req->payload;
    CyclicStatusSnap st;
    memset(&st, 0, sizeof(st));
    uint16_t code = YG_RES_OK;
    bool terminal = (req->payload_length == 32U);

    if (req->source_node != YG_MASTER_NODE_ID)
    {
        code = YG_RES_FORBIDDEN;
    }
    else if (!YgCyclic_CapsEnabled(svc))
    {
        code = YG_RES_UNSUPPORTED;
    }
    else if (req->payload_length != 8U && req->payload_length != 24U && !terminal)
    {
        code = YG_RES_BAD_LENGTH;
    }
    else if (p[0] > CYCLIC_OP_ARM_MIT ||
             (p[0] == CYCLIC_OP_ARM_MIT ? req->payload_length == 8U : req->payload_length != 8U) ||
             p[1] != 0U || ByteCodec_ReadU16Le(p + 2U) != 0U ||
             (p[0] != CYCLIC_OP_STATUS && ByteCodec_ReadU32Le(p + 4U) == 0U))
    {
        code = YG_RES_BAD_FIELD;
    }
    else if (p[0] == CYCLIC_OP_ARM_MIT)
    {
        ByteReader rd = ByteReader_Init(p + 4U, req->payload_length - 4U);
        uint32_t session = ByteReader_GetU32(&rd);
        CyclicMitGains gains;
        gains.kp_unm_per_rad = ByteReader_GetU32(&rd);
        gains.kd_unm_per_rad_s = ByteReader_GetU32(&rd);
        gains.torque_per_amp_unm_per_a = ByteReader_GetU32(&rd);
        gains.current_slew_ua_per_s = ByteReader_GetU32(&rd);
        gains.terminal_ki_unm_per_rad_s = terminal ? ByteReader_GetU32(&rd) : 0U;
        gains.terminal_limit_unm = terminal ? ByteReader_GetU32(&rd) : 0U;
        gains.terminal = terminal;
        code = cyclic_res_to_wire(
            svc->cyclic_control(svc->user_ctx, 0U, p[0], session, &gains, &st));
    }
    else
    {
        code = cyclic_res_to_wire(svc->cyclic_control(
            svc->user_ctx, 0U, p[0], ByteCodec_ReadU32Le(p + 4U), NULL, &st));
    }

    ByteWriter wr = ByteWriter_Init(rep, YG_PROTOCOL_MAX_PAYLOAD_SIZE);
    ByteWriter_PutU16(&wr, code);
    ByteWriter_PutU16(&wr, st.detail);
    if (code != YG_RES_OK)
    {
        return (uint32_t)wr.pos;
    }
    ByteWriter_PutU8(&wr, st.mode);
    ByteWriter_PutU8(&wr, st.flags);
    ByteWriter_PutU16(&wr, st.last_sequence);
    ByteWriter_PutU32(&wr, st.session);
    ByteWriter_PutU32(&wr, st.last_execute_tick_ms);
    ByteWriter_PutU32(&wr, st.received);
    ByteWriter_PutU32(&wr, st.applied);
    ByteWriter_PutU32(&wr, st.rejected);
    ByteWriter_PutU32(&wr, st.missing);
    ByteWriter_PutU32(&wr, st.max_late_us);
    if (p[0] == CYCLIC_OP_ARM_ACTIVE || p[0] == CYCLIC_OP_ARM_MIT)
    {
        ByteWriter_PutI32(&wr, st.captured_reference_output_urad);
        if (p[0] == CYCLIC_OP_ARM_MIT)
        {
            ByteWriter_PutI32(&wr, st.captured_iq_ma);
        }
    }
    return (uint32_t)wr.pos;
}

void YgCyclic_PollFeedback(const DriveService *svc, const ProtocolBusLink *link)
{
    if (!YgCyclic_CapsEnabled(svc) || svc->cyclic_pop_feedback == NULL)
    {
        return;
    }
    CyclicMitFeedbackFrame fb;
    while (YgExt_TxQueueHasSpace() && svc->cyclic_pop_feedback(svc->user_ctx, 0U, &fb))
    {
        uint8_t data[16];
        ByteWriter wr = ByteWriter_Init(data, sizeof(data));
        ByteWriter_PutU32(&wr, fb.session);
        ByteWriter_PutU32(&wr, fb.sample_ms);
        ByteWriter_PutI32(&wr, fb.position_urad);
        ByteWriter_PutI16(&wr, fb.speed_mrads);
        ByteWriter_PutU16(&wr, fb.current_budget_ma);
        YgExt_SendFramePrio(link,
                            YG_CAN_PRIO_CYCLIC,
                            0U,
                            YG_MASTER_NODE_ID,
                            YG_EXT_MSG_CYCLIC_MIT_FEEDBACK,
                            (uint16_t)fb.sample_ms,
                            data,
                            (uint32_t)wr.pos);
    }
}

#endif /* CFG_ENABLE_CYCLIC_STREAM */
