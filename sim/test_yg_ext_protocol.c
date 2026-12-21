#include "axis_runtime.h"
#include "math_fast.h"
#include "mcu_hal.h"
#include "motion_ctrl.h"
#include "plant_pmsm.h"
#include "protocol_port.h"
#include "yg_protocol_can_id.h"
#include "yg_protocol_common.h"
#include "yg_protocol_frame_codec.h"

#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool s_boot_confirmed = false;
static bool s_single_ptb_busy = false;

static bool single_ptb_push_tx(uint8_t bus, const CanFrame *frame)
{
    if (s_single_ptb_busy)
    {
        return false;
    }
    s_single_ptb_busy = true;
    return Mcu_CanPushTx(bus, frame);
}

static bool svc_post_cmd(void *ctx, uint8_t axis, const AxisCommand *cmd)
{
    return Axis_PostCommand(&((AxisRuntime *)ctx)[axis], cmd);
}

static void svc_read_tel(void *ctx, uint8_t axis, AxisTelemetry *out)
{
    Axis_ReadTelemetry(&((AxisRuntime *)ctx)[axis], out);
}

static bool svc_read_freeze(void *ctx, uint8_t axis, FaultFreezeFrame *out)
{
    return Axis_ReadFreezeFrame(&((AxisRuntime *)ctx)[axis], out);
}

static void svc_read_diag(void *ctx, uint8_t axis, bool reset_peaks, AxisDiagnostics *out)
{
    Axis_ReadDiagnostics(&((AxisRuntime *)ctx)[axis], reset_peaks, out);
}

static PlatformStatus svc_scope_arm(void *ctx,
                                    uint8_t axis,
                                    uint8_t trigger_mode,
                                    uint16_t decim,
                                    uint16_t count,
                                    int16_t trigger_ma,
                                    AxisScopeStatus *out_status)
{
    return Axis_ScopeArm(
        &((AxisRuntime *)ctx)[axis], trigger_mode, decim, count, trigger_ma, out_status);
}

static PlatformStatus svc_scope_read(void *ctx,
                                     uint8_t axis,
                                     uint16_t start_idx,
                                     uint8_t max_count,
                                     ScopeSample *out_samples,
                                     uint8_t *out_count,
                                     AxisScopeStatus *out_status)
{
    return Axis_ScopeRead(
        &((AxisRuntime *)ctx)[axis], start_idx, max_count, out_samples, out_count, out_status);
}

static PlatformStatus
svc_read_param(void *ctx, uint8_t axis, uint16_t id, ParamType *type, uint32_t *raw)
{
    return Axis_ReadParam(&((AxisRuntime *)ctx)[axis], id, type, raw);
}

static PlatformStatus
svc_write_param(void *ctx, uint8_t axis, uint16_t id, ParamType type, uint32_t raw)
{
    return Axis_WriteParam(&((AxisRuntime *)ctx)[axis], id, type, raw);
}

static PlatformStatus svc_save(void *ctx, uint8_t axis)
{
    return Axis_SaveUserParams(&((AxisRuntime *)ctx)[axis]);
}

static PlatformStatus svc_restore(void *ctx, uint8_t axis)
{
    return Axis_RestoreUserDefaults(&((AxisRuntime *)ctx)[axis]);
}

static PlatformStatus
svc_read_saved(void *ctx, uint8_t axis, uint16_t id, ParamType *type, uint32_t *raw)
{
    return Axis_ReadSavedParam(&((AxisRuntime *)ctx)[axis], id, type, raw);
}

static void
svc_param_status(void *ctx, uint8_t axis, uint32_t *rev, uint32_t *saved_rev, uint8_t *flags)
{
    Axis_ReadParamStatus(&((AxisRuntime *)ctx)[axis], rev, saved_rev, flags);
}

static bool svc_coord_crc(void *ctx, uint8_t axis, bool saved_only, uint32_t *crc)
{
    return Axis_ReadCoordinateCrc(&((AxisRuntime *)ctx)[axis], saved_only, crc);
}

static CyclicCtrlResult svc_cyclic_ctrl(void *ctx,
                                        uint8_t axis,
                                        uint8_t op,
                                        uint32_t session,
                                        const CyclicMitGains *gains,
                                        CyclicStatusSnap *out_status)
{
    return Axis_CyclicControl(&((AxisRuntime *)ctx)[axis], op, session, gains, out_status);
}

static void svc_cyclic_sync(void *ctx, uint8_t axis, uint32_t session, uint32_t master_ms)
{
    Axis_CyclicSync(&((AxisRuntime *)ctx)[axis], session, master_ms);
}

static void svc_cyclic_point(void *ctx, uint8_t axis, const CyclicBroadcastPoint *point)
{
    Axis_CyclicPoint(&((AxisRuntime *)ctx)[axis], point);
}

static bool svc_cyclic_pop_fb(void *ctx, uint8_t axis, CyclicMitFeedbackFrame *out_fb)
{
    return Axis_CyclicPopFeedback(&((AxisRuntime *)ctx)[axis], out_fb);
}

static PlatformStatus svc_boot(void *ctx, uint8_t axis, uint32_t arg)
{
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_ENTER_BOOTLOAD;
    cmd.payload.commissioning.task_arg = arg;
    return Axis_PostCommand(&((AxisRuntime *)ctx)[axis], &cmd) ? PLAT_OK : PLAT_ERR_BUSY;
}

static void svc_read_id(void *ctx, DeviceIdentityInfo *out)
{
    (void)ctx;
    memset(out, 0, sizeof(*out));
    out->uid[0] = 0x16U;
    out->uid[11] = 0x99U;
    out->product_id = 0x59473236U;
    out->hardware_revision = 2U;
    out->boot_api = 3U;
    out->app_version = 0x00020000U;
    out->boot_version = 0x00020304U;
    out->image_crc32 = 0x12345678U;
    out->boot_state = s_boot_confirmed ? 1U : 2U;
    out->profile_magic = 0x53593549U;
    out->target_layout[0] = 0x04560100U;
    out->target_layout[1] = 7U;
    out->target_layout[2] = 0x000E08F0U;
    out->target_layout[3] = 14U;
    out->target_layout[4] = 0x08004000U;
    out->target_layout[5] = 0x18000U;
    out->target_layout[6] = 0x4000U;
    out->target_layout[7] = 0x0801F800U;
}

static bool svc_confirm_boot(void *ctx, uint32_t ver, uint32_t crc)
{
    (void)ctx;
    if (ver == 0x00020000U && crc == 0x12345678U)
    {
        s_boot_confirmed = true;
        return true;
    }
    return false;
}

static void send_yg_req_from(uint8_t src_node,
                             uint8_t dst_node,
                             uint16_t msg_type,
                             uint16_t seq,
                             const uint8_t *payload,
                             uint32_t len)
{
    yg_protocol_can_id_fields_t idf = {3U, src_node, dst_node};
    uint32_t can_id = 0U;
    assert(yg_protocol_can_id_encode(&idf, &can_id) == YG_PROTOCOL_OK);

    yg_protocol_frame_view_t msg = {
        .version = YG_PROTOCOL_VERSION,
        .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
        .source_node = src_node,
        .destination_node = dst_node,
        .message_type = msg_type,
        .sequence = seq,
        .payload_length = len,
        .reserved = 0U,
        .payload = payload,
    };
    CanFrame f;
    memset(&f, 0, sizeof(f));
    size_t written = 0U;
    assert(yg_protocol_frame_encode(&msg, f.data, sizeof(f.data), &written) == YG_PROTOCOL_OK);
    static const uint8_t s_fd_lens[] = {20U, 24U, 32U, 48U, 64U};
    uint8_t aligned = 64U;
    for (size_t i = 0U; i < sizeof(s_fd_lens); ++i)
    {
        if (written <= s_fd_lens[i])
        {
            aligned = s_fd_lens[i];
            break;
        }
    }
    f.id = can_id;
    f.dlc = aligned;
    f.flags = CAN_FRAME_FLAG_EXT_ID | CAN_FRAME_FLAG_FDF | CAN_FRAME_FLAG_BRS;
    SimMcu_PushCanRx(0U, &f);
}

static void
send_yg_req(uint8_t dst_node, uint16_t msg_type, uint16_t seq, const uint8_t *payload, uint32_t len)
{
    send_yg_req_from(2U, dst_node, msg_type, seq, payload, len);
}

static void send_yg_bcast(uint16_t msg_type, uint16_t seq, const uint8_t *payload, uint32_t len)
{
    yg_protocol_can_id_fields_t idf = {2U, 2U, YG_PROTOCOL_BROADCAST_NODE_ID};
    uint32_t can_id = 0U;
    assert(yg_protocol_can_id_encode(&idf, &can_id) == YG_PROTOCOL_OK);

    yg_protocol_frame_view_t msg = {
        .version = YG_PROTOCOL_VERSION,
        .flags = 0U,
        .source_node = 2U,
        .destination_node = YG_PROTOCOL_BROADCAST_NODE_ID,
        .message_type = msg_type,
        .sequence = seq,
        .payload_length = len,
        .reserved = 0U,
        .payload = payload,
    };
    CanFrame f;
    memset(&f, 0, sizeof(f));
    size_t written = 0U;
    assert(yg_protocol_frame_encode(&msg, f.data, sizeof(f.data), &written) == YG_PROTOCOL_OK);
    static const uint8_t s_fd_lens[] = {20U, 24U, 32U, 48U, 64U};
    uint8_t aligned = 64U;
    for (size_t i = 0U; i < sizeof(s_fd_lens); ++i)
    {
        if (written <= s_fd_lens[i])
        {
            aligned = s_fd_lens[i];
            break;
        }
    }
    f.id = can_id;
    f.dlc = aligned;
    f.flags = CAN_FRAME_FLAG_EXT_ID | CAN_FRAME_FLAG_FDF | CAN_FRAME_FLAG_BRS;
    SimMcu_PushCanRx(0U, &f);
}

static void step_axis_ticks(AxisRuntime *axis, unsigned fast_ticks)
{
    for (unsigned t = 0U; t < fast_ticks; ++t)
    {
        SimMcu_StepPhysics(0U, axis->fast_dt_s);
        Axis_FastTick20kHz(axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(axis);
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(axis);
        }
    }
}

static yg_protocol_frame_view_t
expect_yg_reply_from(CanFrame *storage, uint8_t expected_src, uint16_t expected_type)
{
    assert(SimMcu_PopCanTx(0U, storage));
    assert((storage->flags & CAN_FRAME_FLAG_EXT_ID) != 0U);
    yg_protocol_can_id_fields_t idf;
    assert(yg_protocol_can_id_decode(storage->id, &idf) == YG_PROTOCOL_OK);
    assert(idf.source_node == expected_src && idf.destination_node == 2U);
    uint32_t plen = YgProtocol_ReadU32Le(storage->data + 10U);
    size_t exact = YG_PROTOCOL_HEADER_SIZE + (size_t)plen + YG_PROTOCOL_TRAILER_SIZE;
    yg_protocol_frame_view_t rep;
    assert(yg_protocol_frame_decode(storage->data, exact, &rep) == YG_PROTOCOL_OK);
    assert(rep.message_type == expected_type);
    return rep;
}

static yg_protocol_frame_view_t expect_yg_reply(CanFrame *storage, uint16_t expected_type)
{
    return expect_yg_reply_from(storage, 6U, expected_type);
}



typedef struct
{
    AxisRuntime *axis;
    const DriveService *svc;
    const ProtocolBusLink *link;
} YgProtoTestCtx;

static void test_1_v5_info_boot_diag_scope(YgProtoTestCtx *ctx)
{
    AxisRuntime *axis = ctx->axis;
    const DriveService *svc = ctx->svc;
    const ProtocolBusLink *link = ctx->link;
    (void)axis;
    (void)svc;
    (void)link;
    CanFrame tx;
    yg_protocol_frame_view_t rep;
    (void)rep;
    /* 1. GET_INFO (0x0001) 三页查询 (Page 0/1/2) & BOOT_CONFIRM (57) & GET_STATUS (0x0003) */
    uint8_t page_req[12];
    memset(page_req, 0, sizeof(page_req));
    send_yg_req(6U, 0x0001U, 1U, page_req, 12U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 0x0001U);
    assert(rep.payload_length == 32U && rep.payload[0] == 0x16U &&
           YgProtocol_ReadU32Le(rep.payload + 20U) == 0x00020000U);

    page_req[4] = 1U;
    page_req[8] = 1U;
    send_yg_req(6U, 0x0001U, 11U, page_req, 12U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 0x0001U);
    assert(rep.payload_length == 32U && rep.payload[21] == 6U && rep.payload[22] == 1U &&
           rep.payload[23] == 2U && YgProtocol_ReadU32Le(rep.payload + 24U) == 0x12345678U &&
           YgProtocol_ReadU32Le(rep.payload + 28U) == 0x53593549U);

    page_req[4] = 2U;
    page_req[8] = 2U;
    send_yg_req(6U, 0x0001U, 12U, page_req, 12U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 0x0001U);
    assert(rep.payload_length == 32U && YgProtocol_ReadU32Le(rep.payload + 0U) == 0x04560100U &&
           YgProtocol_ReadU32Le(rep.payload + 16U) == 0x08004000U);

    uint8_t confirm_pl[8];
    YgProtocol_WriteU32Le(confirm_pl, 0x00020000U);
    YgProtocol_WriteU32Le(confirm_pl + 4U, 0x12345678U);
    send_yg_req(6U, 57U, 2U, confirm_pl, 8U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 57U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U && s_boot_confirmed);

    send_yg_req(6U, 0x0003U, 3U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 0x0003U);
    assert(rep.payload_length == 16U && rep.payload[4] == 1U && rep.payload[5] == 1U);

    /* 1.5. 首板安全自检 (Type 160 task=8) + DWT 与硬件体检诊断查询 (Type 129) */
    uint8_t hwc_pl[2] = {1U, (uint8_t)COMM_TASK_FACTORY_HW_CHECK};
    send_yg_req(6U, 160U, 21U, hwc_pl, 2U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 160U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    for (unsigned t = 0U; t < 3200U; ++t)
    {
        SimMcu_StepPhysics(0U, axis->fast_dt_s);
        Axis_FastTick20kHz(axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(axis);
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(axis);
        }
    }
    uint8_t diag_reset = 1U;
    send_yg_req(6U, 129U, 22U, &diag_reset, 1U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 129U);
    assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U);
    assert(YgProtocol_ReadU32Le(rep.payload + 16U) >= 3200U);
    assert(YgProtocol_ReadU16Le(rep.payload + 22U) == HW_CHECK_ALL_MASK);
    assert((int16_t)YgProtocol_ReadU16Le(rep.payload + 32U) > 300);
    assert((int16_t)YgProtocol_ReadU16Le(rep.payload + 34U) > 300);
    assert((int16_t)YgProtocol_ReadU16Le(rep.payload + 36U) > 300);
    assert(YgProtocol_ReadU16Le(rep.payload + 38U) < 100U);
    assert(rep.payload[40] == 1U && rep.payload[41] == 1U);

    /* 1.6. Type 130 片上高速录波：配置 ON_RUN 触发抓取 32 帧 20 kHz 波形 */
    uint8_t scope_arm[8];
    scope_arm[0] = 1U;
    scope_arm[1] = (uint8_t)SCOPE_TRIG_ON_RUN;
    YgProtocol_WriteU16Le(scope_arm + 2U, 1U);
    YgProtocol_WriteU16Le(scope_arm + 4U, 32U);
    YgProtocol_WriteU16Le(scope_arm + 6U, 0U);
    send_yg_req(6U, 130U, 23U, scope_arm, 8U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 130U);
    assert(rep.payload_length == 12U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           rep.payload[2] == (uint8_t)SCOPE_STATE_ARMED &&
           YgProtocol_ReadU16Le(rep.payload + 10U) == 20000U);

}

static void test_2_v5_motion_scope_zero_mit(YgProtoTestCtx *ctx)
{
    AxisRuntime *axis = ctx->axis;
    const DriveService *svc = ctx->svc;
    const ProtocolBusLink *link = ctx->link;
    (void)axis;
    (void)svc;
    (void)link;
    CanFrame tx;
    yg_protocol_frame_view_t rep;
    (void)rep;
    /* 2. Type 116 CONTROL 下发速度 12.0 rad/s 并校验 44B 反馈与闭环收敛 */
    uint8_t ctrl_pl[16];
    memset(ctrl_pl, 0, sizeof(ctrl_pl));
    ctrl_pl[0] = 2U; /* SPEED */
    YgProtocol_WriteU32Le(ctrl_pl + 4U, (uint32_t)12000);
    send_yg_req(6U, 116U, 4U, ctrl_pl, 16U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U);

    for (unsigned t = 0U; t < 10000U; ++t)
    {
        SimMcu_StepPhysics(0U, axis->fast_dt_s);
        Axis_FastTick20kHz(axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(axis);
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(axis);
        }
    }

    /* v5 扩展 44B (0x80) 与现役 45B (空载荷) 双模共存校验 */
    uint8_t sel_v5 = 0x80U;
    send_yg_req(6U, 108U, 5U, &sel_v5, 1U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    assert(rep.payload_length == 44U && rep.payload[41] == 6U); /* RUNNING */
    float vel_meas = (float)(int32_t)YgProtocol_ReadU32Le(rep.payload + 20U) * 0.001f;
    assert(fabsf(vel_meas - 12.0f) < 0.4f);

    send_yg_req(6U, 108U, 50U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    assert(rep.payload_length == 45U && rep.payload[42] == 6U && rep.payload[43] == 6U &&
           rep.payload[44] == 2U);
    float vel_meas_45 = (float)(int32_t)YgProtocol_ReadU32Le(rep.payload + 20U) * 0.001f;
    assert(fabsf(vel_meas_45 - 12.0f) < 0.4f);

    /* 2.5. 验证速度启动后片上录波已录满 32 帧并可通过 op=2 导出 2 帧/包 */
    uint8_t scope_st = 0U;
    send_yg_req(6U, 130U, 24U, &scope_st, 1U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 130U);
    assert(rep.payload_length == 12U && rep.payload[2] == (uint8_t)SCOPE_STATE_DONE &&
           YgProtocol_ReadU16Le(rep.payload + 6U) == 32U);

    uint8_t scope_rd[4] = {2U, 0U, 0U, 2U};
    send_yg_req(6U, 130U, 25U, scope_rd, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 130U);
    assert(rep.payload_length == 38U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           rep.payload[4] == 2U);

    /* 3. STOP（运行中先回 ACCEPTED 1/1，关波后回 OK 0/0） + Type 160 SET_JOINT_ZERO + MIT */
    send_yg_req(6U, 110U, 6U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 110U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 1U && YgProtocol_ReadU16Le(rep.payload + 2U) == 1U);
    step_axis_ticks(axis, 200U);
    send_yg_req(6U, 110U, 51U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 110U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U && YgProtocol_ReadU16Le(rep.payload + 2U) == 0U);
    uint8_t zero_pl[2] = {1U, (uint8_t)COMM_TASK_SET_JOINT_ZERO};
    send_yg_req(6U, 160U, 7U, zero_pl, 2U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 160U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    step_axis_ticks(axis, 40U);
    send_yg_req(6U, 108U, 8U, &sel_v5, 1U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    float pos_after_zero = (float)(int32_t)YgProtocol_ReadU32Le(rep.payload + 12U) * 0.001f;
    assert(fabsf(pos_after_zero) < 0.05f && (rep.payload[43] & SENSOR_HEALTH_ZERO_SET) != 0U);

    uint8_t mit_pl[16];
    memset(mit_pl, 0, sizeof(mit_pl));
    mit_pl[0] = 4U;                                    /* MIT_IMPEDANCE */
    YgProtocol_WriteU32Le(mit_pl + 4U, (uint32_t)500); /* target +0.500 rad */
    YgProtocol_WriteU16Le(mit_pl + 8U, 0U);            /* vel_ref = 0 */
    YgProtocol_WriteU16Le(mit_pl + 10U, 200U);         /* kp = 2.00 */
    YgProtocol_WriteU16Le(mit_pl + 12U, 150U);         /* kd = 0.150 */
    YgProtocol_WriteU16Le(mit_pl + 14U, 0U);           /* tff = 0 */
    send_yg_req(6U, 116U, 9U, mit_pl, 16U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U);
    step_axis_ticks(axis, 8000U);
    send_yg_req(6U, 108U, 10U, &sel_v5, 1U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    float mit_pos = (float)(int32_t)YgProtocol_ReadU32Le(rep.payload + 12U) * 0.001f;
    assert(rep.payload[41] == 6U && rep.payload[42] == 4U && fabsf(mit_pos - 0.50f) < 0.05f);

}

static void test_3_legacy_route_a_caps_motion_lease(YgProtoTestCtx *ctx)
{
    AxisRuntime *axis = ctx->axis;
    const DriveService *svc = ctx->svc;
    const ProtocolBusLink *link = ctx->link;
    (void)axis;
    (void)svc;
    (void)link;
    CanFrame tx;
    yg_protocol_frame_view_t rep;
    (void)rep;
    /* 3.5. 路线 A 5号机现役协议全套黄金向量回归（101/108-45B/116-20B+124/117/118/120-125/126/160-162） */
    send_yg_req(6U, 110U, 100U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    (void)expect_yg_reply(&tx, 110U);
    step_axis_ticks(axis, 120U);

    /* A. GET_CAPS 校验声明完整现役能力位 + 500ms 租约 */
    uint8_t caps_req[12];
    memset(caps_req, 0, sizeof(caps_req));
    send_yg_req(6U, 2U, 101U, caps_req, 12U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 2U);
    uint32_t caps_f = YgProtocol_ReadU32Le(rep.payload);
    assert(rep.payload_length == 16U);
    assert((caps_f & 0x1D00UL) == 0x1D00UL);
    assert(caps_f == (0x1D00UL | PROTOCOL_FEATURE_MOTION_LEASE | PROTOCOL_FEATURE_PARAMETER_SERVICE |
                      PROTOCOL_FEATURE_JOB_STATUS | PROTOCOL_FEATURE_OUTPUT_FEEDBACK |
                      (1UL << 18U) | PROTOCOL_FEATURE_OUTPUT_COORDINATES |
                      PROTOCOL_FEATURE_MOTOR_AXIS_SPEED | PROTOCOL_FEATURE_FEEDBACK_METADATA |
                      (1UL << 29U) | (1UL << 30U) | (1UL << 31U)));
    assert(YgProtocol_ReadU16Le(rep.payload + 4U) == 0x000EU);
    assert(YgProtocol_ReadU16Le(rep.payload + 12U) == 500U &&
           YgProtocol_ReadU16Le(rep.payload + 14U) == 500U);

    /* B. CMD 101 ENABLE: enable=1 必须拒绝且不得启相；非主站来源返回 FORBIDDEN(7) */
    uint8_t en1[4] = {1U, 0U, 0U, 0U};
    send_yg_req(6U, 101U, 102U, en1, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 101U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 2U); /* UNSUPPORTED */
    send_yg_req_from(5U, 6U, 101U, 103U, en1, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    assert(SimMcu_PopCanTx(0U, &tx));
    {
        uint32_t pl = YgProtocol_ReadU32Le(tx.data + 10U);
        yg_protocol_frame_view_t rf;
        assert(yg_protocol_frame_decode(tx.data, 18U + pl, &rf) == YG_PROTOCOL_OK);
        assert(rf.destination_node == 5U && YgProtocol_ReadU16Le(rf.payload) == 7U);
    }

    /* C. 现役 20B 黄金电流向量 (+250 mA)：模拟 AT32 单 PTB 忙槽验证 116+124 背靠背双帧零丢包 */
    ProtocolBusLink ptb_link = {
        .bus_index = 0U, .pop_rx = Mcu_CanPopRx, .push_tx = single_ptb_push_tx};
    s_single_ptb_busy = false;
    uint8_t cur_250ma[20] = {1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
                             0U, 0U, 0xFAU, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    send_yg_req(6U, 116U, 120U, cur_250ma, 20U);
    Protocol_Poll(svc, &ptb_link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 5U); /* DENIED */
    assert(!SimMcu_PopCanTx(0U, &tx)); /* PTB 忙时 124 暂存软件 TX 队列 */
    s_single_ptb_busy = false;         /* 模拟硬件 PTB 发送完成 */
    Protocol_Poll(svc, &ptb_link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 124U);
    assert(rep.flags == 0U && rep.payload_length == 45U &&
           YgProtocol_ReadU16Le(rep.payload) == 5U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 120U && rep.payload[43] == 5U);

    /* D. 117 START(mode=1) -> 108(45B) -> 116(20B +250mA) + 124(45B) -> 精确 250mA 闭环 + 去重防重放 */
    uint8_t start_cur[4] = {1U, 0U, 0U, 0U};
    send_yg_req(6U, 117U, 122U, start_cur, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 117U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 1U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 0U);
    step_axis_ticks(axis, 40U);

    send_yg_req(6U, 116U, 123U, cur_250ma, 20U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 0U);
    rep = expect_yg_reply(&tx, 124U);
    assert(rep.flags == 0U && rep.payload_length == 45U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 123U);

    step_axis_ticks(axis, 300U); /* 15 ms 电流环收敛 */
    send_yg_req(6U, 108U, 124U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    assert(rep.payload_length == 45U && rep.payload[43] == 6U && rep.payload[44] == 1U);
    int16_t iq_ref_ma = (int16_t)YgProtocol_ReadU16Le(rep.payload + 30U);
    int16_t iq_act_ma = (int16_t)YgProtocol_ReadU16Le(rep.payload + 32U);
    assert(iq_ref_ma == 250 && iq_act_ma > 220 && iq_act_ma < 280);

    /* 同序号同目标幂等回 OK，同序号异目标回 BAD_FIELD(4)，旧序号回 DENIED(5) */
    send_yg_req(6U, 116U, 123U, cur_250ma, 20U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    (void)expect_yg_reply(&tx, 124U);

    uint8_t cur_300ma[20];
    memcpy(cur_300ma, cur_250ma, 20U);
    YgProtocol_WriteU32Le(cur_300ma + 12U, 300U);
    send_yg_req(6U, 116U, 123U, cur_300ma, 20U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 4U); /* BAD_FIELD */
    (void)expect_yg_reply(&tx, 124U);

    send_yg_req(6U, 116U, 122U, cur_300ma, 20U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 5U); /* DENIED stale seq */
    (void)expect_yg_reply(&tx, 124U);

    /* E. 118 RENEW_MOTION 运动租约黄金向量 (1 / repeat denied / 256 OK) + 0.5s 高阻尼制动与恢复 */
    uint8_t ren1[4] = {1U, 0U, 0U, 0U};
    uint8_t ren256[4] = {0U, 1U, 0U, 0U};
    send_yg_req(6U, 118U, 130U, ren1, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 118U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 0U);

    send_yg_req(6U, 118U, 131U, ren1, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 118U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 5U); /* repeat DENIED */

    SimMcu_AdvanceTimeMs(350U);
    step_axis_ticks(axis, 20U);
    send_yg_req(6U, 118U, 132U, ren256, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 118U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    step_axis_ticks(axis, 40U);
    assert(axis->state == AXIS_STATE_RUN);

    /* 停止续租超 550 ms -> 触发 0x0040 COMM_TIMEOUT 且进入低侧高阻尼制动 */
    SimMcu_AdvanceTimeMs(550U);
    step_axis_ticks(axis, 40U);
    send_yg_req(6U, 108U, 133U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    assert(rep.payload_length == 45U && YgProtocol_ReadU32Le(rep.payload + 4U) == 0x00000040U &&
           rep.payload[43] == 8U);
    assert(axis->fast_cmd_buf[axis->fast_cmd_idx].primitive == DRIVE_PRIM_BRAKE_LOWSIDE);

    /* 故障态 118 拒绝，107 清错后干净回 IDLE */
    uint8_t ren257[4] = {1U, 1U, 0U, 0U};
    send_yg_req(6U, 118U, 134U, ren257, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 118U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 5U);

    send_yg_req(6U, 107U, 135U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 107U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    step_axis_ticks(axis, 40U);
    assert(axis->state == AXIS_STATE_OFF && axis->safety.latched_faults == FAULT_BIT_NONE);

}

static void test_4_legacy_route_a_params_and_zero_job(YgProtoTestCtx *ctx)
{
    AxisRuntime *axis = ctx->axis;
    const DriveService *svc = ctx->svc;
    const ProtocolBusLink *link = ctx->link;
    (void)axis;
    (void)svc;
    (void)link;
    CanFrame tx;
    yg_protocol_frame_view_t rep;
    (void)rep;
    /* F. 126 (32B) 输出反馈 + 108 [01] 电机轴遥测 + 120/121/122/123 (20B) + 0x71 CAN 波特率 */
    send_yg_req(6U, 126U, 140U, NULL, 0U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 126U);
    assert(rep.payload_length == 32U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           YgProtocol_ReadU16Le(rep.payload + 4U) == 1U &&
           YgProtocol_ReadU32Le(rep.payload + 24U) == 1000U);

    uint8_t sel_motor = 0x01U;
    send_yg_req(6U, 108U, 141U, &sel_motor, 1U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    assert(rep.payload_length == 45U && YgProtocol_ReadU16Le(rep.payload) == 0U);

    uint8_t rd_rev[4] = {0U, 0U, 0U, 0U};
    send_yg_req(6U, 120U, 142U, rd_rev, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 120U);
    assert(rep.payload_length == 20U && YgProtocol_ReadU16Le(rep.payload) == 0U);
    uint32_t cur_rev = YgProtocol_ReadU32Le(rep.payload + 12U);

    /* 121 写 0x71 = 1M/3M (0x03E80BB8) 校验版本冲突与保存回读 */
    uint8_t wr_br[12];
    memset(wr_br, 0, sizeof(wr_br));
    wr_br[0] = 0x71U;
    wr_br[1] = 2U; /* u32 */
    wr_br[2] = 4U;
    YgProtocol_WriteU32Le(wr_br + 4U, cur_rev + 99U); /* 故意错版本 */
    YgProtocol_WriteU32Le(wr_br + 8U, 0x03E80BB8U);
    send_yg_req(6U, 121U, 143U, wr_br, 12U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 121U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 5U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 6U);

    YgProtocol_WriteU32Le(wr_br + 4U, cur_rev);
    send_yg_req(6U, 121U, 144U, wr_br, 12U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 121U);
    assert(rep.payload_length == 20U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           YgProtocol_ReadU32Le(rep.payload + 8U) == 0x03E80BB8U);
    uint32_t new_rev = YgProtocol_ReadU32Le(rep.payload + 12U);
    assert(new_rev > cur_rev);

    uint8_t sv_req[4];
    YgProtocol_WriteU32Le(sv_req, new_rev);
    send_yg_req(6U, 122U, 145U, sv_req, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 122U);
    assert(rep.payload_length == 20U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           YgProtocol_ReadU32Le(rep.payload + 16U) == new_rev);

    uint8_t rd_br[4] = {0x71U, 0U, 0U, 0U};
    send_yg_req(6U, 123U, 146U, rd_br, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 123U);
    assert(rep.payload_length == 20U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           YgProtocol_ReadU32Le(rep.payload + 8U) == 0x03E80BB8U);

    /* G. 160 (4B kind=6) + 161 标定票据机械设零 + 117 不限位位置会话 (start_flags=1) */
    uint8_t job_zero[4] = {6U, 0U, 0U, 0U};
    send_yg_req(6U, 160U, 150U, job_zero, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 160U);
    assert(rep.payload_length == 12U && YgProtocol_ReadU16Le(rep.payload) == 1U &&
           rep.payload[10] == 1U);
    uint32_t ticket = YgProtocol_ReadU32Le(rep.payload + 4U);
    assert(ticket > 0U);
    step_axis_ticks(axis, 40U);
    uint8_t q_ticket[4];
    YgProtocol_WriteU32Le(q_ticket, ticket);
    send_yg_req(6U, 161U, 151U, q_ticket, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 161U);
    assert(rep.payload_length == 12U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           rep.payload[10] == 2U && rep.payload[11] == 2U); /* COMPLETED + COMMITTED */

}

static void test_5_cyclic_position_and_mit_stream(YgProtoTestCtx *ctx)
{
    AxisRuntime *axis = ctx->axis;
    const DriveService *svc = ctx->svc;
    const ProtocolBusLink *link = ctx->link;
    (void)axis;
    (void)svc;
    (void)link;
    CanFrame tx;
    yg_protocol_frame_view_t rep;
    (void)rep;
    uint8_t caps_req[12];
    memset(caps_req, 0, sizeof(caps_req));
    /* H. 现役 v1.14.12 周期位置 / 4 kHz MIT + 末端积分 (Type 200~204, CAPS bit29/30/31) 全流程回归 */
        /* H0. 校验现役 v1.14.12 黄金向量线格式解码（arm_shadow / arm_mit_terminal / mit_feedback） */
        {
            static const uint8_t gv_arm_mit_term[48] = {
                0x5a, 0xa5, 0x01, 0x20, 0x02, 0x05, 0xc8, 0x00, 0x2f, 0x01, 0x20, 0x00,
                0x00, 0x00, 0x00, 0xc1, 0x04, 0x00, 0x00, 0x00, 0x78, 0x56, 0x34, 0x12,
                0x80, 0x84, 0x1e, 0x00, 0xa0, 0x86, 0x01, 0x00, 0x40, 0x42, 0x0f, 0x00,
                0x80, 0xf0, 0xfa, 0x02, 0x20, 0xbc, 0xbe, 0x00, 0xa0, 0xbb, 0x0d, 0x00,
            };
            static const uint8_t gv_mit_fb[48] = {
                0x5a, 0xa5, 0x01, 0x00, 0x05, 0x02, 0xcc, 0x00, 0x40, 0x30, 0x10, 0x00,
                0x00, 0x00, 0x00, 0xd7, 0x78, 0x56, 0x34, 0x12, 0x40, 0x30, 0x20, 0x10,
                0x70, 0xa0, 0xfe, 0xff, 0xf7, 0xff, 0x58, 0x1b, 0xb9, 0x36, 0x00, 0x00,
                0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            };
            yg_protocol_frame_view_t gvf;
            assert(yg_protocol_frame_decode(gv_mit_fb, 34U, &gvf) == YG_PROTOCOL_OK);
            assert(gvf.message_type == 204U && gvf.flags == 0U && gvf.sequence == 0x3040U &&
                   gvf.payload_length == 16U &&
                   YgProtocol_ReadU32Le(gvf.payload + 0U) == 0x12345678U &&
                   YgProtocol_ReadU32Le(gvf.payload + 4U) == 0x10203040U &&
                   (int32_t)YgProtocol_ReadU32Le(gvf.payload + 8U) == -90000 &&
                   (int16_t)YgProtocol_ReadU16Le(gvf.payload + 12U) == -9 &&
                   YgProtocol_ReadU16Le(gvf.payload + 14U) == 7000U);
            assert(YgProtocol_ReadU32Le(gv_arm_mit_term + 16U + 24U) == 12500000U &&
                   YgProtocol_ReadU32Le(gv_arm_mit_term + 16U + 28U) == 900000U);
        }

        /* H1. 影子模式 ARM_SHADOW + Type 201 同步 + Type 202 广播 + STATUS + DISARM */
        uint8_t arm_sh[8] = {1U, 0U, 0U, 0U, 0x78U, 0x56U, 0x34U, 0x12U};
        send_yg_req(6U, 200U, 200U, arm_sh, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 36U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
               rep.payload[4] == 1U && YgProtocol_ReadU32Le(rep.payload + 8U) == 0x12345678U);

        uint8_t sync_pl[8];
        YgProtocol_WriteU32Le(sync_pl, 0x12345678U);
        YgProtocol_WriteU32Le(sync_pl + 4U, 1000U);
        send_yg_bcast(201U, 201U, sync_pl, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        assert(!SimMcu_PopCanTx(0U, &tx)); /* 广播绝不回包 */

        uint8_t pt202[46];
        memset(pt202, 0, sizeof(pt202));
        YgProtocol_WriteU32Le(pt202 + 0U, 0x12345678U);
        YgProtocol_WriteU32Le(pt202 + 4U, 1002U);
        YgProtocol_WriteU16Le(pt202 + 8U, 0x0007U);
        send_yg_bcast(202U, 500U, pt202, 46U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        step_axis_ticks(axis, 60U); /* 3 ms -> 推进执行 */

        uint8_t st_req[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
        send_yg_req(6U, 200U, 202U, st_req, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 36U && rep.payload[4] == 1U && rep.payload[5] == 0x03U &&
               YgProtocol_ReadU32Le(rep.payload + 16U) == 1U &&
               YgProtocol_ReadU32Le(rep.payload + 20U) == 1U);

        uint8_t dis_sh[8] = {3U, 0U, 0U, 0U, 0x78U, 0x56U, 0x34U, 0x12U};
        send_yg_req(6U, 200U, 203U, dis_sh, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 36U && rep.payload[4] == 0U);

        /* H2. 启普通位置环 -> 运动未静稳前先校验 BUSY/WAIT_SETTLED(6,1) -> 续租静稳后 32B ARM_MIT */
        uint8_t start_pos0[4] = {3U, 0U, 0U, 0U};
        send_yg_req(6U, 117U, 204U, start_pos0, 4U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 117U);
        assert(YgProtocol_ReadU16Le(rep.payload) == 1U);
        step_axis_ticks(axis, 100U); /* 5 ms: 惯性滑行尚未静稳 */

        uint8_t arm_mit[32];
        memset(arm_mit, 0, sizeof(arm_mit));
        arm_mit[0] = 4U;
        YgProtocol_WriteU32Le(arm_mit + 4U, 0x22334455U);
        YgProtocol_WriteU32Le(arm_mit + 8U, 2000000U);   /* Kp = 2.0 Nm/rad */
        YgProtocol_WriteU32Le(arm_mit + 12U, 100000U);   /* Kd = 0.1 Nm/(rad/s) */
        YgProtocol_WriteU32Le(arm_mit + 16U, 1000000U);  /* Kt = 1.0 Nm/A */
        YgProtocol_WriteU32Le(arm_mit + 20U, 50000000U); /* Slew = 50 A/s */
        YgProtocol_WriteU32Le(arm_mit + 24U, 12500000U); /* Ki = 12.5 Nm/(rad*s) */
        YgProtocol_WriteU32Le(arm_mit + 28U, 900000U);   /* Limit = 0.9 Nm */

        /* 未静稳时严格返回 BUSY(6) + WAIT_SETTLED(1) */
        send_yg_req(6U, 200U, 205U, arm_mit, 32U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 6U &&
               YgProtocol_ReadU16Le(rep.payload + 2U) == 1U);

        /* 周期续租等待转子完全收敛到 <0.1 deg 且 <10 mrad/s */
        for (uint32_t settle_i = 0U; settle_i < 20U; ++settle_i)
        {
            uint8_t ren_s[4];
            YgProtocol_WriteU32Le(ren_s, 300U + settle_i);
            send_yg_req(6U, 118U, (uint16_t)(240U + settle_i), ren_s, 4U);
            Protocol_Poll(svc, link, Mcu_TimeMs());
            (void)expect_yg_reply(&tx, 118U);
            step_axis_ticks(axis, 4000U); /* 200 ms */
            AxisTelemetry tnow;
            Axis_ReadTelemetry(axis, &tnow);
            if (fabsf(axis->motion.otg_pos - tnow.joint_pos_rad) <= 0.0010f &&
                fabsf(axis->cyclic.mit.out_vel_lpf_rad_s) <= 0.005f)
            {
                break;
            }
        }

        uint8_t arm_mit_bad[32];
        memcpy(arm_mit_bad, arm_mit, sizeof(arm_mit_bad));
        YgProtocol_WriteU32Le(arm_mit_bad + 16U, 5000U); /* <10000 -> OUT_OF_RANGE(11) */
        send_yg_req(6U, 200U, 206U, arm_mit_bad, 32U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 11U);

        send_yg_req(6U, 200U, 207U, arm_mit, 32U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
               rep.payload[4] == 4U && (rep.payload[5] & 0x04U) != 0U);
        int32_t cap_urad = (int32_t)YgProtocol_ReadU32Le(rep.payload + 36U);

        /* 幂等重复 ARM 返回完全一致的捕获参考 */
        send_yg_req(6U, 200U, 208U, arm_mit, 32U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
               (int32_t)YgProtocol_ReadU32Le(rep.payload + 36U) == cap_urad);

        /* 对时并按 500 Hz (2 ms 步长) 推送 Type 203 MIT 流，校验 500 Hz 零误报丢包 + Type 204 错峰上行 */
        YgProtocol_WriteU32Le(sync_pl, 0x22334455U);
        YgProtocol_WriteU32Le(sync_pl + 4U, 2000U);
        send_yg_bcast(201U, 208U, sync_pl, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());

        uint16_t seq203 = 1000U;
        uint32_t t_ms = 2002U;
        int32_t pos_u = cap_urad;
        uint32_t fb204_count = 0U;
        for (unsigned k = 0U; k < 6U; ++k)
        {
            uint8_t pt203[46];
            memset(pt203, 0, sizeof(pt203));
            YgProtocol_WriteU32Le(pt203 + 0U, 0x22334455U);
            YgProtocol_WriteU32Le(pt203 + 4U, t_ms);
            YgProtocol_WriteU16Le(pt203 + 8U, (k == 0U || k == 5U) ? 0x0002U : 0x0000U);
            /* Pitch 在槽 1 (offset 10 + 12 = 22) */
            int32_t vel_u = (k == 0U || k == 5U) ? 0 : 10000; /* 0.01 rad/s */
            if (k > 0U && k < 5U)
            {
                pos_u += 20; /* 20 urad / 2 ms = 10000 urad/s */
            }
            YgProtocol_WriteU32Le(pt203 + 22U, (uint32_t)pos_u);
            YgProtocol_WriteU32Le(pt203 + 26U, (uint32_t)vel_u);
            YgProtocol_WriteU32Le(pt203 + 30U, 50000U); /* +0.05 Nm 前馈 */
            send_yg_bcast(203U, seq203, pt203, 46U);
            Protocol_Poll(svc, link, Mcu_TimeMs());
            step_axis_ticks(axis, 40U); /* 2 ms = 8 外环拍（已含 +2 ms 系统时基） */
            Protocol_Poll(svc, link, Mcu_TimeMs());
            while (SimMcu_PopCanTx(0U, &tx))
            {
                yg_protocol_frame_view_t fbv;
                uint32_t pl = YgProtocol_ReadU32Le(tx.data + 10U);
                assert(yg_protocol_frame_decode(tx.data, 18U + pl, &fbv) == YG_PROTOCOL_OK);
                if (fbv.message_type == 204U)
                {
                    assert(tx.dlc == 48U && fbv.flags == 0U && fbv.payload_length == 16U &&
                           YgProtocol_ReadU32Le(fbv.payload) == 0x22334455U);
                    fb204_count++;
                }
            }
            seq203 = (uint16_t)(seq203 + 2U);
            t_ms += 2U;
        }
        assert(fb204_count >= 4U);

        /* 核对 500 Hz 下 missing == 0 且 applied >= 5 */
        send_yg_req(6U, 200U, 209U, st_req, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 36U && rep.payload[4] == 4U && rep.payload[5] == 0x07U &&
               YgProtocol_ReadU32Le(rep.payload + 20U) >= 5U &&
               YgProtocol_ReadU32Le(rep.payload + 28U) == 0U);

        /* H3. 显式 DISARM -> ACCEPTED(1) -> OTG 刹停并按末端积分 1° 窗静稳交还普通位置环 (mode==0) */
        uint8_t dis_mit[8] = {3U, 0U, 0U, 0U, 0x55U, 0x44U, 0x33U, 0x22U};
        send_yg_req(6U, 200U, 210U, dis_mit, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 1U);
        for (uint32_t hb_i = 0U; hb_i < 20U; ++hb_i)
        {
            uint8_t ren_hb[4];
            YgProtocol_WriteU32Le(ren_hb, 400U + hb_i);
            send_yg_req(6U, 118U, (uint16_t)(300U + hb_i), ren_hb, 4U);
            Protocol_Poll(svc, link, Mcu_TimeMs());
            (void)expect_yg_reply(&tx, 118U);
            step_axis_ticks(axis, 3000U); /* 150 ms */
            if (axis->cyclic.mode == 0U)
            {
                break;
            }
        }
        send_yg_req(6U, 200U, 211U, st_req, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 36U && rep.payload[4] == 0U && axis->state == AXIS_STATE_RUN);

        /* H3.5. 再次静稳后 ARM_MIT(24B) -> 15 ms 断流 -> 自动清队刹停并无缝交还普通位置环 */
        for (uint32_t s2 = 0U; s2 < 10U; ++s2)
        {
            uint8_t ren_s2[4];
            YgProtocol_WriteU32Le(ren_s2, 500U + s2);
            send_yg_req(6U, 118U, (uint16_t)(340U + s2), ren_s2, 4U);
            Protocol_Poll(svc, link, Mcu_TimeMs());
            (void)expect_yg_reply(&tx, 118U);
            step_axis_ticks(axis, 2000U); /* 100 ms */
            AxisTelemetry tnow2;
            Axis_ReadTelemetry(axis, &tnow2);
            if (fabsf(axis->motion.otg_pos - tnow2.joint_pos_rad) <= 0.0010f &&
                fabsf(axis->cyclic.mit.out_vel_lpf_rad_s) <= 0.005f)
            {
                break;
            }
        }
        YgProtocol_WriteU32Le(arm_mit + 4U, 0x33445566U);
        send_yg_req(6U, 200U, 215U, arm_mit, 24U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
               (rep.payload[5] & 0x04U) == 0U);
        int32_t cap2 = (int32_t)YgProtocol_ReadU32Le(rep.payload + 36U);
        YgProtocol_WriteU32Le(sync_pl, 0x33445566U);
        YgProtocol_WriteU32Le(sync_pl + 4U, 3000U);
        send_yg_bcast(201U, 216U, sync_pl, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        uint8_t pt203_one[46];
        memset(pt203_one, 0, sizeof(pt203_one));
        YgProtocol_WriteU32Le(pt203_one + 0U, 0x33445566U);
        YgProtocol_WriteU32Le(pt203_one + 4U, 3002U);
        YgProtocol_WriteU16Le(pt203_one + 8U, 0x0002U);
        YgProtocol_WriteU32Le(pt203_one + 22U, (uint32_t)cap2);
        send_yg_bcast(203U, 2000U, pt203_one, 46U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        for (uint32_t st_i = 0U; st_i < 10U; ++st_i)
        {
            uint8_t ren_st[4];
            YgProtocol_WriteU32Le(ren_st, 600U + st_i);
            send_yg_req(6U, 118U, (uint16_t)(380U + st_i), ren_st, 4U);
            Protocol_Poll(svc, link, Mcu_TimeMs());
            (void)expect_yg_reply(&tx, 118U);
            step_axis_ticks(axis, 1000U); /* 50 ms (>15 ms 缺流触发并刹停交还) */
            Protocol_Poll(svc, link, Mcu_TimeMs());
            while (SimMcu_PopCanTx(0U, &tx))
            {
            }
            if (axis->cyclic.mode == 0U)
            {
                break;
            }
        }
        send_yg_req(6U, 200U, 217U, st_req, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply(&tx, 200U);
        assert(rep.payload_length == 36U && rep.payload[4] == 0U &&
               YgProtocol_ReadU32Le(rep.payload + 28U) >= 1U && axis->state == AXIS_STATE_RUN);

        /* H4. 停机后切到轮毂节点 (node=3) 验证不声明 bit29/30/31 且 Type 200 拒返 UNSUPPORTED(2) */
        send_yg_req(6U, 110U, 212U, NULL, 0U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        (void)expect_yg_reply(&tx, 110U);
        step_axis_ticks(axis, 60U);
        assert(Protocol_Init(svc, link, 3U) == PLAT_OK);
        send_yg_req(3U, 2U, 213U, caps_req, 12U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply_from(&tx, 3U, 2U);
        assert((YgProtocol_ReadU32Le(rep.payload) & 0xE0000000UL) == 0U);
        send_yg_req(3U, 200U, 214U, st_req, 8U);
        Protocol_Poll(svc, link, Mcu_TimeMs());
        rep = expect_yg_reply_from(&tx, 3U, 200U);
        assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 2U);
        assert(Protocol_Init(svc, link, 6U) == PLAT_OK);

        /* H4.5. 周期 MIT 0.095 deg 死区收紧 + 8 Hz Notch 陷波链路验证 */
        {
            CyclicMitCtrl mit;
            memset(&mit, 0, sizeof(mit));
            mit.iq_per_nm = 1.0f / 3.2f;
            mit.kp_nm_per_rad = 60.0f;
            mit.kd_nm_per_rad_s = 2.0f;
            mit.slew_a_per_tick = 1.0f;
            mit.ki_a_per_out_rad_s = 15.0f;
            mit.integral_limit_a = 1.0f;
            mit.terminal_integral = true;
            mit.settled = true;

            MotionKernelState mstate;
            MotionCtrl_Reset(&mstate, 0.0f, 0.0f);
            LoadModel lmod;
            LoadModel_InitDefault(&lmod);
            lmod.transmission.trans_ratio_rad_per_unit = 40.0f;
            lmod.notch[0].enabled = true;
            lmod.notch[0].center_freq_hz = 8.0f;
            lmod.notch[0].quality_factor = 4.0f;
            LoadFilterBank lbank;
            LoadFilterBank_Configure(&lbank, &lmod, 4000.0f);

            AxisFeedback fb;
            memset(&fb, 0, sizeof(fb));
            mit.ref_pos_rad = 0.00201f; /* 0.115 deg > 0.095 deg 新死区 -> 须主动积分收敛 */
            for (int k = 0; k < 200; ++k)
            {
                (void)CyclicMitCtrl_Step(
                    &mit, &mstate, NULL, &axis->active_cfg, &lmod, &fb, 0.0f, 0.00025f, 3.0f);
            }
            assert(mit.integral_a > 0.0005f);

            mit.integral_a = 0.0f;
            mit.ref_pos_rad = 0.00140f; /* 0.080 deg < 0.095 deg 死区 -> 须冻结零漂 */
            for (int k = 0; k < 200; ++k)
            {
                (void)CyclicMitCtrl_Step(
                    &mit, &mstate, NULL, &axis->active_cfg, &lmod, &fb, 0.0f, 0.00025f, 3.0f);
            }
            assert(fabsf(mit.integral_a) < 1e-6f);

            mit.terminal_integral = false;
            mit.kp_nm_per_rad = 0.0f;
            mit.kd_nm_per_rad_s = 0.0f;
            mit.ref_pos_rad = 0.0f;
            double sum_y = 0.0;
            double sum_y2 = 0.0;
            float prev_iq = -1.5f;
            for (int k = 0; k < 8000; ++k)
            {
                float t = (float)k * 0.00025f;
                mit.ref_ff_nm = (-1.5f + 0.3f * sinf(PLAT_TWO_PI * 8.0f * t)) / mit.iq_per_nm;
                float iq = CyclicMitCtrl_Step(
                    &mit, &mstate, &lbank, &axis->active_cfg, &lmod, &fb, prev_iq, 0.00025f, 3.0f);
                prev_iq = iq;
                if (k >= 4000)
                {
                    sum_y += (double)iq;
                    sum_y2 += (double)iq * (double)iq;
                }
            }
            double mean_y = sum_y / 4000.0;
            double rms_ac = sqrt(fmax(0.0, sum_y2 / 4000.0 - mean_y * mean_y));
            double atten_db = 20.0 * log10((rms_ac + 1e-9) / (0.3 / sqrt(2.0)));
            assert(fabs(mean_y - (-1.5)) < 0.005 && atten_db < -30.0);
        }

}

static void test_6_roll_direct_drive_hold_regression(void)
{
        /* H5. v2.0.1 直驱 Roll (1:1, pos_kd>0) 回归：-pos_kd*vel_fb、35 Hz 测速低通与 50 ms HOLD 冻结积分 */
        MotionKernelState dd_m;
        LoadFilterBank dd_f;
        MotorConfig dd_cfg;
        LoadModel dd_load;
        AxisCommand dd_cmd;
        AxisFeedback dd_fb;
        memset(&dd_m, 0, sizeof(dd_m));
        memset(&dd_f, 0, sizeof(dd_f));
        memset(&dd_cfg, 0, sizeof(dd_cfg));
        memset(&dd_load, 0, sizeof(dd_load));
        memset(&dd_cmd, 0, sizeof(dd_cmd));
        memset(&dd_fb, 0, sizeof(dd_fb));
        dd_cfg.electrical.torque_constant_nm_per_a = 0.50f;
        dd_cfg.limits.current_limit_a = 7.0f;
        dd_cfg.limits.max_speed = 30.0f;
        dd_cfg.limits.max_accel = 80.0f;
        dd_cfg.limits.max_jerk = 0.0f;
        dd_cfg.tuning.speed_kp = 2.0f;
        dd_cfg.tuning.speed_ki = 20.0f;
        dd_cfg.tuning.pos_kp = 16.0f;
        dd_cfg.tuning.pos_kd = 1.6f;
        dd_load.transmission.trans_ratio_rad_per_unit = 1.0f;
        dd_load.transmission.output_direction = 1;
        dd_load.transmission.drive_efficiency = 1.0f;
        dd_load.transmission.backdrive_efficiency = 1.0f;
        dd_load.protection.max_output_effort = 10.0f;
        MotionCtrl_Reset(&dd_m, 0.0f, 0.0f);

        /* (a) 35 Hz 低通平滑测速台阶 + 阻尼项为 -pos_kd*vel_fb（不放大 otg_vel） */
        dd_cmd.op = CMD_OP_SET_TARGET;
        dd_cmd.mode = CTRL_MODE_POSITION_OTG;
        dd_cmd.payload.position.pos_rad = 1.0f;
        dd_fb.joint_pos_rad = 0.0f;
        dd_fb.joint_vel_rad_s = 0.0f;
        dd_m.otg_vel = 0.5f;
        dd_cfg.tuning.pos_kd = 0.0f;
        MotionKernelState dd_m_ref = dd_m;
        float iq_kd0 = MotionCtrl_StepOuter(
            &dd_m_ref, &dd_f, &dd_cfg, &dd_load, &dd_cmd, &dd_fb, 0.0f, 0.00025f, 7.0f);
        dd_cfg.tuning.pos_kd = 1.6f;
        float iq_kd16 = MotionCtrl_StepOuter(
            &dd_m, &dd_f, &dd_cfg, &dd_load, &dd_cmd, &dd_fb, 0.0f, 0.00025f, 7.0f);
        assert(dd_m.pos_vel_lpf_init && fabsf(dd_m.pos_vel_lpf) < 1e-6f);
        /* 非饱和区：vel_fb=0 且 otg_vel=0.5 时，pos_kd 绝不能放大 otg_vel */
        assert(iq_kd0 > 1.5f && iq_kd0 < 3.0f && fabsf(iq_kd16 - iq_kd0) < 1e-5f);
        dd_fb.joint_vel_rad_s = 1.0f;
        float iq_vel_step = MotionCtrl_StepOuter(
            &dd_m, &dd_f, &dd_cfg, &dd_load, &dd_cmd, &dd_fb, 0.0f, 0.00025f, 7.0f);
        float exp_alpha = (PLAT_TWO_PI * 35.0f * 0.00025f) / (1.0f + PLAT_TWO_PI * 35.0f * 0.00025f);
        assert(fabsf(dd_m.pos_vel_lpf - exp_alpha) < 1e-4f);
        assert(iq_vel_step < iq_kd16);

        /* (b) 到位 50 ms 进入 HOLD (hold_phase==2) 冻结积分并保持支撑转矩；超 1.5 mrad 扰动立即解冻 */
        MotionCtrl_Reset(&dd_m, 0.5f, 0.0f);
        dd_m.speed_integral_effort = 0.80f;
        dd_cmd.payload.position.pos_rad = 0.5f;
        dd_fb.joint_pos_rad = 0.4995f; /* 0.5 mrad 稳态小误差 */
        dd_fb.joint_vel_rad_s = 0.0f;
        for (unsigned t = 0U; t < 240U; ++t) /* 60 ms > 50 ms */
        {
            (void)MotionCtrl_StepOuter(
                &dd_m, &dd_f, &dd_cfg, &dd_load, &dd_cmd, &dd_fb, 0.0f, 0.00025f, 7.0f);
        }
        assert(dd_m.hold_phase == 2U);
        float frozen_int = dd_m.speed_integral_effort;
        assert(frozen_int > 0.75f);
        for (unsigned t = 0U; t < 160U; ++t) /* 再驻留 40 ms，积分必须严丝合缝冻结 */
        {
            (void)MotionCtrl_StepOuter(
                &dd_m, &dd_f, &dd_cfg, &dd_load, &dd_cmd, &dd_fb, 0.0f, 0.00025f, 7.0f);
        }
        assert(dd_m.hold_phase == 2U && fabsf(dd_m.speed_integral_effort - frozen_int) < 1e-6f);
        dd_fb.joint_pos_rad = 0.495f; /* 5 mrad > 1.5 mrad 扰动 -> 解冻恢复积分 */
        (void)MotionCtrl_StepOuter(&dd_m, &dd_f, &dd_cfg, &dd_load, &dd_cmd, &dd_fb, 0.0f, 0.00025f, 7.0f);
        assert(dd_m.hold_phase == 1U && dd_m.speed_integral_effort > frozen_int + 1e-4f);
}

static void test_7_boot_enter_running_handover(YgProtoTestCtx *ctx)
{
    AxisRuntime *axis = ctx->axis;
    const DriveService *svc = ctx->svc;
    const ProtocolBusLink *link = ctx->link;
    (void)axis;
    (void)svc;
    (void)link;
    CanFrame tx;
    yg_protocol_frame_view_t rep;
    (void)rep;
    /* 重新进入运行态以承接 Section 4 的带载运行态 Type 56 BOOT_ENTER 交接测试 */
    uint8_t start_pos_unlim[4] = {3U, 1U, 0U, 0U};
    send_yg_req(6U, 117U, 152U, start_pos_unlim, 4U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 117U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 1U);
    step_axis_ticks(axis, 40U);
    assert(axis->state == AXIS_STATE_RUN && axis->host_pos_unlimited);

    /* 4. Type 56 BOOT_ENTER: 运行态先回 ACCEPTED+PENDING(1,1) 并停机，关波后回 ACCEPTED+READY(1,0) */
    uint8_t nonce_pl[8] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    send_yg_req(6U, 56U, 13U, nonce_pl, 8U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 56U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 1U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 1U);
    for (unsigned t = 0U; t < 40U; ++t)
    {
        SimMcu_StepPhysics(0U, axis->fast_dt_s);
        Axis_FastTick20kHz(axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(axis);
        }
    }
    send_yg_req(6U, 56U, 14U, nonce_pl, 8U);
    Protocol_Poll(svc, link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 56U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 1U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 0U);
    for (unsigned t = 0U; t < 20U; ++t)
    {
        SimMcu_StepPhysics(0U, axis->fast_dt_s);
        Axis_FastTick20kHz(axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(axis);
        }
    }
    Axis_ServicePoll(axis);
    assert(SimMcu_GetBootloadMagic() == 0x424F4F54U);
}

int main(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
        .spi_profile = SensorFusion_GetMt6835Profile(),
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0101U, PARAM_TYPE_U32, 6U) == PLAT_OK);

    DriveService svc = {
        .axis_count = 1U,
        .user_ctx = &axis,
        .post_command = svc_post_cmd,
        .read_telemetry = svc_read_tel,
        .read_freeze_frame = svc_read_freeze,
        .read_param = svc_read_param,
        .write_param = svc_write_param,
        .save_user_params = svc_save,
        .restore_defaults = svc_restore,
        .request_bootloader = svc_boot,
        .read_identity = svc_read_id,
        .confirm_boot_image = svc_confirm_boot,
        .read_diagnostics = svc_read_diag,
        .scope_arm = svc_scope_arm,
        .scope_read = svc_scope_read,
        .read_saved_param = svc_read_saved,
        .read_param_status = svc_param_status,
        .read_coord_crc = svc_coord_crc,
        .cyclic_control = svc_cyclic_ctrl,
        .cyclic_sync = svc_cyclic_sync,
        .cyclic_point = svc_cyclic_point,
        .cyclic_pop_feedback = svc_cyclic_pop_fb,
    };
    ProtocolBusLink link = {.bus_index = 0U, .pop_rx = Mcu_CanPopRx, .push_tx = Mcu_CanPushTx};
    assert(Protocol_Init(&svc, &link, 6U) == PLAT_OK);

    /* 上电零偏采集完成 */
    for (unsigned t = 0U; t < 100U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
    }


    YgProtoTestCtx ctx = {.axis = &axis, .svc = &svc, .link = &link};
    test_1_v5_info_boot_diag_scope(&ctx);
    test_2_v5_motion_scope_zero_mit(&ctx);
    test_3_legacy_route_a_caps_motion_lease(&ctx);
    test_4_legacy_route_a_params_and_zero_job(&ctx);
    test_5_cyclic_position_and_mit_stream(&ctx);
    test_6_roll_direct_drive_hold_regression();
    test_7_boot_enter_running_handover(&ctx);

    puts("[PASS] YG 29-bit Extended-ID CAN-FD dual-mode protocol (3-page GET_INFO v2.0.2, Type 56/57 OTA, "
         "v5 16B MIT/44B + Route A legacy 101..162 + Cyclic Position/4kHz MIT Type 200..204 + Roll Direct-Drive HOLD)");
    return 0;
}
