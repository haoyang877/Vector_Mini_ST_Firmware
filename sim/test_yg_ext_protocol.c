#include "axis_runtime.h"
#include "math_fast.h"
#include "mcu_hal.h"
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
    out->app_version = 0x00010C03U;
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
    if (ver == 0x00010C03U && crc == 0x12345678U)
    {
        s_boot_confirmed = true;
        return true;
    }
    return false;
}

static void
send_yg_req(uint8_t dst_node, uint16_t msg_type, uint16_t seq, const uint8_t *payload, uint32_t len)
{
    yg_protocol_can_id_fields_t idf = {3U, 2U, dst_node};
    uint32_t can_id = 0U;
    assert(yg_protocol_can_id_encode(&idf, &can_id) == YG_PROTOCOL_OK);

    yg_protocol_frame_view_t msg = {
        .version = YG_PROTOCOL_VERSION,
        .flags = YG_PROTOCOL_FLAGS_ACK_REQUEST,
        .source_node = 2U,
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

static yg_protocol_frame_view_t expect_yg_reply(CanFrame *storage, uint16_t expected_type)
{
    assert(SimMcu_PopCanTx(0U, storage));
    assert((storage->flags & CAN_FRAME_FLAG_EXT_ID) != 0U);
    yg_protocol_can_id_fields_t idf;
    assert(yg_protocol_can_id_decode(storage->id, &idf) == YG_PROTOCOL_OK);
    assert(idf.source_node == 6U && idf.destination_node == 2U);
    uint32_t plen = YgProtocol_ReadU32Le(storage->data + 10U);
    size_t exact = YG_PROTOCOL_HEADER_SIZE + (size_t)plen + YG_PROTOCOL_TRAILER_SIZE;
    yg_protocol_frame_view_t rep;
    assert(yg_protocol_frame_decode(storage->data, exact, &rep) == YG_PROTOCOL_OK);
    assert(rep.message_type == expected_type);
    return rep;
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

    /* 1. GET_INFO (0x0001) 三页查询 (Page 0/1/2) & BOOT_CONFIRM (57) & GET_STATUS (0x0003) */
    CanFrame tx;
    uint8_t page_req[12];
    memset(page_req, 0, sizeof(page_req));
    send_yg_req(6U, 0x0001U, 1U, page_req, 12U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    yg_protocol_frame_view_t rep = expect_yg_reply(&tx, 0x0001U);
    assert(rep.payload_length == 32U && rep.payload[0] == 0x16U &&
           YgProtocol_ReadU32Le(rep.payload + 20U) == 0x00010C03U);

    page_req[4] = 1U;
    page_req[8] = 1U;
    send_yg_req(6U, 0x0001U, 11U, page_req, 12U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 0x0001U);
    assert(rep.payload_length == 32U && rep.payload[21] == 6U && rep.payload[22] == 1U &&
           rep.payload[23] == 2U && YgProtocol_ReadU32Le(rep.payload + 24U) == 0x12345678U &&
           YgProtocol_ReadU32Le(rep.payload + 28U) == 0x53593549U);

    page_req[4] = 2U;
    page_req[8] = 2U;
    send_yg_req(6U, 0x0001U, 12U, page_req, 12U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 0x0001U);
    assert(rep.payload_length == 32U && YgProtocol_ReadU32Le(rep.payload + 0U) == 0x04560100U &&
           YgProtocol_ReadU32Le(rep.payload + 16U) == 0x08004000U);

    uint8_t confirm_pl[8];
    YgProtocol_WriteU32Le(confirm_pl, 0x00010C03U);
    YgProtocol_WriteU32Le(confirm_pl + 4U, 0x12345678U);
    send_yg_req(6U, 57U, 2U, confirm_pl, 8U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 57U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U && s_boot_confirmed);

    send_yg_req(6U, 0x0003U, 3U, NULL, 0U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 0x0003U);
    assert(rep.payload_length == 16U && rep.payload[4] == 1U && rep.payload[5] == 1U);

    /* 1.5. 首板安全自检 (Type 160 task=8) + DWT 与硬件体检诊断查询 (Type 129) */
    uint8_t hwc_pl[2] = {1U, (uint8_t)COMM_TASK_FACTORY_HW_CHECK};
    send_yg_req(6U, 160U, 21U, hwc_pl, 2U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 160U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    for (unsigned t = 0U; t < 3200U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(&axis);
        }
    }
    uint8_t diag_reset = 1U;
    send_yg_req(6U, 129U, 22U, &diag_reset, 1U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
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
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 130U);
    assert(rep.payload_length == 12U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           rep.payload[2] == (uint8_t)SCOPE_STATE_ARMED &&
           YgProtocol_ReadU16Le(rep.payload + 10U) == 20000U);

    /* 2. Type 116 CONTROL 下发速度 12.0 rad/s 并校验 44B 反馈与闭环收敛 */
    uint8_t ctrl_pl[16];
    memset(ctrl_pl, 0, sizeof(ctrl_pl));
    ctrl_pl[0] = 2U; /* SPEED */
    YgProtocol_WriteU32Le(ctrl_pl + 4U, (uint32_t)12000);
    send_yg_req(6U, 116U, 4U, ctrl_pl, 16U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U);

    for (unsigned t = 0U; t < 10000U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(&axis);
        }
    }

    send_yg_req(6U, 108U, 5U, NULL, 0U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    assert(rep.payload_length == 44U && rep.payload[41] == 6U); /* RUNNING */
    float vel_meas = (float)(int32_t)YgProtocol_ReadU32Le(rep.payload + 20U) * 0.001f;
    assert(fabsf(vel_meas - 12.0f) < 0.4f);

    /* 2.5. 验证速度启动后片上录波已录满 32 帧并可通过 op=2 导出 2 帧/包 */
    uint8_t scope_st = 0U;
    send_yg_req(6U, 130U, 24U, &scope_st, 1U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 130U);
    assert(rep.payload_length == 12U && rep.payload[2] == (uint8_t)SCOPE_STATE_DONE &&
           YgProtocol_ReadU16Le(rep.payload + 6U) == 32U);

    uint8_t scope_rd[4] = {2U, 0U, 0U, 2U};
    send_yg_req(6U, 130U, 25U, scope_rd, 4U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 130U);
    assert(rep.payload_length == 38U && YgProtocol_ReadU16Le(rep.payload) == 0U &&
           rep.payload[4] == 2U);

    /* 3. STOP + Type 160 SET_JOINT_ZERO (kind=6) 置机械零位 + Type 116 mode=4 MIT 阻抗跟踪 */
    send_yg_req(6U, 110U, 6U, NULL, 0U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 110U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    for (unsigned t = 0U; t < 200U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
    }
    uint8_t zero_pl[2] = {1U, (uint8_t)COMM_TASK_SET_JOINT_ZERO};
    send_yg_req(6U, 160U, 7U, zero_pl, 2U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 160U);
    assert(YgProtocol_ReadU16Le(rep.payload) == 0U);
    for (unsigned t = 0U; t < 40U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
    }
    send_yg_req(6U, 108U, 8U, NULL, 0U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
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
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 116U);
    assert(rep.payload_length == 44U && YgProtocol_ReadU16Le(rep.payload) == 0U);
    for (unsigned t = 0U; t < 8000U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(&axis);
        }
    }
    send_yg_req(6U, 108U, 10U, NULL, 0U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 108U);
    float mit_pos = (float)(int32_t)YgProtocol_ReadU32Le(rep.payload + 12U) * 0.001f;
    assert(rep.payload[41] == 6U && rep.payload[42] == 4U && fabsf(mit_pos - 0.50f) < 0.05f);

    /* 4. Type 56 BOOT_ENTER: 运行态先回 ACCEPTED+PENDING(1,1) 并停机，关波后回 ACCEPTED+READY(1,0) */
    uint8_t nonce_pl[8] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    send_yg_req(6U, 56U, 13U, nonce_pl, 8U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 56U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 1U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 1U);
    for (unsigned t = 0U; t < 40U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
    }
    send_yg_req(6U, 56U, 14U, nonce_pl, 8U);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    rep = expect_yg_reply(&tx, 56U);
    assert(rep.payload_length == 4U && YgProtocol_ReadU16Le(rep.payload) == 1U &&
           YgProtocol_ReadU16Le(rep.payload + 2U) == 0U);
    for (unsigned t = 0U; t < 20U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
    }
    Axis_ServicePoll(&axis);
    assert(SimMcu_GetBootloadMagic() == 0x424F4F54U);

    puts("[PASS] YG 29-bit Extended-ID CAN-FD protocol (3-page GET_INFO, Type 56/57 OTA, 116 "
         "CTRL/MIT, SET_ZERO, 44B feedback)");
    return 0;
}
