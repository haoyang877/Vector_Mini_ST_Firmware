#include "proto_yg_ext_internal.h"
#include "byte_codec.h"
#include "proto_yg_cyclic.h"
#include "proto_yg_legacy.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/*
 * [Layer 4 / 协议层] YG 扩展 CAN-FD v5 原生 5D 业务消息处理器：
 * - 统一单层 switch 路由信息/能力/引导页、运动控制、5D 参数读写、黑匣子/诊断/示波器与标定命令；
 * - 传输队列、帧解码与总路由位于 proto_yg_ext.c，本文件零硬件与控制核内部依赖。
 */

/* 1 字节旧高频快捷参数号 → 5D 参数 ID 映射（协议层保持不引入 param_store.h） */
#define YG_SHORTCUT_PID_NODE_ID 0x0101U
#define YG_SHORTCUT_PID_CURRENT_LIMIT 0x0501U
#define YG_SHORTCUT_PID_SPEED_KP 0x0406U
#define YG_SHORTCUT_PID_SPEED_KI 0x0407U
#define YG_SHORTCUT_PID_POS_KP 0x0409U
#define YG_SHORTCUT_PID_POS_KD 0x040AU

static uint32_t
encode_feedback_44b(const DriveService *svc, uint16_t code, uint16_t seq, uint8_t out[44])
{
    AxisTelemetry tel;
    svc->read_telemetry(svc->user_ctx, 0U, &tel);
    memset(out, 0, 44U);

    uint16_t valid = 0U;
    ByteWriter wr = ByteWriter_Init(out, 44U);
    ByteWriter_PutU16(&wr, code);
    ByteWriter_PutU16(&wr, seq);
    ByteWriter_PutU32(&wr, YgExt_MapFaultsToWire(tel.fault_bits));
    ByteWriter_PutU32(&wr, YG_INVALID_I32);
    ByteWriter_PutI32(
        &wr, YgExt_ScaleClamp(tel.joint_pos_rad, 1000.0f, INT32_MAX, YG_FB_VALID_POS, &valid));
    ByteWriter_PutU32(&wr, YG_INVALID_I32);
    ByteWriter_PutI32(
        &wr, YgExt_ScaleClamp(tel.joint_vel_rad_s, 1000.0f, INT32_MAX, YG_FB_VALID_VEL, &valid));
    ByteWriter_PutU16(&wr, 0U); /* [24..25] valid 回填 */
    ByteWriter_PutI16(
        &wr, (int16_t)YgExt_ScaleClamp(tel.vbus_v, 100.0f, INT16_MAX, YG_FB_VALID_VBUS, &valid));
    ByteWriter_PutU16(&wr, YG_INVALID_I16);
    ByteWriter_PutU16(&wr, YG_INVALID_I16);
    ByteWriter_PutI16(
        &wr, (int16_t)YgExt_ScaleClamp(tel.iq_a, 1000.0f, INT16_MAX, YG_FB_VALID_IQ, &valid));
    ByteWriter_PutI16(&wr,
                      (int16_t)YgExt_ScaleClamp(
                          tel.motor_temp_c, 100.0f, INT16_MAX, YG_FB_VALID_MOTOR_TEMP, &valid));
    ByteWriter_PutI16(
        &wr,
        (int16_t)YgExt_ScaleClamp(
            tel.torque_est_nm, 1000.0f, INT16_MAX, YG_FB_VALID_TORQUE_OR_VQ, &valid));
    ByteWriter_PutI16(
        &wr,
        (int16_t)YgExt_ScaleClamp(
            tel.dist_effort_est, 1000.0f, INT16_MAX, YG_FB_VALID_DIST_OR_VD, &valid));
    ByteCodec_WriteU16Le(out + 24U, valid);
    ByteWriter_PutU8(&wr, YgExt_GetNodeId());
    ByteWriter_PutU8(
        &wr, tel.fault_bits != 0U ? YG_WIRE_STATE_FAULT : YgExt_MapStateToWire(tel.state));
    ByteWriter_PutU8(&wr, YgExt_MapModeToWire(tel.active_mode));
    ByteWriter_PutU8(&wr, (uint8_t)(tel.sensor_health & 0xFFU));
    return (uint32_t)wr.pos;
}

static uint16_t resolve_param_id(const uint8_t *payload, uint32_t len, bool is_write)
{
    /* 支持 2 字节 5D 原生 ID (0x0101..0x0619)，兼容 1 字节旧高频快捷参数号 */
    if ((!is_write && len == 2U) || (is_write && len == 7U))
    {
        return ByteCodec_ReadU16Le(payload);
    }
    uint8_t legacy = payload[0];
    switch (legacy)
    {
    case 0x01U:
        return YG_SHORTCUT_PID_NODE_ID;
    case 0x10U:
        return YG_SHORTCUT_PID_CURRENT_LIMIT;
    case 0x20U:
        return YG_SHORTCUT_PID_SPEED_KP;
    case 0x21U:
        return YG_SHORTCUT_PID_SPEED_KI;
    case 0x30U:
        return YG_SHORTCUT_PID_POS_KP;
    case 0x31U:
        return YG_SHORTCUT_PID_POS_KD;
    default:
        return (uint16_t)legacy;
    }
}

static void init_axis_cmd(AxisCommand *cmd, uint32_t now_ms, AxisCommandOp op)
{
    memset(cmd, 0, sizeof(*cmd));
    cmd->cmd_seq = YgExt_NextCmdSeq();
    cmd->timestamp_ms = now_ms;
    cmd->op = op;
}

static void read_identity_safe(const DriveService *svc, DeviceIdentityInfo *info)
{
    memset(info, 0, sizeof(*info));
    if (svc->read_identity != NULL)
    {
        svc->read_identity(svc->user_ctx, info);
    }
}

static bool handle_v5_get_info(const DriveService *svc,
                               const yg_protocol_frame_view_t *req,
                               uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                               uint32_t *out_rep_len)
{
    uint16_t page = 0U;
    if (req->payload_length == 12U)
    {
        page = ByteCodec_ReadU16Le(req->payload + 8U);
    }
    else if (req->payload_length != 0U)
    {
        return false;
    }
    if (page > 2U)
    {
        return false;
    }
    DeviceIdentityInfo info;
    read_identity_safe(svc, &info);
    ByteWriter wr = ByteWriter_Init(rep, 32U);
    if (page == 0U)
    {
        ByteWriter_PutBytes(&wr, info.uid, 12U);
        ByteWriter_PutU32(&wr, info.product_id);
        ByteWriter_PutU16(&wr, info.hardware_revision);
        ByteWriter_PutU16(&wr, info.boot_api);
        ByteWriter_PutU32(&wr, info.app_version);
        ByteWriter_PutU32(&wr, info.boot_version);
        ByteWriter_PutU32(&wr, info.image_crc32);
    }
    else if (page == 1U)
    {
        if (info.sn_valid)
        {
            memcpy(rep, info.sn, 16U);
            ByteCodec_WriteU32Le(rep + 16U, info.motor_type);
            rep[20] = 1U;
        }
        rep[21] = YgExt_GetNodeId();
        rep[22] = YG_ROLE_APP;
        rep[23] = info.boot_state;
        ByteCodec_WriteU32Le(rep + 24U, info.image_crc32);
        ByteCodec_WriteU32Le(rep + 28U,
                             info.profile_magic != 0U ? info.profile_magic : YGI_PROFILE_MAGIC);
    }
    else
    {
        for (uint32_t i = 0U; i < 8U; ++i)
        {
            ByteWriter_PutU32(&wr, info.target_layout[i]);
        }
    }
    *out_rep_len = 32U;
    return true;
}

static uint32_t handle_v5_control(const DriveService *svc,
                                  const yg_protocol_frame_view_t *req,
                                  uint32_t now_ms,
                                  uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE])
{
    uint16_t code = YG_RES_BAD_LENGTH;
    if (req->payload_length == 16U)
    {
        uint8_t wire_mode = req->payload[0];
        float f0 = (float)ByteCodec_ReadI32Le(req->payload + 4U) * 0.001f;
        AxisCommand cmd;
        init_axis_cmd(&cmd, now_ms, CMD_OP_SET_TARGET);
        code = YG_RES_OK;
        if (wire_mode == YG_WIRE_MODE_TORQUE)
        {
            cmd.mode = CTRL_MODE_TORQUE;
            cmd.payload.torque.torque_nm = f0;
        }
        else if (wire_mode == YG_WIRE_MODE_SPEED)
        {
            cmd.mode = CTRL_MODE_SPEED;
            cmd.payload.speed.speed_rad_s = f0;
        }
        else if (wire_mode == YG_WIRE_MODE_POSITION)
        {
            cmd.mode = CTRL_MODE_POSITION_OTG;
            cmd.payload.position.pos_rad = f0;
        }
        else if (wire_mode == YG_WIRE_MODE_MIT)
        {
            cmd.mode = CTRL_MODE_MIT_IMPEDANCE;
            cmd.payload.mit.pos_rad = f0;
            cmd.payload.mit.vel_rad_s = (float)ByteCodec_ReadI16Le(req->payload + 8U) * 0.01f;
            cmd.payload.mit.kp = (float)ByteCodec_ReadU16Le(req->payload + 10U) * 0.01f;
            cmd.payload.mit.kd = (float)ByteCodec_ReadU16Le(req->payload + 12U) * 0.001f;
            cmd.payload.mit.torque_ff_nm = (float)ByteCodec_ReadI16Le(req->payload + 14U) * 0.001f;
        }
        else
        {
            code = YG_RES_UNSUPPORTED;
        }
        if (code == YG_RES_OK && !svc->post_command(svc->user_ctx, 0U, &cmd))
        {
            code = YG_RES_BUSY;
        }
    }
    return encode_feedback_44b(svc, code, req->sequence, rep);
}

static uint32_t
handle_v5_diagnostics(const DriveService *svc, const yg_protocol_frame_view_t *req, uint8_t rep[46])
{
    if (req->payload_length > 1U)
    {
        ByteCodec_WriteU16Le(rep, YG_RES_BAD_LENGTH);
        return 4U;
    }
    if (svc->read_diagnostics == NULL)
    {
        ByteCodec_WriteU16Le(rep, YG_RES_UNSUPPORTED);
        return 4U;
    }
    uint8_t op = req->payload_length == 1U ? req->payload[0] : 0U;
    AxisDiagnostics d;
    svc->read_diagnostics(svc->user_ctx, 0U, (op == 1U), &d);
    ByteWriter wr = ByteWriter_Init(rep, 46U);
    if (op == 2U)
    {
        /* 双编高精度计量快照（32 B）：供减速机背隙与双编实时角差测量 */
        ByteWriter_PutU16(&wr, YG_RES_OK);
        ByteWriter_PutU16(&wr, d.sensor_health);
        ByteWriter_PutF32(&wr, d.rotor_pos_rad);
        ByteWriter_PutF32(&wr, d.joint_pos_rad);
        ByteWriter_PutF32(&wr, d.output_abs_rad);
        ByteWriter_PutF32(&wr, d.dual_diff_rad);
        ByteWriter_PutF32(&wr, d.iq_a);
        ByteWriter_PutU16(&wr, d.hall_sin_raw);
        ByteWriter_PutU16(&wr, d.hall_cos_raw);
        ByteWriter_PutU16(&wr, d.rotor_mech_q15);
        ByteWriter_PutU16(&wr, (uint16_t)d.output_valid);
        return (uint32_t)wr.pos;
    }
    ByteWriter_PutU16(&wr, YG_RES_OK);
    ByteWriter_PutU16(&wr, d.cycles_per_us);
    ByteWriter_PutU16(&wr, d.fast_last_cycles);
    ByteWriter_PutU16(&wr, d.fast_avg_cycles);
    ByteWriter_PutU16(&wr, d.fast_max_cycles);
    ByteWriter_PutU16(&wr, d.outer_last_cycles);
    ByteWriter_PutU16(&wr, d.outer_avg_cycles);
    ByteWriter_PutU16(&wr, d.outer_max_cycles);
    ByteWriter_PutU32(&wr, d.fast_tick_count);
    ByteWriter_PutU16(&wr, d.outer_overrun_count);
    ByteWriter_PutU16(&wr, d.hw_check.pass_mask);
    ByteWriter_PutU16(&wr, d.hw_check.rotor_valid_permille);
    ByteWriter_PutU16(&wr, d.hw_check.rotor_span_q15);
    ByteWriter_PutU16(&wr, d.hw_check.vbus_10mv);
    ByteWriter_PutU16(&wr, d.hw_check.noise_peak_ma);
    ByteWriter_PutI16(&wr, d.hw_check.phase_resp_ma[0]);
    ByteWriter_PutI16(&wr, d.hw_check.phase_resp_ma[1]);
    ByteWriter_PutI16(&wr, d.hw_check.phase_resp_ma[2]);
    ByteWriter_PutU16(&wr, d.hw_check.kcl_err_ma);
    ByteWriter_PutU8(&wr, d.hw_check.completed);
    ByteWriter_PutU8(&wr, d.hw_check.passed);
    ByteWriter_PutU16(&wr, d.fast_sensor_cycles);
    return (uint32_t)wr.pos;
}

static uint32_t
handle_v5_scope(const DriveService *svc, const yg_protocol_frame_view_t *req, uint8_t rep[46])
{
    if (svc->scope_arm == NULL || svc->scope_read == NULL)
    {
        ByteCodec_WriteU16Le(rep, YG_RES_UNSUPPORTED);
        return 4U;
    }
    if (req->payload_length < 1U)
    {
        ByteCodec_WriteU16Le(rep, YG_RES_BAD_LENGTH);
        return 4U;
    }
    uint8_t op = req->payload[0];
    AxisScopeStatus sst;
    memset(&sst, 0, sizeof(sst));
    ByteWriter wr = ByteWriter_Init(rep, 46U);
    if (op == 0U || op == 1U || op == 3U)
    {
        PlatformStatus st = PLAT_OK;
        if (op == 1U)
        {
            if (req->payload_length != 8U)
            {
                ByteCodec_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                return 4U;
            }
            st = svc->scope_arm(svc->user_ctx,
                                0U,
                                req->payload[1],
                                ByteCodec_ReadU16Le(req->payload + 2U),
                                ByteCodec_ReadU16Le(req->payload + 4U),
                                ByteCodec_ReadI16Le(req->payload + 6U),
                                &sst);
        }
        else if (op == 3U)
        {
            st = svc->scope_arm(svc->user_ctx, 0U, 0U, 1U, 0U, 0, &sst);
        }
        else
        {
            st = svc->scope_read(svc->user_ctx, 0U, 0U, 0U, NULL, NULL, &sst);
        }
        ByteWriter_PutU16(&wr, YgExt_StatusToCode(st));
        ByteWriter_PutU8(&wr, sst.state);
        ByteWriter_PutU8(&wr, sst.trigger_mode);
        ByteWriter_PutU16(&wr, sst.decim);
        ByteWriter_PutU16(&wr, sst.captured_count);
        ByteWriter_PutU16(&wr, sst.capacity);
        ByteWriter_PutU16(&wr, sst.sample_rate_hz);
        return (uint32_t)wr.pos;
    }
    if (op == 2U && req->payload_length == 4U)
    {
        uint16_t start_idx = ByteCodec_ReadU16Le(req->payload + 1U);
        uint8_t max_cnt = req->payload[3] > 2U ? 2U : req->payload[3];
        ScopeSample samples[2];
        uint8_t got = 0U;
        PlatformStatus st =
            svc->scope_read(svc->user_ctx, 0U, start_idx, max_cnt, samples, &got, &sst);
        ByteWriter_PutU16(&wr, YgExt_StatusToCode(st));
        ByteWriter_PutU16(&wr, start_idx);
        ByteWriter_PutU8(&wr, got);
        ByteWriter_PutU8(&wr, sst.state);
        for (uint8_t i = 0U; i < got && (wr.pos + 16U) <= wr.cap; ++i)
        {
            uint8_t *dst = wr.buf + wr.pos;
            ByteCodec_WriteI16Le(dst + 0U, samples[i].iq_ref_ma);
            ByteCodec_WriteI16Le(dst + 2U, samples[i].iq_meas_ma);
            ByteCodec_WriteI16Le(dst + 4U, samples[i].id_meas_ma);
            ByteCodec_WriteI16Le(dst + 6U, samples[i].iq_cog_ma);
            ByteCodec_WriteI16Le(dst + 8U, samples[i].vel_mrads);
            ByteCodec_WriteI16Le(dst + 10U, samples[i].pos_mrad);
            ByteCodec_WriteI16Le(dst + 12U, samples[i].trq_mnm);
            ByteCodec_WriteI16Le(dst + 14U, samples[i].dist_mnm);
            wr.pos += 16U;
        }
        return (uint32_t)wr.pos;
    }
    ByteCodec_WriteU16Le(rep, YG_RES_BAD_FIELD);
    return 4U;
}

bool YgExt_HandleV5Message(const DriveService *svc,
                           const ProtocolBusLink *link,
                           const yg_protocol_frame_view_t *req,
                           uint32_t now_ms,
                           uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                           uint32_t *out_rep_len,
                           bool *out_consumed)
{
    *out_consumed = false;
    *out_rep_len = 4U;
    uint16_t code = YG_RES_OK;

    switch (req->message_type)
    {
    case YG_EXT_MSG_GET_INFO:
        return handle_v5_get_info(svc, req, rep, out_rep_len);

    case YG_EXT_MSG_GET_CAPS:
        YgLegacy_EncodeCaps(svc, rep);
        *out_rep_len = 16U;
        return true;

    case YG_EXT_MSG_GET_STATUS:
    {
        DeviceIdentityInfo info;
        read_identity_safe(svc, &info);
        rep[4] = YG_ROLE_APP;
        rep[5] = info.boot_state;
        ByteCodec_WriteU16Le(rep + 6U, 1U);
        YgProtocol_WriteU64Le(rep + 8U, 1ULL);
        *out_rep_len = 16U;
        break;
    }

    case YG_EXT_MSG_BOOT_ENTER:
    {
        if (req->payload_length != 8U)
        {
            code = YG_RES_BAD_LENGTH;
            break;
        }
        if (YgProtocol_ReadU64Le(req->payload) == 0ULL)
        {
            code = YG_RES_BAD_FIELD;
            break;
        }
        AxisTelemetry tel;
        svc->read_telemetry(svc->user_ctx, 0U, &tel);
        if (tel.state != AXIS_STATE_OFF && tel.state != AXIS_STATE_BOOTLOAD)
        {
            AxisCommand stop_cmd;
            init_axis_cmd(&stop_cmd,
                          now_ms,
                          (tel.state == AXIS_STATE_FAULT) ? CMD_OP_CLEAR_FAULT : CMD_OP_DISABLE);
            (void)svc->post_command(svc->user_ctx, 0U, &stop_cmd);
            ByteCodec_WriteU16Le(rep + 2U, 1U);
            code = YG_RES_ACCEPTED;
            break;
        }
        PlatformStatus st = svc->request_bootloader(svc->user_ctx, 0U, YgExt_GetNodeId());
        ByteCodec_WriteU16Le(rep + 2U, 0U);
        code = (st == PLAT_OK) ? YG_RES_ACCEPTED : YgExt_StatusToCode(st);
        break;
    }

    case YG_EXT_MSG_BOOT_CONFIRM:
        code = YG_RES_BAD_LENGTH;
        if (req->payload_length == 8U)
        {
            uint32_t ver = ByteCodec_ReadU32Le(req->payload);
            uint32_t crc = ByteCodec_ReadU32Le(req->payload + 4U);
            bool ok = svc->confirm_boot_image != NULL &&
                      svc->confirm_boot_image(svc->user_ctx, ver, crc);
            code = ok ? YG_RES_OK : YG_RES_DENIED;
        }
        break;

    case YG_EXT_MSG_GET_STATE:
        *out_rep_len = encode_feedback_44b(svc, YG_RES_OK, req->sequence, rep);
        return true;

    case YG_EXT_MSG_CONTROL:
        *out_rep_len = handle_v5_control(svc, req, now_ms, rep);
        return true;

    case YG_EXT_MSG_START:
        break;

    case YG_EXT_MSG_STOP:
    case YG_EXT_MSG_CLEAR_FAULT:
    {
        AxisCommand cmd;
        init_axis_cmd(&cmd,
                      now_ms,
                      (req->message_type == YG_EXT_MSG_CLEAR_FAULT) ? CMD_OP_CLEAR_FAULT
                                                                    : CMD_OP_DISABLE);
        code = svc->post_command(svc->user_ctx, 0U, &cmd) ? YG_RES_OK : YG_RES_BUSY;
        break;
    }

    case YG_EXT_MSG_READ_PARAM:
    {
        if (req->payload_length < 1U || req->payload_length > 2U)
        {
            code = YG_RES_BAD_LENGTH;
            break;
        }
        uint16_t pid = resolve_param_id(req->payload, req->payload_length, false);
        ParamType ptype = PARAM_TYPE_U32;
        uint32_t raw = 0U;
        PlatformStatus st = svc->read_param(svc->user_ctx, 0U, pid, &ptype, &raw);
        code = YgExt_StatusToCode(st);
        if (st == PLAT_OK)
        {
            ByteCodec_WriteU16Le(rep + 4U, pid);
            rep[6] = (uint8_t)ptype;
            ByteCodec_WriteU32Le(rep + 7U, raw);
            *out_rep_len = 11U;
        }
        break;
    }

    case YG_EXT_MSG_WRITE_PARAM:
    {
        if (req->payload_length != 6U && req->payload_length != 7U)
        {
            code = YG_RES_BAD_LENGTH;
            break;
        }
        uint16_t pid = resolve_param_id(req->payload, req->payload_length, true);
        bool wide = (req->payload_length == 7U);
        ParamType ptype = (ParamType)req->payload[wide ? 2U : 1U];
        uint32_t raw = ByteCodec_ReadU32Le(req->payload + (wide ? 3U : 2U));
        code = YgExt_StatusToCode(svc->write_param(svc->user_ctx, 0U, pid, ptype, raw));
        break;
    }

    case YG_EXT_MSG_SAVE_PARAM:
        code = YgExt_StatusToCode(svc->save_user_params(svc->user_ctx, 0U));
        break;

    case YG_EXT_MSG_RESTORE_DEF:
        code = YgExt_StatusToCode(svc->restore_defaults(svc->user_ctx, 0U));
        break;

    case YG_EXT_MSG_FREEZE_FRAME:
    {
        FaultFreezeFrame freeze;
        if (svc->read_freeze_frame(svc->user_ctx, 0U, &freeze))
        {
            CanFrame raw_tx;
            memset(&raw_tx, 0, sizeof(raw_tx));
            yg_protocol_can_id_fields_t idf_ff = {
                YG_CAN_PRIO_NORMAL, YgExt_GetNodeId(), req->source_node};
            (void)yg_protocol_can_id_encode(&idf_ff, &raw_tx.id);
            raw_tx.dlc = 64U;
            raw_tx.flags = CAN_FRAME_FLAG_EXT_ID | CAN_FRAME_FLAG_FDF | CAN_FRAME_FLAG_BRS;
            memcpy(raw_tx.data, &freeze, sizeof(freeze));
            YgExt_EnqueueRawFrame(link, &raw_tx);
            *out_consumed = true;
            return true;
        }
        code = YG_RES_FAILED;
        break;
    }

    case YG_EXT_MSG_DIAGNOSTICS:
        *out_rep_len = handle_v5_diagnostics(svc, req, rep);
        return true;

    case YG_EXT_MSG_SCOPE:
        *out_rep_len = handle_v5_scope(svc, req, rep);
        return true;

    case YG_EXT_MSG_CALIBRATION:
    {
        if (req->payload_length != 2U)
        {
            code = YG_RES_BAD_LENGTH;
            break;
        }
        AxisCommand cmd;
        if (req->payload[0] == 1U || req->payload[0] == 2U)
        {
            init_axis_cmd(&cmd,
                          now_ms,
                          (req->payload[0] == 1U) ? CMD_OP_START_COMMISSIONING
                                                  : CMD_OP_CANCEL_COMMISSIONING);
            cmd.payload.commissioning.task_id = req->payload[1];
            (void)svc->post_command(svc->user_ctx, 0U, &cmd);
        }
        AxisTelemetry tel;
        svc->read_telemetry(svc->user_ctx, 0U, &tel);
        rep[4] = tel.commissioning_state;
        rep[5] = tel.commissioning_progress_pct;
        *out_rep_len = 6U;
        break;
    }

    default:
        return false;
    }

    ByteCodec_WriteU16Le(rep, code);
    return true;
}
