#include "protocol_port.h"

#include "yg_protocol_can_id.h"
#include "yg_protocol_common.h"
#include "yg_protocol_frame_codec.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/*
 * [横9] YG 29-bit 扩展帧 CAN-FD 协议适配器（兼容现役上位机与 Bootloader OTA 握手）：
 * - 零硬件依赖、零功率板依赖、零 FOC 内部依赖，仅通过 DriveService 门面与 5D 内核交互。
 * - 支持现役 0xA55A 帧头 + 双 CRC16 编解码：
 *     0x0001 GET_INFO / 0x0002 GET_CAPS / 0x0003 GET_DEVICE_STATUS
 *     56 BOOT_ENTER / 57 BOOT_CONFIRM
 *     107 CLEAR_FAULT / 108 GET_MOTOR_STATE (44B) / 110 STOP / 116 CONTROL / 117 START
 *     120 READ_PARAM / 121 WRITE_PARAM / 122 SAVE_PARAM / 125 RESTORE_DEFAULTS
 *     128 READ_FREEZE_FRAME (64B) / 160 CALIBRATION
 */

#define YG_EXT_MSG_GET_INFO 0x0001U
#define YG_EXT_MSG_GET_CAPS 0x0002U
#define YG_EXT_MSG_GET_STATUS 0x0003U
#define YG_EXT_MSG_BOOT_ENTER 56U
#define YG_EXT_MSG_BOOT_CONFIRM 57U
#define YG_EXT_MSG_CLEAR_FAULT 107U
#define YG_EXT_MSG_GET_STATE 108U
#define YG_EXT_MSG_STOP 110U
#define YG_EXT_MSG_CONTROL 116U
#define YG_EXT_MSG_START 117U
#define YG_EXT_MSG_READ_PARAM 120U
#define YG_EXT_MSG_WRITE_PARAM 121U
#define YG_EXT_MSG_SAVE_PARAM 122U
#define YG_EXT_MSG_RESTORE_DEF 125U
#define YG_EXT_MSG_FREEZE_FRAME 128U
#define YG_EXT_MSG_DIAGNOSTICS 129U
#define YG_EXT_MSG_SCOPE 130U
#define YG_EXT_MSG_CALIBRATION 160U

#define YG_RES_OK 0U
#define YG_RES_ACCEPTED 1U
#define YG_RES_UNSUPPORTED 2U
#define YG_RES_BAD_LENGTH 3U
#define YG_RES_BAD_FIELD 4U
#define YG_RES_DENIED 5U
#define YG_RES_BUSY 6U
#define YG_RES_FAILED 8U
#define YG_RES_OUT_OF_RANGE 11U

static uint8_t s_node_id = 1U;
static uint32_t s_cmd_seq = 0U;

static uint16_t status_to_yg_code(PlatformStatus st)
{
    switch (st)
    {
    case PLAT_OK:
        return YG_RES_OK;
    case PLAT_ERR_INVALID_ARG:
        return YG_RES_BAD_FIELD;
    case PLAT_ERR_OUT_OF_RANGE:
        return YG_RES_OUT_OF_RANGE;
    case PLAT_ERR_DENIED_STATE:
        return YG_RES_DENIED;
    case PLAT_ERR_BUSY:
        return YG_RES_BUSY;
    case PLAT_ERR_UNSUPPORTED:
        return YG_RES_UNSUPPORTED;
    default:
        return YG_RES_FAILED;
    }
}

static int32_t scale_clamp(float val, float scale, int32_t max_val, uint16_t bit, uint16_t *valid)
{
    if (!isfinite(val))
    {
        return -max_val - 1;
    }
    float scaled = val * scale;
    float lim = (max_val == INT32_MAX) ? 2147483648.0f : ((float)max_val + 0.5f);
    if (fabsf(scaled) >= lim)
    {
        return -max_val - 1;
    }
    *valid |= bit;
    return (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
}

static uint32_t map_5d_faults_to_wire(uint32_t f)
{
    uint32_t w = 0U;
    if ((f & (FAULT_BIT_HW_OVERCURRENT | FAULT_BIT_SW_OVERCURRENT)) != 0U)
    {
        w |= PROTOCOL_FAULT_OVERCURRENT;
    }
    if ((f & FAULT_BIT_OVERVOLTAGE) != 0U)
    {
        w |= PROTOCOL_FAULT_OVERVOLTAGE;
    }
    if ((f & FAULT_BIT_UNDERVOLTAGE) != 0U)
    {
        w |= PROTOCOL_FAULT_UNDERVOLTAGE;
    }
    if ((f & (FAULT_BIT_ROTOR_SENSOR | FAULT_BIT_OUTPUT_SENSOR)) != 0U)
    {
        w |= PROTOCOL_FAULT_ENCODER;
    }
    if ((f & FAULT_BIT_COMM_TIMEOUT) != 0U)
    {
        w |= PROTOCOL_FAULT_CAN_DISCONNECTED;
    }
    if ((f & FAULT_BIT_SENSORLESS) != 0U)
    {
        w |= PROTOCOL_FAULT_SENSORLESS;
    }
    if ((f & FAULT_BIT_INVALID_PARAM) != 0U)
    {
        w |= PROTOCOL_FAULT_INVALID_PARAMETERS;
    }
    if ((f & (FAULT_BIT_MOTOR_OVERTEMP | FAULT_BIT_MOSFET_OVERTEMP | FAULT_BIT_THERMAL_I2T)) != 0U)
    {
        w |= PROTOCOL_FAULT_MOTOR_OVERTEMPERATURE;
    }
    if (f != 0U && w == 0U)
    {
        w |= PROTOCOL_FAULT_UNKNOWN;
    }
    return w;
}

static uint8_t map_state_to_wire(AxisState st)
{
    switch (st)
    {
    case AXIS_STATE_OFF:
        return 5U; /* IDLE */
    case AXIS_STATE_RUN:
        return 6U; /* RUNNING */
    case AXIS_STATE_CALIBRATE:
        return 4U; /* CALIBRATION */
    case AXIS_STATE_FAULT:
        return 8U; /* FAULT */
    default:
        return 3U;
    }
}

static uint8_t map_mode_to_wire(ControlMode m)
{
    switch (m)
    {
    case CTRL_MODE_TORQUE:
        return 1U;
    case CTRL_MODE_SPEED:
        return 2U;
    case CTRL_MODE_POSITION_OTG:
        return 3U;
    case CTRL_MODE_MIT_IMPEDANCE:
        return 4U;
    default:
        return 0U;
    }
}

static uint32_t
encode_feedback_44b(const DriveService *svc, uint16_t code, uint16_t seq, uint8_t out[44])
{
    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);
    memset(out, 0, 44U);

    uint16_t valid = 0U;
    YgProtocol_WriteU16Le(out, code);
    YgProtocol_WriteU16Le(out + 2U, seq);
    YgProtocol_WriteU32Le(out + 4U, map_5d_faults_to_wire(tel.fault_bits));

    YgProtocol_WriteU32Le(out + 8U, 0x80000000U);
    YgProtocol_WriteU32Le(
        out + 12U, (uint32_t)scale_clamp(tel.joint_pos_rad, 1000.0f, INT32_MAX, 1U << 1U, &valid));
    YgProtocol_WriteU32Le(out + 16U, 0x80000000U);
    YgProtocol_WriteU32Le(
        out + 20U,
        (uint32_t)scale_clamp(tel.joint_vel_rad_s, 1000.0f, INT32_MAX, 1U << 3U, &valid));

    YgProtocol_WriteU16Le(out + 26U,
                          (uint16_t)scale_clamp(tel.vbus_v, 100.0f, INT16_MAX, 1U << 4U, &valid));
    YgProtocol_WriteU16Le(out + 28U, 0x8000U);
    YgProtocol_WriteU16Le(out + 30U, 0x8000U);
    YgProtocol_WriteU16Le(out + 32U,
                          (uint16_t)scale_clamp(tel.iq_a, 1000.0f, INT16_MAX, 1U << 7U, &valid));
    YgProtocol_WriteU16Le(
        out + 34U, (uint16_t)scale_clamp(tel.motor_temp_c, 100.0f, INT16_MAX, 1U << 9U, &valid));
    YgProtocol_WriteU16Le(
        out + 36U, (uint16_t)scale_clamp(tel.torque_est_nm, 1000.0f, INT16_MAX, 1U << 10U, &valid));
    YgProtocol_WriteU16Le(
        out + 38U,
        (uint16_t)scale_clamp(tel.dist_effort_est, 1000.0f, INT16_MAX, 1U << 11U, &valid));

    YgProtocol_WriteU16Le(out + 24U, valid);
    out[40] = s_node_id;
    out[41] = tel.fault_bits != 0U ? 8U : map_state_to_wire(tel.state);
    out[42] = map_mode_to_wire(tel.active_mode);
    out[43] = (uint8_t)(tel.sensor_health & 0xFFU);
    return 44U;
}

static uint16_t resolve_param_id(const uint8_t *payload, uint32_t len, bool is_write)
{
    /* 支持 2 字节 5D 原生 ID (0x0101..0x0619)，兼容 1 字节旧高频快捷参数号 */
    if (!is_write && len == 2U)
    {
        return YgProtocol_ReadU16Le(payload);
    }
    if (is_write && len == 7U)
    {
        return YgProtocol_ReadU16Le(payload);
    }
    uint8_t legacy = payload[0];
    switch (legacy)
    {
    case 0x01U:
        return 0x0101U; /* node_id */
    case 0x10U:
        return 0x0501U; /* current_limit_a */
    case 0x20U:
        return 0x0406U; /* speed_kp */
    case 0x21U:
        return 0x0407U; /* speed_ki */
    case 0x30U:
        return 0x0409U; /* pos_kp */
    case 0x31U:
        return 0x040AU; /* pos_kd */
    default:
        return (uint16_t)legacy;
    }
}

static uint8_t align_can_fd_len(size_t len)
{
    static const uint8_t s_fd_lens[] = {20U, 24U, 32U, 48U, 64U};
    for (size_t i = 0U; i < sizeof(s_fd_lens); ++i)
    {
        if (len <= s_fd_lens[i])
        {
            return s_fd_lens[i];
        }
    }
    return 0U;
}

static void send_yg_reply(const ProtocolBusLink *link,
                          const yg_protocol_frame_view_t *req,
                          const uint8_t *payload,
                          uint32_t payload_len)
{
    yg_protocol_can_id_fields_t idf = {
        .priority = 3U,
        .source_node = s_node_id,
        .destination_node = req->source_node,
    };
    uint32_t can_id = 0U;
    if (yg_protocol_can_id_encode(&idf, &can_id) != YG_PROTOCOL_OK)
    {
        return;
    }
    yg_protocol_frame_view_t msg = {
        .version = YG_PROTOCOL_VERSION,
        .flags = YG_PROTOCOL_FLAGS_RESPONSE,
        .source_node = s_node_id,
        .destination_node = req->source_node,
        .message_type = req->message_type,
        .sequence = req->sequence,
        .payload_length = payload_len,
        .reserved = 0U,
        .payload = payload,
    };
    CanFrame tx;
    memset(&tx, 0, sizeof(tx));
    size_t written = 0U;
    if (yg_protocol_frame_encode(&msg, tx.data, sizeof(tx.data), &written) != YG_PROTOCOL_OK)
    {
        return;
    }
    uint8_t aligned = align_can_fd_len(written);
    if (aligned == 0U)
    {
        return;
    }
    tx.id = can_id;
    tx.dlc = aligned;
    tx.flags = CAN_FRAME_FLAG_EXT_ID | CAN_FRAME_FLAG_FDF | CAN_FRAME_FLAG_BRS;
    (void)link->push_tx(link->bus_index, &tx);
}

PlatformStatus
Protocol_Init(const DriveService *service, const ProtocolBusLink *link, uint8_t node_id)
{
    if (service == NULL || link == NULL || node_id == 0U ||
        node_id == YG_PROTOCOL_BROADCAST_NODE_ID)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    s_node_id = node_id;
    s_cmd_seq = 0U;
    return PLAT_OK;
}

void Protocol_Poll(const DriveService *service, const ProtocolBusLink *link, uint32_t now_ms)
{
    CanFrame rx;
    uint8_t budget = 8U;
    while (budget-- > 0U && link->pop_rx(link->bus_index, &rx))
    {
        if ((rx.flags & CAN_FRAME_FLAG_EXT_ID) == 0U)
        {
            continue;
        }
        yg_protocol_can_id_fields_t idf;
        if (yg_protocol_can_id_decode(rx.id, &idf) != YG_PROTOCOL_OK)
        {
            continue;
        }
        if (idf.destination_node != s_node_id &&
            idf.destination_node != YG_PROTOCOL_BROADCAST_NODE_ID)
        {
            continue;
        }
        if (rx.dlc < 20U || rx.dlc > 64U)
        {
            continue;
        }
        uint32_t wire_plen = YgProtocol_ReadU32Le(rx.data + 10U);
        if (wire_plen > YG_PROTOCOL_MAX_PAYLOAD_SIZE)
        {
            continue;
        }
        size_t exact_len = YG_PROTOCOL_HEADER_SIZE + (size_t)wire_plen + YG_PROTOCOL_TRAILER_SIZE;
        if (exact_len > rx.dlc || align_can_fd_len(exact_len) != rx.dlc)
        {
            continue;
        }
        bool pad_ok = true;
        for (size_t pi = exact_len; pi < rx.dlc; ++pi)
        {
            if (rx.data[pi] != 0U)
            {
                pad_ok = false;
                break;
            }
        }
        if (!pad_ok)
        {
            continue;
        }
        yg_protocol_frame_view_t req;
        if (yg_protocol_frame_decode(rx.data, exact_len, &req) != YG_PROTOCOL_OK)
        {
            continue;
        }
        if (req.destination_node != s_node_id &&
            req.destination_node != YG_PROTOCOL_BROADCAST_NODE_ID)
        {
            continue;
        }

        uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE];
        memset(rep, 0, sizeof(rep));
        uint32_t rep_len = 4U;

        switch (req.message_type)
        {
        case YG_EXT_MSG_GET_INFO:
        {
            uint16_t page = 0U;
            if (req.payload_length == 12U)
            {
                page = YgProtocol_ReadU16Le(req.payload + 8U);
            }
            else if (req.payload_length != 0U)
            {
                continue;
            }
            if (page > 2U)
            {
                continue;
            }
            DeviceIdentityInfo info;
            memset(&info, 0, sizeof(info));
            if (service->read_identity != NULL)
            {
                service->read_identity(service->user_ctx, &info);
            }
            if (page == 0U)
            {
                /* Page 0: 严格对齐现役 32B ProtocolInfo 线格式 */
                memcpy(rep, info.uid, 12U);
                YgProtocol_WriteU32Le(rep + 12U, info.product_id);
                YgProtocol_WriteU16Le(rep + 16U, info.hardware_revision);
                YgProtocol_WriteU16Le(rep + 18U, info.boot_api);
                YgProtocol_WriteU32Le(rep + 20U, info.app_version);
                YgProtocol_WriteU32Le(rep + 24U, info.boot_version);
                YgProtocol_WriteU32Le(rep + 28U, info.image_crc32);
            }
            else if (page == 1U)
            {
                /* Page 1: 严格对齐 DeviceIdentity_EncodeInfo 32B（UpgradeClient 必检） */
                if (info.sn_valid)
                {
                    memcpy(rep, info.sn, 16U);
                    YgProtocol_WriteU32Le(rep + 16U, info.motor_type);
                    rep[20] = 1U;
                }
                rep[21] = s_node_id;
                rep[22] = 1U; /* role = APP */
                rep[23] = info.boot_state;
                YgProtocol_WriteU32Le(rep + 24U, info.image_crc32);
                YgProtocol_WriteU32Le(rep + 28U,
                                      info.profile_magic != 0U ? info.profile_magic : 0x53593549U);
            }
            else
            {
                /* Page 2: 8 x uint32 目标布局与版本几何表（UpgradeClient check_target 必检） */
                for (uint32_t i = 0U; i < 8U; ++i)
                {
                    YgProtocol_WriteU32Le(rep + i * 4U, info.target_layout[i]);
                }
            }
            rep_len = 32U;
            break;
        }

        case YG_EXT_MSG_GET_CAPS:
        {
            /* 严格对齐现役 16B ProtocolCaps 线格式（无 4B 状态头） */
            uint32_t feats = PROTOCOL_FEATURE_PARAMETER_SERVICE | PROTOCOL_FEATURE_OUTPUT_FEEDBACK |
                             PROTOCOL_FEATURE_OUTPUT_COORDINATES | (1UL << 29U);
            YgProtocol_WriteU32Le(rep, feats);
            YgProtocol_WriteU16Le(rep + 4U, 0x000EU);
            YgProtocol_WriteU16Le(rep + 6U, 64U);
            YgProtocol_WriteU16Le(rep + 8U, 46U);
            YgProtocol_WriteU16Le(rep + 10U, 4U);
            YgProtocol_WriteU16Le(rep + 12U, 500U);
            YgProtocol_WriteU16Le(rep + 14U, 5000U);
            rep_len = 16U;
            break;
        }

        case YG_EXT_MSG_GET_STATUS:
        {
            DeviceIdentityInfo info;
            memset(&info, 0, sizeof(info));
            if (service->read_identity != NULL)
            {
                service->read_identity(service->user_ctx, &info);
            }
            YgProtocol_WriteU16Le(rep, YG_RES_OK);
            YgProtocol_WriteU16Le(rep + 2U, 0U);
            rep[4] = 1U; /* APP role */
            rep[5] = info.boot_state;
            YgProtocol_WriteU16Le(rep + 6U, 1U); /* epoch_valid */
            YgProtocol_WriteU64Le(rep + 8U, 1ULL);
            rep_len = 16U;
            break;
        }

        case YG_EXT_MSG_BOOT_ENTER:
        {
            if (req.payload_length != 8U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                rep_len = 4U;
                break;
            }
            if (YgProtocol_ReadU64Le(req.payload) == 0ULL)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
                rep_len = 4U;
                break;
            }
            AxisTelemetry tel;
            memset(&tel, 0, sizeof(tel));
            service->read_telemetry(service->user_ctx, 0U, &tel);
            if (tel.state != AXIS_STATE_OFF && tel.state != AXIS_STATE_BOOTLOAD)
            {
                /* 运行/标定/故障中先下发关波停机，回 ACCEPTED+PENDING(1) 待下一拍就绪 */
                AxisCommand stop_cmd;
                memset(&stop_cmd, 0, sizeof(stop_cmd));
                stop_cmd.cmd_seq = ++s_cmd_seq;
                stop_cmd.timestamp_ms = now_ms;
                stop_cmd.op = (tel.state == AXIS_STATE_FAULT) ? CMD_OP_CLEAR_FAULT : CMD_OP_DISABLE;
                (void)service->post_command(service->user_ctx, 0U, &stop_cmd);
                YgProtocol_WriteU16Le(rep, YG_RES_ACCEPTED);
                YgProtocol_WriteU16Le(rep + 2U, 1U);
                rep_len = 4U;
                break;
            }
            PlatformStatus st = service->request_bootloader(service->user_ctx, 0U, s_node_id);
            if (st == PLAT_OK)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_ACCEPTED);
                YgProtocol_WriteU16Le(rep + 2U, 0U); /* READY */
            }
            else
            {
                YgProtocol_WriteU16Le(rep, status_to_yg_code(st));
                YgProtocol_WriteU16Le(rep + 2U, 0U);
            }
            rep_len = 4U;
            break;
        }

        case YG_EXT_MSG_BOOT_CONFIRM:
        {
            uint16_t code = YG_RES_BAD_LENGTH;
            if (req.payload_length == 8U)
            {
                uint32_t ver = YgProtocol_ReadU32Le(req.payload);
                uint32_t crc = YgProtocol_ReadU32Le(req.payload + 4U);
                bool ok = service->confirm_boot_image != NULL &&
                          service->confirm_boot_image(service->user_ctx, ver, crc);
                code = ok ? YG_RES_OK : YG_RES_DENIED;
            }
            YgProtocol_WriteU16Le(rep, code);
            rep_len = 4U;
            break;
        }

        case YG_EXT_MSG_GET_STATE:
            rep_len = encode_feedback_44b(service, YG_RES_OK, req.sequence, rep);
            break;

        case YG_EXT_MSG_CONTROL:
        {
            uint16_t code = YG_RES_BAD_LENGTH;
            if (req.payload_length == 16U)
            {
                uint8_t wire_mode = req.payload[0];
                float f0 = (float)(int32_t)YgProtocol_ReadU32Le(req.payload + 4U) * 0.001f;
                AxisCommand cmd;
                memset(&cmd, 0, sizeof(cmd));
                cmd.cmd_seq = ++s_cmd_seq;
                cmd.timestamp_ms = now_ms;
                cmd.op = CMD_OP_SET_TARGET;
                if (wire_mode == 1U)
                {
                    cmd.mode = CTRL_MODE_TORQUE;
                    cmd.payload.torque.torque_nm = f0;
                    code = YG_RES_OK;
                }
                else if (wire_mode == 2U)
                {
                    cmd.mode = CTRL_MODE_SPEED;
                    cmd.payload.speed.speed_rad_s = f0;
                    code = YG_RES_OK;
                }
                else if (wire_mode == 3U)
                {
                    cmd.mode = CTRL_MODE_POSITION_OTG;
                    cmd.payload.position.pos_rad = f0;
                    code = YG_RES_OK;
                }
                else if (wire_mode == 4U)
                {
                    /* MIT 阻抗模式：pos(i32*1e-3), vel(i16*1e-2), kp(u16*1e-2), kd(u16*1e-3), tff(i16*1e-3) */
                    cmd.mode = CTRL_MODE_MIT_IMPEDANCE;
                    cmd.payload.mit.pos_rad = f0;
                    cmd.payload.mit.vel_rad_s =
                        (float)(int16_t)YgProtocol_ReadU16Le(req.payload + 8U) * 0.01f;
                    cmd.payload.mit.kp = (float)YgProtocol_ReadU16Le(req.payload + 10U) * 0.01f;
                    cmd.payload.mit.kd = (float)YgProtocol_ReadU16Le(req.payload + 12U) * 0.001f;
                    cmd.payload.mit.torque_ff_nm =
                        (float)(int16_t)YgProtocol_ReadU16Le(req.payload + 14U) * 0.001f;
                    code = YG_RES_OK;
                }
                else
                {
                    code = YG_RES_UNSUPPORTED;
                }
                if (code == YG_RES_OK && !service->post_command(service->user_ctx, 0U, &cmd))
                {
                    code = YG_RES_BUSY;
                }
            }
            rep_len = encode_feedback_44b(service, code, req.sequence, rep);
            break;
        }

        case YG_EXT_MSG_START:
            YgProtocol_WriteU16Le(rep, YG_RES_OK);
            break;

        case YG_EXT_MSG_STOP:
        case YG_EXT_MSG_CLEAR_FAULT:
        {
            AxisCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.cmd_seq = ++s_cmd_seq;
            cmd.timestamp_ms = now_ms;
            cmd.op = (req.message_type == YG_EXT_MSG_STOP) ? CMD_OP_DISABLE : CMD_OP_CLEAR_FAULT;
            bool ok = service->post_command(service->user_ctx, 0U, &cmd);
            YgProtocol_WriteU16Le(rep, ok ? YG_RES_OK : YG_RES_BUSY);
            break;
        }

        case YG_EXT_MSG_READ_PARAM:
        {
            if (req.payload_length < 1U || req.payload_length > 4U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            uint16_t pid = resolve_param_id(req.payload, req.payload_length, false);
            ParamType ptype = PARAM_TYPE_U32;
            uint32_t raw = 0U;
            PlatformStatus st = service->read_param(service->user_ctx, 0U, pid, &ptype, &raw);
            YgProtocol_WriteU16Le(rep, status_to_yg_code(st));
            if (st == PLAT_OK)
            {
                YgProtocol_WriteU16Le(rep + 4U, pid);
                rep[6] = (uint8_t)ptype;
                YgProtocol_WriteU32Le(rep + 7U, raw);
                rep_len = 11U;
            }
            break;
        }

        case YG_EXT_MSG_WRITE_PARAM:
        {
            if (req.payload_length != 6U && req.payload_length != 7U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            uint16_t pid = resolve_param_id(req.payload, req.payload_length, true);
            bool wide = (req.payload_length == 7U);
            ParamType ptype = (ParamType)req.payload[wide ? 2U : 1U];
            uint32_t raw = YgProtocol_ReadU32Le(req.payload + (wide ? 3U : 2U));
            PlatformStatus st = service->write_param(service->user_ctx, 0U, pid, ptype, raw);
            YgProtocol_WriteU16Le(rep, status_to_yg_code(st));
            break;
        }

        case YG_EXT_MSG_SAVE_PARAM:
            YgProtocol_WriteU16Le(
                rep, status_to_yg_code(service->save_user_params(service->user_ctx, 0U)));
            break;

        case YG_EXT_MSG_RESTORE_DEF:
            YgProtocol_WriteU16Le(
                rep, status_to_yg_code(service->restore_defaults(service->user_ctx, 0U)));
            break;

        case YG_EXT_MSG_FREEZE_FRAME:
        {
            FaultFreezeFrame freeze;
            if (service->read_freeze_frame(service->user_ctx, 0U, &freeze))
            {
                CanFrame raw_tx;
                memset(&raw_tx, 0, sizeof(raw_tx));
                yg_protocol_can_id_fields_t idf_ff = {3U, s_node_id, req.source_node};
                (void)yg_protocol_can_id_encode(&idf_ff, &raw_tx.id);
                raw_tx.dlc = 64U;
                raw_tx.flags = CAN_FRAME_FLAG_EXT_ID | CAN_FRAME_FLAG_FDF | CAN_FRAME_FLAG_BRS;
                memcpy(raw_tx.data, &freeze, sizeof(freeze));
                (void)link->push_tx(link->bus_index, &raw_tx);
                continue;
            }
            YgProtocol_WriteU16Le(rep, YG_RES_FAILED);
            break;
        }

        case YG_EXT_MSG_DIAGNOSTICS:
        {
            if (req.payload_length > 1U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            if (service->read_diagnostics == NULL)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
                break;
            }
            uint8_t op = req.payload_length == 1U ? req.payload[0] : 0U;
            bool reset_peaks = (op == 1U);
            AxisDiagnostics d;
            service->read_diagnostics(service->user_ctx, 0U, reset_peaks, &d);
            if (op == 2U)
            {
                /* 双编高精度计量快照（32 B）：供减速机背隙与双编实时角差测量 */
                uint32_t fbits[5];
                memcpy(&fbits[0], &d.rotor_pos_rad, sizeof(uint32_t));
                memcpy(&fbits[1], &d.joint_pos_rad, sizeof(uint32_t));
                memcpy(&fbits[2], &d.output_abs_rad, sizeof(uint32_t));
                memcpy(&fbits[3], &d.dual_diff_rad, sizeof(uint32_t));
                memcpy(&fbits[4], &d.iq_a, sizeof(uint32_t));
                YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
                YgProtocol_WriteU16Le(rep + 2U, d.sensor_health);
                YgProtocol_WriteU32Le(rep + 4U, fbits[0]);
                YgProtocol_WriteU32Le(rep + 8U, fbits[1]);
                YgProtocol_WriteU32Le(rep + 12U, fbits[2]);
                YgProtocol_WriteU32Le(rep + 16U, fbits[3]);
                YgProtocol_WriteU32Le(rep + 20U, fbits[4]);
                YgProtocol_WriteU16Le(rep + 24U, d.hall_sin_raw);
                YgProtocol_WriteU16Le(rep + 26U, d.hall_cos_raw);
                YgProtocol_WriteU16Le(rep + 28U, d.rotor_mech_q15);
                YgProtocol_WriteU16Le(rep + 30U, (uint16_t)d.output_valid);
                rep_len = 32U;
                break;
            }
            YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
            YgProtocol_WriteU16Le(rep + 2U, d.cycles_per_us);
            YgProtocol_WriteU16Le(rep + 4U, d.fast_last_cycles);
            YgProtocol_WriteU16Le(rep + 6U, d.fast_avg_cycles);
            YgProtocol_WriteU16Le(rep + 8U, d.fast_max_cycles);
            YgProtocol_WriteU16Le(rep + 10U, d.outer_last_cycles);
            YgProtocol_WriteU16Le(rep + 12U, d.outer_avg_cycles);
            YgProtocol_WriteU16Le(rep + 14U, d.outer_max_cycles);
            YgProtocol_WriteU32Le(rep + 16U, d.fast_tick_count);
            YgProtocol_WriteU16Le(rep + 20U, d.outer_overrun_count);
            YgProtocol_WriteU16Le(rep + 22U, d.hw_check.pass_mask);
            YgProtocol_WriteU16Le(rep + 24U, d.hw_check.rotor_valid_permille);
            YgProtocol_WriteU16Le(rep + 26U, d.hw_check.rotor_span_q15);
            YgProtocol_WriteU16Le(rep + 28U, d.hw_check.vbus_10mv);
            YgProtocol_WriteU16Le(rep + 30U, d.hw_check.noise_peak_ma);
            YgProtocol_WriteU16Le(rep + 32U, (uint16_t)d.hw_check.phase_resp_ma[0]);
            YgProtocol_WriteU16Le(rep + 34U, (uint16_t)d.hw_check.phase_resp_ma[1]);
            YgProtocol_WriteU16Le(rep + 36U, (uint16_t)d.hw_check.phase_resp_ma[2]);
            YgProtocol_WriteU16Le(rep + 38U, d.hw_check.kcl_err_ma);
            rep[40] = d.hw_check.completed;
            rep[41] = d.hw_check.passed;
            YgProtocol_WriteU16Le(rep + 42U, d.fast_sensor_cycles);
            rep_len = 44U;
            break;
        }

        case YG_EXT_MSG_SCOPE:
        {
            if (service->scope_arm == NULL || service->scope_read == NULL)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
                break;
            }
            if (req.payload_length < 1U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            uint8_t op = req.payload[0];
            AxisScopeStatus sst;
            memset(&sst, 0, sizeof(sst));
            if (op == 0U || op == 1U || op == 3U)
            {
                PlatformStatus st = PLAT_OK;
                if (op == 1U)
                {
                    if (req.payload_length != 8U)
                    {
                        YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                        break;
                    }
                    st = service->scope_arm(service->user_ctx,
                                            0U,
                                            req.payload[1],
                                            YgProtocol_ReadU16Le(req.payload + 2U),
                                            YgProtocol_ReadU16Le(req.payload + 4U),
                                            (int16_t)YgProtocol_ReadU16Le(req.payload + 6U),
                                            &sst);
                }
                else if (op == 3U)
                {
                    st = service->scope_arm(service->user_ctx, 0U, 0U, 1U, 0U, 0, &sst);
                }
                else
                {
                    st = service->scope_read(service->user_ctx, 0U, 0U, 0U, NULL, NULL, &sst);
                }
                YgProtocol_WriteU16Le(rep + 0U, status_to_yg_code(st));
                rep[2] = sst.state;
                rep[3] = sst.trigger_mode;
                YgProtocol_WriteU16Le(rep + 4U, sst.decim);
                YgProtocol_WriteU16Le(rep + 6U, sst.captured_count);
                YgProtocol_WriteU16Le(rep + 8U, sst.capacity);
                YgProtocol_WriteU16Le(rep + 10U, sst.sample_rate_hz);
                rep_len = 12U;
            }
            else if (op == 2U && req.payload_length == 4U)
            {
                uint16_t start_idx = YgProtocol_ReadU16Le(req.payload + 1U);
                uint8_t max_cnt = req.payload[3];
                if (max_cnt > 2U)
                {
                    max_cnt = 2U;
                }
                ScopeSample samples[2];
                uint8_t got = 0U;
                PlatformStatus st = service->scope_read(
                    service->user_ctx, 0U, start_idx, max_cnt, samples, &got, &sst);
                YgProtocol_WriteU16Le(rep + 0U, status_to_yg_code(st));
                YgProtocol_WriteU16Le(rep + 2U, start_idx);
                rep[4] = got;
                rep[5] = sst.state;
                for (uint8_t i = 0U; i < got; ++i)
                {
                    uint8_t *dst = rep + 6U + (size_t)i * 16U;
                    YgProtocol_WriteU16Le(dst + 0U, (uint16_t)samples[i].iq_ref_ma);
                    YgProtocol_WriteU16Le(dst + 2U, (uint16_t)samples[i].iq_meas_ma);
                    YgProtocol_WriteU16Le(dst + 4U, (uint16_t)samples[i].id_meas_ma);
                    YgProtocol_WriteU16Le(dst + 6U, (uint16_t)samples[i].iq_cog_ma);
                    YgProtocol_WriteU16Le(dst + 8U, (uint16_t)samples[i].vel_mrads);
                    YgProtocol_WriteU16Le(dst + 10U, (uint16_t)samples[i].pos_mrad);
                    YgProtocol_WriteU16Le(dst + 12U, (uint16_t)samples[i].trq_mnm);
                    YgProtocol_WriteU16Le(dst + 14U, (uint16_t)samples[i].dist_mnm);
                }
                rep_len = 6U + (uint32_t)got * 16U;
            }
            else
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
            }
            break;
        }

        case YG_EXT_MSG_CALIBRATION:
        {
            if (req.payload_length != 2U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            uint8_t op = req.payload[0];
            uint8_t kind = req.payload[1];
            AxisCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.cmd_seq = ++s_cmd_seq;
            cmd.timestamp_ms = now_ms;
            if (op == 1U)
            {
                cmd.op = CMD_OP_START_COMMISSIONING;
                cmd.payload.commissioning.task_id = kind;
                (void)service->post_command(service->user_ctx, 0U, &cmd);
            }
            else if (op == 2U)
            {
                cmd.op = CMD_OP_CANCEL_COMMISSIONING;
                (void)service->post_command(service->user_ctx, 0U, &cmd);
            }
            AxisTelemetry tel;
            service->read_telemetry(service->user_ctx, 0U, &tel);
            YgProtocol_WriteU16Le(rep, YG_RES_OK);
            rep[4] = tel.commissioning_state;
            rep[5] = tel.commissioning_progress_pct;
            rep_len = 6U;
            break;
        }

        default:
            continue;
        }

        send_yg_reply(link, &req, rep, rep_len);
    }
}
