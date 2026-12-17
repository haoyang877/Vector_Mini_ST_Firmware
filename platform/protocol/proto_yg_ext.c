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

#ifndef CFG_ENABLE_LEGACY_HOST_COMPAT
#define CFG_ENABLE_LEGACY_HOST_COMPAT 0
#endif

#define YG_EXT_MSG_GET_INFO 0x0001U
#define YG_EXT_MSG_GET_CAPS 0x0002U
#define YG_EXT_MSG_GET_STATUS 0x0003U
#define YG_EXT_MSG_BOOT_ENTER 56U
#define YG_EXT_MSG_BOOT_CONFIRM 57U
#define YG_EXT_MSG_ENABLE 101U
#define YG_EXT_MSG_CLEAR_FAULT 107U
#define YG_EXT_MSG_GET_STATE 108U
#define YG_EXT_MSG_STOP 110U
#define YG_EXT_MSG_CONTROL 116U
#define YG_EXT_MSG_START 117U
#define YG_EXT_MSG_RENEW_MOTION 118U
#define YG_EXT_MSG_READ_PARAM 120U
#define YG_EXT_MSG_WRITE_PARAM 121U
#define YG_EXT_MSG_SAVE_PARAM 122U
#define YG_EXT_MSG_READ_SAVED_PARAM 123U
#define YG_EXT_MSG_MOTION_FEEDBACK 124U
#define YG_EXT_MSG_RESTORE_DEF 125U
#define YG_EXT_MSG_OUTPUT_FEEDBACK 126U
#define YG_EXT_MSG_FREEZE_FRAME 128U
#define YG_EXT_MSG_DIAGNOSTICS 129U
#define YG_EXT_MSG_SCOPE 130U
#define YG_EXT_MSG_CALIBRATION 160U
#define YG_EXT_MSG_JOB_STATUS 161U
#define YG_EXT_MSG_JOB_CANCEL 162U
#define YG_EXT_MSG_CYCLIC_CONTROL 200U
#define YG_EXT_MSG_CYCLIC_SYNC 201U
#define YG_EXT_MSG_CYCLIC_POINT 202U
#define YG_EXT_MSG_CYCLIC_MIT_POINT 203U
#define YG_EXT_MSG_CYCLIC_MIT_FEEDBACK 204U

#define YG_FEATURE_CYCLIC_POSITION (1UL << 29U)
#define YG_FEATURE_CYCLIC_MIT (1UL << 30U)
#define YG_FEATURE_CYCLIC_MIT_TERMINAL (1UL << 31U)

#define YG_MASTER_NODE_ID 2U
#define YG_V5_STATE_SELECTOR 0x80U

#define YG_RES_OK 0U
#define YG_RES_ACCEPTED 1U
#define YG_RES_UNSUPPORTED 2U
#define YG_RES_BAD_LENGTH 3U
#define YG_RES_BAD_FIELD 4U
#define YG_RES_DENIED 5U
#define YG_RES_BUSY 6U
#define YG_RES_FORBIDDEN 7U
#define YG_RES_FAILED 8U
#define YG_RES_OUT_OF_RANGE 11U
#define YG_RES_FAULT 17U

static uint8_t s_node_id = 1U;
static uint32_t s_cmd_seq = 0U;

/* 非阻塞软件 TX 队列：适配 AT32 CAN1 单 PTB 硬件槽位，确保 116+124 等背靠背双帧零丢包 */
#define YG_TX_QUEUE_CAP 4U
static CanFrame s_tx_q[YG_TX_QUEUE_CAP];
static uint8_t s_tx_head = 0U;
static uint8_t s_tx_tail = 0U;
static uint8_t s_tx_count = 0U;

static void tx_queue_flush(const ProtocolBusLink *link)
{
    while (s_tx_count > 0U && link->push_tx(link->bus_index, &s_tx_q[s_tx_tail]))
    {
        s_tx_tail = (uint8_t)((s_tx_tail + 1U) % YG_TX_QUEUE_CAP);
        s_tx_count--;
    }
}

static void tx_queue_enqueue(const ProtocolBusLink *link, const CanFrame *tx)
{
    tx_queue_flush(link);
    if (s_tx_count == 0U && link->push_tx(link->bus_index, tx))
    {
        return;
    }
    if (s_tx_count < YG_TX_QUEUE_CAP)
    {
        s_tx_q[s_tx_head] = *tx;
        s_tx_head = (uint8_t)((s_tx_head + 1U) % YG_TX_QUEUE_CAP);
        s_tx_count++;
    }
}

#if CFG_ENABLE_LEGACY_HOST_COMPAT
/* 现役 5 号机主控会话状态（去重/防重放/运动租约/标定票据），纯 Service 域串行访问 */
static uint16_t s_legacy_fb_seq = 0U;
static bool s_legacy_has_target = false;
static uint16_t s_legacy_last_seq = 0U;
static uint32_t s_legacy_last_epoch = 0U;
static uint8_t s_legacy_last_mode = 0U;
static bool s_legacy_last_motor_spd = false;
static int32_t s_legacy_last_pos = 0;
static int32_t s_legacy_last_spd = 0;
static int32_t s_legacy_last_iq = 0;
static int32_t s_legacy_last_vq = 0;
static bool s_legacy_pos_unlimited = false;
static uint32_t s_legacy_renew_ctr = 0U;
static uint32_t s_legacy_job_ticket = 0U;
static uint16_t s_legacy_job_kind = 0U;
static uint16_t s_legacy_job_seq = 0U;
static uint32_t s_legacy_job_comm_epoch = 0U;
#endif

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
#if CFG_ENABLE_LEGACY_HOST_COMPAT
    /* 严格对齐 5 号机现役协议故障位表（<= 0x3FFFFU，匹配 feedback_metadata_v1） */
    if ((f & FAULT_BIT_MOSFET_OVERTEMP) != 0U)
    {
        w |= (1UL << 4U);
    }
    if ((f & FAULT_BIT_INVALID_PARAM) != 0U)
    {
        w |= (1UL << 9U) | (1UL << 10U);
    }
    if ((f & FAULT_BIT_CALIBRATION_FAIL) != 0U)
    {
        w |= (1UL << 14U);
    }
    if ((f & (FAULT_BIT_MOTOR_OVERTEMP | FAULT_BIT_THERMAL_I2T)) != 0U)
    {
        w |= (1UL << 16U);
    }
    if (f != 0U && w == 0U)
    {
        w |= (1UL << 12U);
    }
#else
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
#endif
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
    case CTRL_MODE_CURRENT_IQ:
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

static void send_yg_frame_prio(const ProtocolBusLink *link,
                               uint8_t priority,
                               uint8_t flags,
                               uint8_t dst_node,
                               uint16_t msg_type,
                               uint16_t seq,
                               const uint8_t *payload,
                               uint32_t payload_len)
{
    yg_protocol_can_id_fields_t idf = {
        .priority = priority,
        .source_node = s_node_id,
        .destination_node = dst_node,
    };
    uint32_t can_id = 0U;
    if (yg_protocol_can_id_encode(&idf, &can_id) != YG_PROTOCOL_OK)
    {
        return;
    }
    yg_protocol_frame_view_t msg = {
        .version = YG_PROTOCOL_VERSION,
        .flags = flags,
        .source_node = s_node_id,
        .destination_node = dst_node,
        .message_type = msg_type,
        .sequence = seq,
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
    tx_queue_enqueue(link, &tx);
}

static void send_yg_frame(const ProtocolBusLink *link,
                          uint8_t flags,
                          uint8_t dst_node,
                          uint16_t msg_type,
                          uint16_t seq,
                          const uint8_t *payload,
                          uint32_t payload_len)
{
    send_yg_frame_prio(link, 3U, flags, dst_node, msg_type, seq, payload, payload_len);
}

static void send_yg_reply(const ProtocolBusLink *link,
                          const yg_protocol_frame_view_t *req,
                          const uint8_t *payload,
                          uint32_t payload_len)
{
    send_yg_frame(link,
                  YG_PROTOCOL_FLAGS_RESPONSE,
                  req->source_node,
                  req->message_type,
                  req->sequence,
                  payload,
                  payload_len);
}

#if CFG_ENABLE_LEGACY_HOST_COMPAT
static float read_param_f32_or(const DriveService *svc, uint16_t pid, bool saved, float fallback)
{
    ParamType pt = PARAM_TYPE_F32;
    uint32_t raw = 0U;
    PlatformStatus st = saved
                            ? (svc->read_saved_param != NULL
                                   ? svc->read_saved_param(svc->user_ctx, 0U, pid, &pt, &raw)
                                   : PLAT_ERR_UNSUPPORTED)
                            : svc->read_param(svc->user_ctx, 0U, pid, &pt, &raw);
    if (st != PLAT_OK || pt != PARAM_TYPE_F32)
    {
        return fallback;
    }
    float v = fallback;
    memcpy(&v, &raw, 4U);
    return isfinite(v) ? v : fallback;
}

static uint32_t read_param_u32_or(const DriveService *svc, uint16_t pid, bool saved, uint32_t fallback)
{
    ParamType pt = PARAM_TYPE_U32;
    uint32_t raw = 0U;
    PlatformStatus st = saved
                            ? (svc->read_saved_param != NULL
                                   ? svc->read_saved_param(svc->user_ctx, 0U, pid, &pt, &raw)
                                   : PLAT_ERR_UNSUPPORTED)
                            : svc->read_param(svc->user_ctx, 0U, pid, &pt, &raw);
    return (st == PLAT_OK && pt == PARAM_TYPE_U32) ? raw : fallback;
}

static uint32_t encode_feedback_45b(
    const DriveService *svc, uint16_t code, uint16_t corr_seq, uint8_t selector, uint8_t out[45])
{
    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);
    memset(out, 0, 45U);

    uint16_t valid = 0U;
    bool motor_axis = (selector & PROTOCOL_MOTOR_AXIS_SELECTOR) != 0U;
    float pos = NAN;
    float ref_pos = NAN;
    float vel = NAN;
    float ref_vel = NAN;

    if (motor_axis)
    {
        pos = tel.rotor_pos_rad;
        vel = tel.rotor_vel_rad_s;
        float mscale = (float)(tel.output_direction == -1 ? -1 : 1) *
                       (tel.gear_ratio >= 1.0f ? tel.gear_ratio : 1.0f);
        if (isfinite(tel.ref_pos_rad) && isfinite(tel.joint_pos_rad))
        {
            ref_pos = tel.rotor_pos_rad + (tel.ref_pos_rad - tel.joint_pos_rad) * mscale;
        }
        if (isfinite(tel.ref_vel_rad_s))
        {
            ref_vel = tel.ref_vel_rad_s * mscale;
        }
    }
    else
    {
        bool out_ok = (tel.gear_ratio <= 1.0f) || ((tel.output_flags & (1U << 1U)) != 0U);
        if (out_ok)
        {
            pos = tel.joint_pos_rad;
            ref_pos = tel.ref_pos_rad;
            vel = tel.joint_vel_rad_s;
            ref_vel = tel.ref_vel_rad_s;
        }
    }

    YgProtocol_WriteU16Le(out + 0U, code);
    YgProtocol_WriteU16Le(out + 2U, corr_seq);
    YgProtocol_WriteU32Le(out + 4U, map_5d_faults_to_wire(tel.fault_bits));

    YgProtocol_WriteU32Le(
        out + 8U, (uint32_t)scale_clamp(ref_pos, 1000.0f, INT32_MAX, 1U << 0U, &valid));
    YgProtocol_WriteU32Le(
        out + 12U, (uint32_t)scale_clamp(pos, 1000.0f, INT32_MAX, 1U << 1U, &valid));
    YgProtocol_WriteU32Le(
        out + 16U, (uint32_t)scale_clamp(ref_vel, 1000.0f, INT32_MAX, 1U << 2U, &valid));
    YgProtocol_WriteU32Le(
        out + 20U, (uint32_t)scale_clamp(vel, 1000.0f, INT32_MAX, 1U << 3U, &valid));

    YgProtocol_WriteU16Le(
        out + 26U, (uint16_t)scale_clamp(tel.vbus_v, 100.0f, INT16_MAX, 1U << 4U, &valid));
    YgProtocol_WriteU16Le(
        out + 28U, (uint16_t)scale_clamp(tel.ibus_a, 1000.0f, INT16_MAX, 1U << 5U, &valid));
    YgProtocol_WriteU16Le(
        out + 30U, (uint16_t)scale_clamp(tel.iq_ref_a, 1000.0f, INT16_MAX, 1U << 6U, &valid));
    YgProtocol_WriteU16Le(
        out + 32U, (uint16_t)scale_clamp(tel.iq_a, 1000.0f, INT16_MAX, 1U << 7U, &valid));
    YgProtocol_WriteU16Le(
        out + 34U, (uint16_t)scale_clamp(tel.mosfet_temp_c, 100.0f, INT16_MAX, 1U << 8U, &valid));
    YgProtocol_WriteU16Le(
        out + 36U,
        (uint16_t)scale_clamp(
            tel.motor_temp_valid ? tel.motor_temp_c : NAN, 100.0f, INT16_MAX, 1U << 9U, &valid));
    YgProtocol_WriteU16Le(
        out + 38U, (uint16_t)scale_clamp(tel.vq_v, 1000.0f, INT16_MAX, 1U << 10U, &valid));
    YgProtocol_WriteU16Le(
        out + 40U, (uint16_t)scale_clamp(tel.vd_v, 1000.0f, INT16_MAX, 1U << 11U, &valid));

    YgProtocol_WriteU16Le(out + 24U, valid);
    out[42] = s_node_id;
    out[43] = tel.fault_bits != 0U ? 8U : map_state_to_wire(tel.state);
    out[44] = map_mode_to_wire(tel.active_mode);
    return 45U;
}

static uint16_t handle_legacy_control_20b(const DriveService *svc,
                                          const yg_protocol_frame_view_t *req,
                                          uint32_t now_ms)
{
    if (req->source_node != YG_MASTER_NODE_ID)
    {
        return YG_RES_FORBIDDEN;
    }
    const uint8_t *p = req->payload;
    uint8_t mode = p[0];
    bool motor_axis_spd = (p[1] == PROTOCOL_MOTOR_AXIS_SELECTOR);
    int32_t pos_mrad = (int32_t)YgProtocol_ReadU32Le(p + 4U);
    int32_t spd_mrads = (int32_t)YgProtocol_ReadU32Le(p + 8U);
    int32_t iq_ma = (int32_t)YgProtocol_ReadU32Le(p + 12U);
    int32_t vq_mv = (int32_t)YgProtocol_ReadU32Le(p + 16U);

    if (mode < 1U || mode > 10U || mode == 7U || mode == 8U ||
        (p[1] != 0U && !(mode == 2U && motor_axis_spd)) || p[2] != 0U || p[3] != 0U ||
        (mode != 3U && mode != 4U && pos_mrad != 0) ||
        (mode != 2U && mode != 4U && spd_mrads != 0) ||
        (mode != 1U && mode != 4U && iq_ma != 0) || (mode != 6U && vq_mv != 0))
    {
        return YG_RES_BAD_FIELD;
    }
    if (mode != 1U && mode != 2U && mode != 3U)
    {
        return YG_RES_UNSUPPORTED;
    }

    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);

    if (s_legacy_has_target)
    {
        uint16_t delta = (uint16_t)(req->sequence - s_legacy_last_seq);
        if (delta == 0U)
        {
            if (mode == s_legacy_last_mode && motor_axis_spd == s_legacy_last_motor_spd &&
                pos_mrad == s_legacy_last_pos && spd_mrads == s_legacy_last_spd &&
                iq_ma == s_legacy_last_iq && vq_mv == s_legacy_last_vq)
            {
                return (s_legacy_last_epoch == tel.session_epoch && tel.state == AXIS_STATE_RUN &&
                        tel.fault_bits == 0U)
                           ? YG_RES_OK
                           : YG_RES_DENIED;
            }
            return YG_RES_BAD_FIELD;
        }
        if (delta > 32767U)
        {
            return YG_RES_DENIED;
        }
    }

    if (tel.fault_bits != 0U || tel.state == AXIS_STATE_FAULT)
    {
        return YG_RES_FAULT;
    }
    if (tel.state != AXIS_STATE_RUN || map_mode_to_wire(tel.active_mode) != mode)
    {
        return YG_RES_DENIED;
    }

    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_seq = ++s_cmd_seq;
    cmd.timestamp_ms = now_ms;
    cmd.op = CMD_OP_SET_TARGET;

    if (mode == 1U)
    {
        float iq_a = (float)iq_ma / 1000.0f;
        float i_lim = read_param_f32_or(svc, 0x0501U, false, 7.0f);
        if (fabsf(iq_a) > i_lim + 1e-4f)
        {
            return YG_RES_OUT_OF_RANGE;
        }
        cmd.mode = CTRL_MODE_CURRENT_IQ;
        cmd.payload.current.iq_a = iq_a;
    }
    else if (mode == 2U)
    {
        float gear = tel.gear_ratio >= 1.0f ? tel.gear_ratio : 1.0f;
        float dir = (float)(tel.output_direction == -1 ? -1 : 1);
        float spd_out = 0.0f;
        if (motor_axis_spd)
        {
            spd_out = ((float)spd_mrads / 1000.0f) * dir / gear;
        }
        else
        {
            if (gear > 1.0f && (tel.output_flags & (1U << 1U)) == 0U)
            {
                return YG_RES_DENIED;
            }
            spd_out = (float)spd_mrads / 1000.0f;
        }
        float max_spd = read_param_f32_or(svc, 0x040BU, false, 31.42f);
        if (fabsf(spd_out) > max_spd + 1e-4f)
        {
            return YG_RES_OUT_OF_RANGE;
        }
        cmd.mode = CTRL_MODE_SPEED;
        cmd.payload.speed.speed_rad_s = spd_out;
    }
    else
    {
        float gear = tel.gear_ratio >= 1.0f ? tel.gear_ratio : 1.0f;
        if (gear > 1.0f && (tel.output_flags & (1U << 1U)) == 0U)
        {
            return YG_RES_DENIED;
        }
        float pos_out = (float)pos_mrad * 0.001f;
        if (!s_legacy_pos_unlimited && read_param_u32_or(svc, 0x0303U, false, 0U) != 0U)
        {
            float pmin = read_param_f32_or(svc, 0x0304U, false, -1000.0f);
            float pmax = read_param_f32_or(svc, 0x0305U, false, 1000.0f);
            if (pos_out < pmin - 1e-4f || pos_out > pmax + 1e-4f)
            {
                return YG_RES_OUT_OF_RANGE;
            }
        }
        cmd.mode = CTRL_MODE_POSITION_OTG;
        cmd.payload.position.pos_rad = pos_out;
        cmd.payload.position.unlimited = s_legacy_pos_unlimited;
    }

    if (!svc->post_command(svc->user_ctx, 0U, &cmd))
    {
        return YG_RES_BUSY;
    }
    s_legacy_has_target = true;
    s_legacy_last_seq = req->sequence;
    s_legacy_last_epoch = tel.session_epoch;
    s_legacy_last_mode = mode;
    s_legacy_last_motor_spd = motor_axis_spd;
    s_legacy_last_pos = pos_mrad;
    s_legacy_last_spd = spd_mrads;
    s_legacy_last_iq = iq_ma;
    s_legacy_last_vq = vq_mv;
    return YG_RES_OK;
}

static uint32_t pack_can_bitrate_0x71(uint32_t nom_bps, uint32_t data_bps)
{
    return ((nom_bps / 1000U) << 16U) | ((data_bps / 1000U) & 0xFFFFU);
}

static bool unpack_can_bitrate_0x71(uint32_t packed, uint32_t *out_nom, uint32_t *out_data)
{
    static const uint16_t s_data_kbps[6] = {2000U, 500U, 1000U, 3000U, 4000U, 5000U};
    uint32_t nom_k = packed >> 16U;
    uint32_t dat_k = packed & 0xFFFFU;
    if (nom_k != 500U && nom_k != 1000U)
    {
        return false;
    }
    for (uint8_t i = 0U; i < 6U; ++i)
    {
        if (dat_k == s_data_kbps[i])
        {
            *out_nom = nom_k * 1000U;
            *out_data = dat_k * 1000U;
            return true;
        }
    }
    return false;
}

static int32_t round_i32_scale(float val, float scale)
{
    float s = val * scale;
    return (int32_t)(s >= 0.0f ? (s + 0.5f) : (s - 0.5f));
}

static bool write_f32_to_svc(const DriveService *svc, uint16_t pid, float val, PlatformStatus *st)
{
    uint32_t bits = 0U;
    memcpy(&bits, &val, 4U);
    *st = svc->write_param(svc->user_ctx, 0U, pid, PARAM_TYPE_F32, bits);
    return (*st == PLAT_OK);
}

/* 现役参数目录 v1 浮点标量统一映射表（单源驱动 120/121/123，彻底消除重复分支） */
typedef struct
{
    uint8_t lid;
    uint8_t access; /* bit0=R, bit1=W_IDLE */
    uint8_t flags;  /* bit0=mult_gear, bit1=div_spd_norm, bit2=allow_zero */
    uint8_t exp10;  /* 3=1e3, 6=1e6, 9=1e9 */
    uint16_t pid;
} LegacyFloatMap;

static const LegacyFloatMap s_legacy_fmap[] = {
    {1U, 3U, 1U, 3U, 0x040BU},    /* max_speed (motor mrad/s) */
    {2U, 3U, 0U, 3U, 0x0501U},    /* current_limit_a (mA) */
    {6U, 1U, 0U, 9U, 0x0205U},    /* flux (nWb) */
    {7U, 1U, 0U, 6U, 0x0202U},    /* Rs (uOhm) */
    {8U, 1U, 0U, 9U, 0x0203U},    /* Ld (nH) */
    {9U, 1U, 0U, 9U, 0x0204U},    /* Lq (nH) */
    {11U, 3U, 4U, 3U, 0x0402U},   /* id_kp */
    {12U, 3U, 4U, 3U, 0x0403U},   /* id_ki */
    {13U, 3U, 4U, 3U, 0x0404U},   /* iq_kp */
    {14U, 3U, 4U, 3U, 0x0405U},   /* iq_ki */
    {16U, 3U, 6U, 6U, 0x0406U},   /* speed_kp (norm) */
    {17U, 3U, 6U, 6U, 0x0407U},   /* speed_ki (norm) */
    {19U, 3U, 1U, 3U, 0x040CU},   /* speed_accel */
    {20U, 3U, 1U, 3U, 0x040CU},   /* speed_decel */
    {21U, 3U, 4U, 6U, 0x0409U},   /* pos_kp */
    {22U, 3U, 4U, 6U, 0x040AU},   /* pos_kd */
    {23U, 3U, 1U, 3U, 0x040BU},   /* pos_max_speed */
    {24U, 3U, 1U, 3U, 0x040CU},   /* pos_accel */
    {25U, 3U, 1U, 3U, 0x040CU},   /* pos_decel */
    {0x60U, 3U, 0U, 3U, 0x0502U}, /* rated_current_a */
    {0x61U, 3U, 0U, 3U, 0x0503U}, /* peak_current_a */
    {0x62U, 3U, 0U, 3U, 0x0504U}, /* thermal_tau_s */
};

static uint32_t handle_legacy_param_cmd(const DriveService *svc,
                                        const yg_protocol_frame_view_t *req,
                                        uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE])
{
    if (req->source_node != YG_MASTER_NODE_ID)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
        return 4U;
    }
    bool is_write = (req->message_type == YG_EXT_MSG_WRITE_PARAM);
    bool is_read = (req->message_type == YG_EXT_MSG_READ_PARAM ||
                    req->message_type == YG_EXT_MSG_READ_SAVED_PARAM);
    bool is_saved_read = (req->message_type == YG_EXT_MSG_READ_SAVED_PARAM);
    if (req->payload_length != (is_write ? 12U : 4U))
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
        return 4U;
    }
    const uint8_t *d = req->payload;
    if ((is_write && ((d[1] != 1U && d[1] != 2U) || d[2] != 4U || d[3] != 0U)) ||
        (is_read && (d[1] != 0U || d[2] != 0U || d[3] != 0U)))
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
        YgProtocol_WriteU16Le(rep + 2U, 6U);
        return 4U;
    }

    uint32_t ram_rev = 1U;
    uint32_t saved_rev = 0U;
    uint8_t pflags = 0U;
    if (svc->read_param_status != NULL)
    {
        svc->read_param_status(svc->user_ctx, 0U, &ram_rev, &saved_rev, &pflags);
    }

    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);
    bool idle_off = (tel.state == AXIS_STATE_OFF && tel.pwm_actually_off != 0U && tel.fault_bits == 0U);

    if (req->message_type == YG_EXT_MSG_SAVE_PARAM || req->message_type == YG_EXT_MSG_RESTORE_DEF)
    {
        uint32_t exp_rev = YgProtocol_ReadU32Le(d);
        if (!idle_off || exp_rev != ram_rev)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
            YgProtocol_WriteU16Le(rep + 2U, !idle_off ? 5U : 6U);
            return 4U;
        }
        PlatformStatus st = (req->message_type == YG_EXT_MSG_SAVE_PARAM)
                                ? ((saved_rev != ram_rev)
                                       ? svc->save_user_params(svc->user_ctx, 0U)
                                       : PLAT_OK)
                                : svc->restore_defaults(svc->user_ctx, 0U);
        if (st != PLAT_OK)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_FAILED);
            YgProtocol_WriteU16Le(rep + 2U, 7U);
            return 4U;
        }
        if (svc->read_param_status != NULL)
        {
            svc->read_param_status(svc->user_ctx, 0U, &ram_rev, &saved_rev, &pflags);
        }
        memset(rep, 0, 20U);
        rep[7] = pflags;
        YgProtocol_WriteU32Le(rep + 12U, ram_rev);
        YgProtocol_WriteU32Le(rep + 16U, saved_rev);
        return 20U;
    }

    uint8_t lid = d[0];
    float gear = read_param_f32_or(svc, 0x0602U, is_saved_read, 1.0f);
    if (gear < 1.0f)
    {
        gear = 1.0f;
    }
    uint32_t pp = read_param_u32_or(svc, 0x0201U, is_saved_read, 7U);
    float flux = read_param_f32_or(svc, 0x0205U, is_saved_read, 0.01f);
    float i_lim = read_param_f32_or(svc, 0x0501U, is_saved_read, 7.0f);
    float spd_norm_den = (1.5f * (float)pp * flux) * gear * gear * (i_lim > 0.1f ? i_lim : 1.0f);
    if (spd_norm_den < 1e-6f)
    {
        spd_norm_den = 1.0f;
    }

    uint8_t vtype = 1U;
    uint8_t access = 1U;
    uint32_t out_val = 0U;
    uint16_t err_code = YG_RES_OK;
    uint16_t err_detail = 0U;

    /* 查统一浮点映射表 */
    const LegacyFloatMap *fm = NULL;
    for (size_t i = 0U; i < sizeof(s_legacy_fmap) / sizeof(s_legacy_fmap[0]); ++i)
    {
        if (s_legacy_fmap[i].lid == lid)
        {
            fm = &s_legacy_fmap[i];
            break;
        }
    }

    if (is_write)
    {
        uint8_t req_vtype = d[1];
        uint32_t exp_rev = YgProtocol_ReadU32Le(d + 4U);
        uint32_t raw_val = YgProtocol_ReadU32Le(d + 8U);
        int32_t sval = (int32_t)raw_val;
        if (!idle_off)
        {
            err_code = YG_RES_DENIED;
            err_detail = 5U;
        }
        else if (exp_rev != ram_rev)
        {
            err_code = YG_RES_DENIED;
            err_detail = 6U;
        }
        else if (fm != NULL)
        {
            access = fm->access;
            if ((fm->access & 2U) == 0U)
            {
                err_code = YG_RES_DENIED;
                err_detail = 2U;
            }
            else if (req_vtype != 1U)
            {
                err_code = YG_RES_BAD_FIELD;
                err_detail = 3U;
            }
            else
            {
                float scale = (fm->exp10 == 3U) ? 1e3f : ((fm->exp10 == 6U) ? 1e6f : 1e9f);
                float unit_k = ((fm->flags & 1U) != 0U)
                                   ? gear
                                   : (((fm->flags & 2U) != 0U) ? (1.0f / spd_norm_den) : 1.0f);
                bool sign_ok = ((fm->flags & 4U) != 0U) ? (sval >= 0) : (sval > 0);
                PlatformStatus st = PLAT_OK;
                float phys = ((float)sval / scale) / unit_k;
                if (!sign_ok || !write_f32_to_svc(svc, fm->pid, phys, &st))
                {
                    err_code = YG_RES_OUT_OF_RANGE;
                    err_detail = 4U;
                }
                else
                {
                    out_val = (uint32_t)round_i32_scale(
                        read_param_f32_or(svc, fm->pid, false, 0.0f) * unit_k, scale);
                }
            }
        }
        else if (lid == 0x71U)
        {
            vtype = 2U;
            access = 3U;
            uint32_t nom_bps = 0U;
            uint32_t dat_bps = 0U;
            if (req_vtype != 2U)
            {
                err_code = YG_RES_BAD_FIELD;
                err_detail = 3U;
            }
            else if (!unpack_can_bitrate_0x71(raw_val, &nom_bps, &dat_bps) ||
                     svc->write_param(svc->user_ctx, 0U, 0x0102U, PARAM_TYPE_U32, nom_bps) !=
                         PLAT_OK ||
                     svc->write_param(svc->user_ctx, 0U, 0x0103U, PARAM_TYPE_U32, dat_bps) !=
                         PLAT_OK)
            {
                err_code = YG_RES_OUT_OF_RANGE;
                err_detail = 4U;
            }
            else
            {
                out_val = raw_val;
            }
        }
        else if (lid == 0U || lid == 3U || lid == 4U || lid == 5U || lid == 10U || lid == 26U ||
                 (lid >= 0x40U && lid <= 0x43U) || lid == 0x70U)
        {
            err_code = YG_RES_DENIED;
            err_detail = 2U;
        }
        else
        {
            err_code = YG_RES_UNSUPPORTED;
            err_detail = 1U;
        }
    }
    else
    {
        if (is_saved_read && tel.state != AXIS_STATE_OFF && tel.state != AXIS_STATE_FAULT)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
            YgProtocol_WriteU16Le(rep + 2U, 5U);
            return 4U;
        }
        if (fm != NULL)
        {
            access = fm->access;
            float scale = (fm->exp10 == 3U) ? 1e3f : ((fm->exp10 == 6U) ? 1e6f : 1e9f);
            float unit_k = ((fm->flags & 1U) != 0U)
                               ? gear
                               : (((fm->flags & 2U) != 0U) ? (1.0f / spd_norm_den) : 1.0f);
            out_val = (uint32_t)round_i32_scale(
                read_param_f32_or(svc, fm->pid, is_saved_read, 0.0f) * unit_k, scale);
        }
        else
        {
            vtype = 2U;
            switch (lid)
            {
            case 0U:
                out_val = ram_rev;
                break;
            case 3U:
                out_val = read_param_u32_or(svc, 0x0101U, is_saved_read, s_node_id);
                break;
            case 4U:
                out_val = 1U;
                break;
            case 5U:
                out_val = pp;
                break;
            case 10U:
                vtype = 1U;
                out_val = (uint32_t)round_i32_scale(
                    0.5f * (read_param_f32_or(svc, 0x0203U, is_saved_read, 0.0f) +
                            read_param_f32_or(svc, 0x0204U, is_saved_read, 0.0f)),
                    1e9f);
                break;
            case 26U:
                vtype = 1U;
                out_val = 5U;
                break;
            case 0x40U:
                access = 5U;
                out_val = tel.elec_zero_q15;
                break;
            case 0x41U:
                access = 5U;
                out_val = tel.mech_zero_q15;
                break;
            case 0x42U:
                access = 5U;
                out_val = (tel.rotor_direction < 0) ? 1U : 0U;
                break;
            case 0x43U:
                access = 5U;
                out_val = tel.calib_ready;
                break;
            case 0x4DU:
                access = 3U;
                out_val = tel.calib_ready;
                break;
            case 0x70U:
                if (!idle_off && tel.state != AXIS_STATE_FAULT)
                {
                    err_code = YG_RES_DENIED;
                    err_detail = 5U;
                }
                else if (svc->read_coord_crc == NULL ||
                         !svc->read_coord_crc(svc->user_ctx, 0U, is_saved_read, &out_val))
                {
                    err_code = YG_RES_FAILED;
                    err_detail = 7U;
                }
                break;
            case 0x71U:
                access = 3U;
                out_val = pack_can_bitrate_0x71(
                    read_param_u32_or(svc, 0x0102U, is_saved_read, 1000000U),
                    read_param_u32_or(svc, 0x0103U, is_saved_read, 5000000U));
                break;
            default:
                err_code = YG_RES_UNSUPPORTED;
                err_detail = 1U;
                break;
            }
        }
    }

    if (err_code != YG_RES_OK)
    {
        YgProtocol_WriteU16Le(rep + 0U, err_code);
        YgProtocol_WriteU16Le(rep + 2U, err_detail);
        return 4U;
    }
    if (svc->read_param_status != NULL)
    {
        svc->read_param_status(svc->user_ctx, 0U, &ram_rev, &saved_rev, &pflags);
    }
    YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
    YgProtocol_WriteU16Le(rep + 2U, 0U);
    rep[4] = lid;
    rep[5] = vtype;
    rep[6] = access;
    rep[7] = pflags;
    YgProtocol_WriteU32Le(rep + 8U, out_val);
    YgProtocol_WriteU32Le(rep + 12U, ram_rev);
    YgProtocol_WriteU32Le(rep + 16U, saved_rev);
    return 20U;
}

static uint32_t handle_legacy_job_cmd(const DriveService *svc,
                                      const yg_protocol_frame_view_t *req,
                                      uint32_t now_ms,
                                      uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE])
{
    memset(rep, 0, 12U);
    if (req->source_node != YG_MASTER_NODE_ID)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
        return 12U;
    }
    if (req->payload_length != 4U)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
        YgProtocol_WriteU16Le(rep + 2U, 6U);
        return 12U;
    }

    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);

    if (req->message_type == YG_EXT_MSG_CALIBRATION)
    {
        uint16_t kind = YgProtocol_ReadU16Le(req->payload);
        if (kind == 0U || YgProtocol_ReadU16Le(req->payload + 2U) != 0U)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
            YgProtocol_WriteU16Le(rep + 2U, 6U);
            return 12U;
        }
        if (s_legacy_job_ticket != 0U)
        {
            uint16_t delta = (uint16_t)(req->sequence - s_legacy_job_seq);
            if (delta == 0U)
            {
                if (kind != s_legacy_job_kind)
                {
                    YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
                    YgProtocol_WriteU16Le(rep + 2U, 4U);
                    return 12U;
                }
                goto fill_job_status;
            }
            if (delta > 32767U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
                YgProtocol_WriteU16Le(rep + 2U, 5U);
                return 12U;
            }
        }
        uint8_t task_id = 0U;
        if (kind == 1U)
        {
            task_id = 4U; /* COMM_TASK_CALIB_ROTOR_LUT */
        }
        else if (kind == 2U)
        {
            task_id = 5U; /* COMM_TASK_CALIB_ELEC_ZERO */
        }
        else if (kind == 6U)
        {
            task_id = 7U; /* COMM_TASK_SET_JOINT_ZERO（仅写 Page B，绝不擦写 Page A） */
        }
        else
        {
            YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
            YgProtocol_WriteU16Le(rep + 2U, 1U);
            return 12U;
        }
        if (tel.state != AXIS_STATE_OFF || tel.pwm_actually_off == 0U || tel.fault_bits != 0U)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
            YgProtocol_WriteU16Le(rep + 2U, 3U);
            return 12U;
        }
        AxisCommand cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.cmd_seq = ++s_cmd_seq;
        cmd.timestamp_ms = now_ms;
        cmd.op = CMD_OP_START_COMMISSIONING;
        cmd.payload.commissioning.task_id = task_id;
        if (!svc->post_command(svc->user_ctx, 0U, &cmd))
        {
            YgProtocol_WriteU16Le(rep, YG_RES_BUSY);
            return 12U;
        }
        s_legacy_job_ticket++;
        s_legacy_job_kind = kind;
        s_legacy_job_seq = req->sequence;
        s_legacy_job_comm_epoch = tel.comm_epoch;
        YgProtocol_WriteU16Le(rep + 0U, YG_RES_ACCEPTED);
        YgProtocol_WriteU16Le(rep + 2U, 0U);
        YgProtocol_WriteU32Le(rep + 4U, s_legacy_job_ticket);
        YgProtocol_WriteU16Le(rep + 8U, s_legacy_job_kind);
        rep[10] = 1U; /* IN_PROGRESS */
        rep[11] = 1U; /* UNCOMMITTED */
        return 12U;
    }

    uint32_t ticket = YgProtocol_ReadU32Le(req->payload);
    if (ticket == 0U)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
        YgProtocol_WriteU16Le(rep + 2U, 6U);
        return 12U;
    }
    if (s_legacy_job_ticket == 0U || ticket != s_legacy_job_ticket)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
        YgProtocol_WriteU16Le(rep + 2U, 2U);
        return 12U;
    }
    if (req->message_type == YG_EXT_MSG_JOB_CANCEL && tel.state == AXIS_STATE_CALIBRATE)
    {
        AxisCommand cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.cmd_seq = ++s_cmd_seq;
        cmd.timestamp_ms = now_ms;
        cmd.op = CMD_OP_CANCEL_COMMISSIONING;
        (void)svc->post_command(svc->user_ctx, 0U, &cmd);
        YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
        YgProtocol_WriteU16Le(rep + 2U, 0U);
        YgProtocol_WriteU32Le(rep + 4U, s_legacy_job_ticket);
        YgProtocol_WriteU16Le(rep + 8U, s_legacy_job_kind);
        rep[10] = 3U; /* CANCEL_REQUESTED */
        rep[11] = 1U;
        return 12U;
    }

fill_job_status:
    {
        uint8_t phase = 1U;
        uint16_t detail = 0U;
        uint8_t effects = tel.last_comm_committed != 0U ? 2U : 1U;
        if (tel.comm_epoch == s_legacy_job_comm_epoch && tel.state == AXIS_STATE_OFF)
        {
            phase = 1U; /* 尚未被外环消费 */
            detail = 0x1000U;
        }
        else if (tel.state == AXIS_STATE_CALIBRATE || tel.last_comm_result == 1U)
        {
            phase = 1U;
            detail = (s_legacy_job_kind == 1U) ? 0x1001U
                     : (s_legacy_job_kind == 2U) ? 0x1002U
                                                 : 0x1003U;
        }
        else if (tel.last_comm_result == 2U)
        {
            phase = 2U; /* COMPLETED */
            effects = 2U;
        }
        else if (tel.last_comm_result == 3U)
        {
            phase = 4U; /* CANCELLED */
        }
        else
        {
            phase = 5U; /* FAILED */
            detail = (tel.last_comm_result == 5U) ? 8U : 7U;
        }
        YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
        YgProtocol_WriteU16Le(rep + 2U, detail);
        YgProtocol_WriteU32Le(rep + 4U, s_legacy_job_ticket);
        YgProtocol_WriteU16Le(rep + 8U, s_legacy_job_kind);
        rep[10] = phase;
        rep[11] = effects;
        return 12U;
    }
}

static bool cyclic_caps_enabled(const DriveService *svc)
{
    return svc != NULL && svc->cyclic_control != NULL && s_node_id >= 5U && s_node_id <= 7U;
}

static void handle_cyclic_broadcast(const DriveService *svc, const yg_protocol_frame_view_t *req)
{
    if (!cyclic_caps_enabled(svc) || req->source_node != YG_MASTER_NODE_ID || req->flags != 0U ||
        req->reserved != 0U)
    {
        return;
    }
    const uint8_t *d = req->payload;
    if (req->message_type == YG_EXT_MSG_CYCLIC_SYNC && svc->cyclic_sync != NULL)
    {
        if (req->payload_length != 8U)
        {
            return;
        }
        uint32_t session = YgProtocol_ReadU32Le(d);
        if (session == 0U)
        {
            return;
        }
        svc->cyclic_sync(svc->user_ctx, 0U, session, YgProtocol_ReadU32Le(d + 4U));
        return;
    }
    bool is_mit = (req->message_type == YG_EXT_MSG_CYCLIC_MIT_POINT);
    if ((req->message_type != YG_EXT_MSG_CYCLIC_POINT && !is_mit) || svc->cyclic_point == NULL ||
        req->payload_length != 46U)
    {
        return;
    }
    CyclicBroadcastPoint pt;
    pt.session = YgProtocol_ReadU32Le(d);
    pt.execute_tick_ms = YgProtocol_ReadU32Le(d + 4U);
    pt.sequence = req->sequence;
    pt.settled_mask = YgProtocol_ReadU16Le(d + 8U);
    pt.mit = is_mit;
    if (pt.session == 0U || pt.settled_mask > 7U)
    {
        return;
    }
    for (unsigned i = 0U; i < 3U; ++i)
    {
        const uint8_t *ax = d + 10U + 12U * i;
        pt.axes[i].position_urad = (int32_t)YgProtocol_ReadU32Le(ax);
        pt.axes[i].speed_urad_s = (int32_t)YgProtocol_ReadU32Le(ax + 4U);
        pt.axes[i].dynamics_u = (int32_t)YgProtocol_ReadU32Le(ax + 8U);
    }
    svc->cyclic_point(svc->user_ctx, 0U, &pt);
}

static uint32_t
handle_cyclic_control(const DriveService *svc, const yg_protocol_frame_view_t *req, uint8_t rep[64])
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
    else if (!cyclic_caps_enabled(svc))
    {
        code = YG_RES_UNSUPPORTED;
    }
    else if (req->payload_length != 8U && req->payload_length != 24U && !terminal)
    {
        code = YG_RES_BAD_LENGTH;
    }
    else if (p[0] > CYCLIC_OP_ARM_MIT ||
             (p[0] == CYCLIC_OP_ARM_MIT ? req->payload_length == 8U : req->payload_length != 8U) ||
             p[1] != 0U || YgProtocol_ReadU16Le(p + 2U) != 0U ||
             (p[0] != CYCLIC_OP_STATUS && YgProtocol_ReadU32Le(p + 4U) == 0U))
    {
        code = YG_RES_BAD_FIELD;
    }
    else if (p[0] == CYCLIC_OP_ARM_MIT)
    {
        CyclicMitGains gains;
        gains.kp_unm_per_rad = YgProtocol_ReadU32Le(p + 8U);
        gains.kd_unm_per_rad_s = YgProtocol_ReadU32Le(p + 12U);
        gains.torque_per_amp_unm_per_a = YgProtocol_ReadU32Le(p + 16U);
        gains.current_slew_ua_per_s = YgProtocol_ReadU32Le(p + 20U);
        gains.terminal_ki_unm_per_rad_s = terminal ? YgProtocol_ReadU32Le(p + 24U) : 0U;
        gains.terminal_limit_unm = terminal ? YgProtocol_ReadU32Le(p + 28U) : 0U;
        gains.terminal = terminal;
        code = svc->cyclic_control(
            svc->user_ctx, 0U, p[0], YgProtocol_ReadU32Le(p + 4U), &gains, &st);
    }
    else
    {
        code = svc->cyclic_control(svc->user_ctx, 0U, p[0], YgProtocol_ReadU32Le(p + 4U), NULL, &st);
    }

    YgProtocol_WriteU16Le(rep + 0U, code);
    YgProtocol_WriteU16Le(rep + 2U, st.detail);
    if (code != YG_RES_OK)
    {
        return 4U;
    }
    rep[4] = st.mode;
    rep[5] = st.flags;
    YgProtocol_WriteU16Le(rep + 6U, st.last_sequence);
    YgProtocol_WriteU32Le(rep + 8U, st.session);
    YgProtocol_WriteU32Le(rep + 12U, st.last_execute_tick_ms);
    YgProtocol_WriteU32Le(rep + 16U, st.received);
    YgProtocol_WriteU32Le(rep + 20U, st.applied);
    YgProtocol_WriteU32Le(rep + 24U, st.rejected);
    YgProtocol_WriteU32Le(rep + 28U, st.missing);
    YgProtocol_WriteU32Le(rep + 32U, st.max_late_us);
    uint32_t rep_len = 36U;
    if (p[0] == CYCLIC_OP_ARM_ACTIVE || p[0] == CYCLIC_OP_ARM_MIT)
    {
        YgProtocol_WriteU32Le(rep + 36U, (uint32_t)st.captured_reference_output_urad);
        rep_len = 40U;
        if (p[0] == CYCLIC_OP_ARM_MIT)
        {
            YgProtocol_WriteU32Le(rep + 40U, (uint32_t)st.captured_iq_ma);
            rep_len = 44U;
        }
    }
    return rep_len;
}

static void poll_cyclic_mit_feedback(const DriveService *svc, const ProtocolBusLink *link)
{
    if (!cyclic_caps_enabled(svc) || svc->cyclic_pop_feedback == NULL)
    {
        return;
    }
    CyclicMitFeedbackFrame fb;
    while (s_tx_count < YG_TX_QUEUE_CAP && svc->cyclic_pop_feedback(svc->user_ctx, 0U, &fb))
    {
        uint8_t data[16];
        YgProtocol_WriteU32Le(data + 0U, fb.session);
        YgProtocol_WriteU32Le(data + 4U, fb.sample_ms);
        YgProtocol_WriteU32Le(data + 8U, (uint32_t)fb.position_urad);
        YgProtocol_WriteU16Le(data + 12U, (uint16_t)fb.speed_mrads);
        YgProtocol_WriteU16Le(data + 14U, fb.current_budget_ma);
        send_yg_frame_prio(link,
                           2U,
                           0U,
                           YG_MASTER_NODE_ID,
                           YG_EXT_MSG_CYCLIC_MIT_FEEDBACK,
                           (uint16_t)fb.sample_ms,
                           data,
                           sizeof(data));
    }
}
#endif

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
    s_tx_head = 0U;
    s_tx_tail = 0U;
    s_tx_count = 0U;
#if CFG_ENABLE_LEGACY_HOST_COMPAT
    s_legacy_fb_seq = 0U;
    s_legacy_has_target = false;
    s_legacy_pos_unlimited = false;
    s_legacy_renew_ctr = 0U;
    s_legacy_job_ticket = 0U;
    s_legacy_job_kind = 0U;
    s_legacy_job_seq = 0U;
    s_legacy_job_comm_epoch = 0U;
#endif
    return PLAT_OK;
}

void Protocol_Poll(const DriveService *service, const ProtocolBusLink *link, uint32_t now_ms)
{
    tx_queue_flush(link);
    CanFrame rx;
    uint8_t budget = 8U;
    while (budget-- > 0U && (uint8_t)(YG_TX_QUEUE_CAP - s_tx_count) >= 2U &&
           link->pop_rx(link->bus_index, &rx))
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
        if (req.destination_node == YG_PROTOCOL_BROADCAST_NODE_ID)
        {
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            handle_cyclic_broadcast(service, &req);
#endif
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
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            /* 必须包含 0x1D00 (bit8/10/11/12)，供 5 号机现役 motord yg_esc_identity_compatible() 验签通过 */
            uint32_t feats = (1UL << 8U) | (1UL << 10U) | (1UL << 11U) | (1UL << 12U) |
                             PROTOCOL_FEATURE_MOTION_LEASE | PROTOCOL_FEATURE_PARAMETER_SERVICE |
                             PROTOCOL_FEATURE_JOB_STATUS | PROTOCOL_FEATURE_OUTPUT_FEEDBACK |
                             (1UL << 18U) | PROTOCOL_FEATURE_OUTPUT_COORDINATES |
                             PROTOCOL_FEATURE_MOTOR_AXIS_SPEED |
                             PROTOCOL_FEATURE_FEEDBACK_METADATA;
            if (cyclic_caps_enabled(service))
            {
                feats |= YG_FEATURE_CYCLIC_POSITION | YG_FEATURE_CYCLIC_MIT |
                         YG_FEATURE_CYCLIC_MIT_TERMINAL;
            }
            YgProtocol_WriteU32Le(rep, feats);
            YgProtocol_WriteU16Le(rep + 4U, 0x000EU);
            YgProtocol_WriteU16Le(rep + 6U, 64U);
            YgProtocol_WriteU16Le(rep + 8U, 46U);
            YgProtocol_WriteU16Le(rep + 10U, 0U);
            YgProtocol_WriteU16Le(rep + 12U, 500U);
            YgProtocol_WriteU16Le(rep + 14U, 500U);
#else
            uint32_t feats = PROTOCOL_FEATURE_PARAMETER_SERVICE | PROTOCOL_FEATURE_OUTPUT_FEEDBACK |
                             PROTOCOL_FEATURE_OUTPUT_COORDINATES | (1UL << 29U);
            YgProtocol_WriteU32Le(rep, feats);
            YgProtocol_WriteU16Le(rep + 4U, 0x000EU);
            YgProtocol_WriteU16Le(rep + 6U, 64U);
            YgProtocol_WriteU16Le(rep + 8U, 46U);
            YgProtocol_WriteU16Le(rep + 10U, 4U);
            YgProtocol_WriteU16Le(rep + 12U, 500U);
            YgProtocol_WriteU16Le(rep + 14U, 5000U);
#endif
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
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.payload_length == 1U && req.payload[0] == YG_V5_STATE_SELECTOR)
            {
                rep_len = encode_feedback_44b(service, YG_RES_OK, req.sequence, rep);
            }
            else if (req.payload_length == 0U)
            {
                rep_len = encode_feedback_45b(service, YG_RES_OK, 0U, 0U, rep);
            }
            else if (req.payload_length == 1U && req.payload[0] >= 1U && req.payload[0] <= 3U)
            {
                rep_len = encode_feedback_45b(service, YG_RES_OK, 0U, req.payload[0], rep);
            }
            else
            {
                uint16_t err = (req.payload_length == 1U) ? YG_RES_BAD_FIELD : YG_RES_BAD_LENGTH;
                rep_len = encode_feedback_45b(service, err, 0U, 0U, rep);
            }
#else
            rep_len = encode_feedback_44b(service, YG_RES_OK, req.sequence, rep);
#endif
            break;

        case YG_EXT_MSG_CONTROL:
        {
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.payload_length == 20U)
            {
                uint16_t code = handle_legacy_control_20b(service, &req, now_ms);
                YgProtocol_WriteU16Le(rep + 0U, code);
                YgProtocol_WriteU16Le(rep + 2U, 0U);
                send_yg_reply(link, &req, rep, 4U);
                uint8_t fb124[45];
                uint32_t fb_len = encode_feedback_45b(service, code, req.sequence, 0U, fb124);
                send_yg_frame(link,
                              0U,
                              req.source_node,
                              YG_EXT_MSG_MOTION_FEEDBACK,
                              s_legacy_fb_seq++,
                              fb124,
                              fb_len);
                continue;
            }
#endif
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
#if CFG_ENABLE_LEGACY_HOST_COMPAT
        {
            if (req.source_node != YG_MASTER_NODE_ID)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
                break;
            }
            if (req.payload_length != 4U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            uint8_t mode = req.payload[0];
            uint8_t sflags = req.payload[1];
            if ((sflags != 0U && !(sflags == 1U && mode == 3U)) || req.payload[2] != 0U ||
                req.payload[3] != 0U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
                break;
            }
            if (mode != 1U && mode != 2U && mode != 3U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
                break;
            }
            AxisTelemetry tel;
            memset(&tel, 0, sizeof(tel));
            service->read_telemetry(service->user_ctx, 0U, &tel);
            if (tel.state != AXIS_STATE_OFF || tel.fault_bits != 0U || tel.offsets_ready == 0U)
            {
                YgProtocol_WriteU16Le(rep + 0U, YG_RES_DENIED);
                YgProtocol_WriteU16Le(rep + 2U, 0x0105U);
                break;
            }
            AxisCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.cmd_seq = ++s_cmd_seq;
            cmd.timestamp_ms = now_ms;
            cmd.op = CMD_OP_START_MODE;
            cmd.mode = (mode == 1U) ? CTRL_MODE_CURRENT_IQ
                       : (mode == 2U) ? CTRL_MODE_SPEED
                                      : CTRL_MODE_POSITION_OTG;
            cmd.payload.start.flags = sflags;
            if (!service->post_command(service->user_ctx, 0U, &cmd))
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BUSY);
                break;
            }
            s_legacy_has_target = false;
            s_legacy_pos_unlimited = (mode == 3U && sflags == 1U);
            YgProtocol_WriteU16Le(rep + 0U, YG_RES_ACCEPTED);
            YgProtocol_WriteU16Le(rep + 2U, 0U);
            break;
        }
#else
            YgProtocol_WriteU16Le(rep, YG_RES_OK);
            break;
#endif

#if CFG_ENABLE_LEGACY_HOST_COMPAT
        case YG_EXT_MSG_RENEW_MOTION:
        {
            if (req.source_node != YG_MASTER_NODE_ID)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
                break;
            }
            if (req.payload_length != 4U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            uint32_t ctr = YgProtocol_ReadU32Le(req.payload);
            uint32_t delta = ctr - s_legacy_renew_ctr;
            AxisTelemetry tel;
            memset(&tel, 0, sizeof(tel));
            service->read_telemetry(service->user_ctx, 0U, &tel);
            if (ctr == 0U || delta == 0U || delta > 0x7FFFFFFFU || tel.state != AXIS_STATE_RUN ||
                tel.fault_bits != 0U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
                break;
            }
            AxisCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.cmd_seq = ++s_cmd_seq;
            cmd.timestamp_ms = now_ms;
            cmd.op = CMD_OP_RENEW_LEASE;
            if (!service->post_command(service->user_ctx, 0U, &cmd))
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BUSY);
                break;
            }
            s_legacy_renew_ctr = ctr;
            YgProtocol_WriteU16Le(rep, YG_RES_OK);
            break;
        }

        case YG_EXT_MSG_OUTPUT_FEEDBACK:
        {
            if (req.source_node != YG_MASTER_NODE_ID)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
                break;
            }
            if (req.payload_length != 0U)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                break;
            }
            AxisTelemetry tel;
            memset(&tel, 0, sizeof(tel));
            service->read_telemetry(service->user_ctx, 0U, &tel);
            uint16_t dummy_v = 0U;
            uint16_t oflags = (uint16_t)(tel.output_flags & (uint8_t)~3U);
            int32_t hall_mrad = (tel.output_flags & 1U) != 0U
                                    ? scale_clamp(tel.output_hall_rad, 1000.0f, INT32_MAX, 1U, &oflags)
                                    : INT32_MIN;
            int32_t trk_mrad = (tel.output_flags & 2U) != 0U
                                   ? scale_clamp(tel.joint_pos_rad, 1000.0f, INT32_MAX, 2U, &oflags)
                                   : INT32_MIN;
            int32_t zero_mrad = scale_clamp(tel.output_zero_rad, 1000.0f, INT32_MAX, 0U, &dummy_v);
            int32_t gear_milli = scale_clamp(tel.gear_ratio, 1000.0f, INT32_MAX, 0U, &dummy_v);
            YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
            YgProtocol_WriteU16Le(rep + 2U, 0U);
            YgProtocol_WriteU16Le(rep + 4U, 1U); /* version = 1 */
            YgProtocol_WriteU16Le(rep + 6U, oflags);
            YgProtocol_WriteU32Le(rep + 8U, tel.output_age_ms);
            YgProtocol_WriteU32Le(rep + 12U, (uint32_t)hall_mrad);
            YgProtocol_WriteU32Le(rep + 16U, (uint32_t)trk_mrad);
            YgProtocol_WriteU32Le(rep + 20U, (uint32_t)zero_mrad);
            YgProtocol_WriteU32Le(rep + 24U, (uint32_t)gear_milli);
            YgProtocol_WriteU32Le(rep + 28U, tel.sample_counter);
            rep_len = 32U;
            break;
        }
#endif

        case YG_EXT_MSG_ENABLE:
        case YG_EXT_MSG_STOP:
        case YG_EXT_MSG_CLEAR_FAULT:
        {
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.message_type == YG_EXT_MSG_ENABLE)
            {
                if (req.source_node != YG_MASTER_NODE_ID)
                {
                    YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
                    break;
                }
                if (req.payload_length != 4U)
                {
                    YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
                    break;
                }
                if (req.payload[0] > 1U || req.payload[1] != 0U || req.payload[2] != 0U ||
                    req.payload[3] != 0U)
                {
                    YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
                    break;
                }
                if (req.payload[0] == 1U)
                {
                    YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
                    break;
                }
            }
            else
            {
                if (req.payload_length != 0U)
                {
                    continue;
                }
                if (req.source_node != YG_MASTER_NODE_ID)
                {
                    YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
                    break;
                }
            }
#else
            if (req.message_type == YG_EXT_MSG_ENABLE)
            {
                continue;
            }
#endif
            AxisCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.cmd_seq = ++s_cmd_seq;
            cmd.timestamp_ms = now_ms;
            cmd.op = (req.message_type == YG_EXT_MSG_CLEAR_FAULT) ? CMD_OP_CLEAR_FAULT : CMD_OP_DISABLE;
            bool ok = service->post_command(service->user_ctx, 0U, &cmd);
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            s_legacy_pos_unlimited = false;
            if (!ok)
            {
                YgProtocol_WriteU16Le(rep, YG_RES_BUSY);
            }
            else if (req.message_type != YG_EXT_MSG_CLEAR_FAULT)
            {
                AxisTelemetry tel;
                memset(&tel, 0, sizeof(tel));
                service->read_telemetry(service->user_ctx, 0U, &tel);
                bool off = (tel.pwm_actually_off != 0U && tel.state == AXIS_STATE_OFF);
                YgProtocol_WriteU16Le(rep + 0U, off ? YG_RES_OK : YG_RES_ACCEPTED);
                YgProtocol_WriteU16Le(rep + 2U, off ? 0U : 1U);
            }
            else
            {
                YgProtocol_WriteU16Le(rep, YG_RES_OK);
            }
#else
            YgProtocol_WriteU16Le(rep, ok ? YG_RES_OK : YG_RES_BUSY);
#endif
            break;
        }

        case YG_EXT_MSG_READ_PARAM:
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.payload_length == 4U)
            {
                rep_len = handle_legacy_param_cmd(service, &req, rep);
                break;
            }
#endif
        {
            if (req.payload_length < 1U || req.payload_length > 2U)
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
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.payload_length == 12U)
            {
                rep_len = handle_legacy_param_cmd(service, &req, rep);
                break;
            }
#endif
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
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.payload_length == 4U)
            {
                rep_len = handle_legacy_param_cmd(service, &req, rep);
                break;
            }
#endif
            YgProtocol_WriteU16Le(
                rep, status_to_yg_code(service->save_user_params(service->user_ctx, 0U)));
            break;

#if CFG_ENABLE_LEGACY_HOST_COMPAT
        case YG_EXT_MSG_READ_SAVED_PARAM:
            rep_len = handle_legacy_param_cmd(service, &req, rep);
            break;
#endif

        case YG_EXT_MSG_RESTORE_DEF:
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.payload_length == 4U)
            {
                rep_len = handle_legacy_param_cmd(service, &req, rep);
                break;
            }
#endif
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
                tx_queue_enqueue(link, &raw_tx);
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
#if CFG_ENABLE_LEGACY_HOST_COMPAT
            if (req.payload_length == 4U)
            {
                rep_len = handle_legacy_job_cmd(service, &req, now_ms, rep);
                break;
            }
#endif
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

#if CFG_ENABLE_LEGACY_HOST_COMPAT
        case YG_EXT_MSG_JOB_STATUS:
        case YG_EXT_MSG_JOB_CANCEL:
            rep_len = handle_legacy_job_cmd(service, &req, now_ms, rep);
            break;

        case YG_EXT_MSG_CYCLIC_CONTROL:
            rep_len = handle_cyclic_control(service, &req, rep);
            break;
#endif

        default:
            continue;
        }

        send_yg_reply(link, &req, rep, rep_len);
    }
#if CFG_ENABLE_LEGACY_HOST_COMPAT
    poll_cyclic_mit_feedback(service, link);
#endif
    tx_queue_flush(link);
}
