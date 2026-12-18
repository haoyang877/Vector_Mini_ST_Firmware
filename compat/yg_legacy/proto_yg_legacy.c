#include "proto_yg_legacy_internal.h"
#include "param_store.h"
#include "proto_yg_cyclic.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#if CFG_ENABLE_LEGACY_HOST_COMPAT

/* 现役 5 号机主控运动会话状态（去重/防重放/运动租约），纯 Service 域串行访问 */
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

float YgLegacy_ReadParamF32Or(const DriveService *svc, uint16_t pid, bool saved, float fallback)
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

uint32_t YgLegacy_ReadParamU32Or(const DriveService *svc, uint16_t pid, bool saved, uint32_t fallback)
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
        bool out_ok =
            (tel.gear_ratio <= 1.0f) || ((tel.output_flags & AXIS_OUT_FLAG_TRACKED_FRESH) != 0U);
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
    YgProtocol_WriteU32Le(out + 4U, YgExt_MapFaultsToWire(tel.fault_bits));

    YgProtocol_WriteU32Le(
        out + 8U,
        (uint32_t)YgExt_ScaleClamp(ref_pos, 1000.0f, INT32_MAX, YG_FB_VALID_REF_POS, &valid));
    YgProtocol_WriteU32Le(
        out + 12U, (uint32_t)YgExt_ScaleClamp(pos, 1000.0f, INT32_MAX, YG_FB_VALID_POS, &valid));
    YgProtocol_WriteU32Le(
        out + 16U,
        (uint32_t)YgExt_ScaleClamp(ref_vel, 1000.0f, INT32_MAX, YG_FB_VALID_REF_VEL, &valid));
    YgProtocol_WriteU32Le(
        out + 20U, (uint32_t)YgExt_ScaleClamp(vel, 1000.0f, INT32_MAX, YG_FB_VALID_VEL, &valid));

    YgProtocol_WriteU16Le(
        out + 26U,
        (uint16_t)YgExt_ScaleClamp(tel.vbus_v, 100.0f, INT16_MAX, YG_FB_VALID_VBUS, &valid));
    YgProtocol_WriteU16Le(
        out + 28U,
        (uint16_t)YgExt_ScaleClamp(tel.ibus_a, 1000.0f, INT16_MAX, YG_FB_VALID_IBUS, &valid));
    YgProtocol_WriteU16Le(
        out + 30U,
        (uint16_t)YgExt_ScaleClamp(tel.iq_ref_a, 1000.0f, INT16_MAX, YG_FB_VALID_IQ_REF, &valid));
    YgProtocol_WriteU16Le(
        out + 32U,
        (uint16_t)YgExt_ScaleClamp(tel.iq_a, 1000.0f, INT16_MAX, YG_FB_VALID_IQ, &valid));
    YgProtocol_WriteU16Le(
        out + 34U,
        (uint16_t)YgExt_ScaleClamp(
            tel.mosfet_temp_c, 100.0f, INT16_MAX, YG_FB_VALID_MOS_TEMP, &valid));
    YgProtocol_WriteU16Le(
        out + 36U,
        (uint16_t)YgExt_ScaleClamp(
            tel.motor_temp_valid ? tel.motor_temp_c : NAN,
            100.0f,
            INT16_MAX,
            YG_FB_VALID_MOTOR_TEMP,
            &valid));
    YgProtocol_WriteU16Le(
        out + 38U,
        (uint16_t)YgExt_ScaleClamp(
            tel.vq_v, 1000.0f, INT16_MAX, YG_FB_VALID_TORQUE_OR_VQ, &valid));
    YgProtocol_WriteU16Le(
        out + 40U,
        (uint16_t)YgExt_ScaleClamp(tel.vd_v, 1000.0f, INT16_MAX, YG_FB_VALID_DIST_OR_VD, &valid));

    YgProtocol_WriteU16Le(out + 24U, valid);
    out[42] = YgExt_GetNodeId();
    out[43] = tel.fault_bits != 0U ? YG_WIRE_STATE_FAULT : YgExt_MapStateToWire(tel.state);
    out[44] = YgExt_MapModeToWire(tel.active_mode);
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
    if (tel.state != AXIS_STATE_RUN || YgExt_MapModeToWire(tel.active_mode) != mode)
    {
        return YG_RES_DENIED;
    }

    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_seq = YgExt_NextCmdSeq();
    cmd.timestamp_ms = now_ms;
    cmd.op = CMD_OP_SET_TARGET;

    if (mode == YG_WIRE_MODE_TORQUE)
    {
        float iq_a = (float)iq_ma / 1000.0f;
        float i_lim = YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_current_limit_a, false, 7.0f);
        if (fabsf(iq_a) > i_lim + 1e-4f)
        {
            return YG_RES_OUT_OF_RANGE;
        }
        cmd.mode = CTRL_MODE_CURRENT_IQ;
        cmd.payload.current.iq_a = iq_a;
    }
    else if (mode == YG_WIRE_MODE_SPEED)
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
            if (gear > 1.0f && (tel.output_flags & AXIS_OUT_FLAG_TRACKED_FRESH) == 0U)
            {
                return YG_RES_DENIED;
            }
            spd_out = (float)spd_mrads / 1000.0f;
        }
        float max_spd = YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_max_speed, false, 31.42f);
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
        if (gear > 1.0f && (tel.output_flags & AXIS_OUT_FLAG_TRACKED_FRESH) == 0U)
        {
            return YG_RES_DENIED;
        }
        float pos_out = (float)pos_mrad * 0.001f;
        if (!s_legacy_pos_unlimited &&
            YgLegacy_ReadParamU32Or(svc, (uint16_t)PARAM_ID_pos_limit_enabled, false, 0U) != 0U)
        {
            float pmin = YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_pos_min, false, -1000.0f);
            float pmax = YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_pos_max, false, 1000.0f);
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

void YgLegacy_ResetSession(void)
{
    s_legacy_fb_seq = 0U;
    s_legacy_has_target = false;
    s_legacy_pos_unlimited = false;
    s_legacy_renew_ctr = 0U;
    YgLegacy_ResetJobSession();
}

void YgLegacy_EncodeCaps(const DriveService *svc, uint8_t rep[16])
{
    /* 必须包含 0x1D00 (bit8/10/11/12)，供 5 号机现役 motord yg_esc_identity_compatible() 验签通过 */
    uint32_t feats = (1UL << 8U) | (1UL << 10U) | (1UL << 11U) | (1UL << 12U) |
                     PROTOCOL_FEATURE_MOTION_LEASE | PROTOCOL_FEATURE_PARAMETER_SERVICE |
                     PROTOCOL_FEATURE_JOB_STATUS | PROTOCOL_FEATURE_OUTPUT_FEEDBACK |
                     (1UL << 18U) | PROTOCOL_FEATURE_OUTPUT_COORDINATES |
                     PROTOCOL_FEATURE_MOTOR_AXIS_SPEED | PROTOCOL_FEATURE_FEEDBACK_METADATA;
    if (YgCyclic_CapsEnabled(svc))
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
}

uint32_t YgLegacy_MapExtraFaults(uint32_t f, uint32_t base_wire)
{
    /* 严格对齐 5 号机现役协议故障位表（<= 0x3FFFFU，匹配 feedback_metadata_v1） */
    uint32_t w = base_wire;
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
    return w;
}

static YgLegacyDispatch handle_legacy_start(const DriveService *svc,
                                            const yg_protocol_frame_view_t *req,
                                            uint32_t now_ms,
                                            uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                                            uint32_t *out_rep_len)
{
    *out_rep_len = 4U;
    if (req->source_node != YG_MASTER_NODE_ID)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
        return YG_LEGACY_REPLY;
    }
    if (req->payload_length != 4U)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
        return YG_LEGACY_REPLY;
    }
    uint8_t mode = req->payload[0];
    uint8_t sflags = req->payload[1];
    if ((sflags != 0U && !(sflags == 1U && mode == YG_WIRE_MODE_POSITION)) ||
        req->payload[2] != 0U || req->payload[3] != 0U)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
        return YG_LEGACY_REPLY;
    }
    if (mode != YG_WIRE_MODE_TORQUE && mode != YG_WIRE_MODE_SPEED && mode != YG_WIRE_MODE_POSITION)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
        return YG_LEGACY_REPLY;
    }
    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);
    if (tel.state != AXIS_STATE_OFF || tel.fault_bits != 0U || tel.offsets_ready == 0U)
    {
        YgProtocol_WriteU16Le(rep + 0U, YG_RES_DENIED);
        YgProtocol_WriteU16Le(rep + 2U, 0x0105U);
        return YG_LEGACY_REPLY;
    }
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_seq = YgExt_NextCmdSeq();
    cmd.timestamp_ms = now_ms;
    cmd.op = CMD_OP_START_MODE;
    cmd.mode = (mode == YG_WIRE_MODE_TORQUE)  ? CTRL_MODE_CURRENT_IQ
               : (mode == YG_WIRE_MODE_SPEED) ? CTRL_MODE_SPEED
                                              : CTRL_MODE_POSITION_OTG;
    cmd.payload.start.flags = sflags;
    if (!svc->post_command(svc->user_ctx, 0U, &cmd))
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BUSY);
        return YG_LEGACY_REPLY;
    }
    s_legacy_has_target = false;
    s_legacy_pos_unlimited = (mode == YG_WIRE_MODE_POSITION && sflags == 1U);
    YgProtocol_WriteU16Le(rep + 0U, YG_RES_ACCEPTED);
    YgProtocol_WriteU16Le(rep + 2U, 0U);
    return YG_LEGACY_REPLY;
}

static YgLegacyDispatch handle_legacy_renew(const DriveService *svc,
                                            const yg_protocol_frame_view_t *req,
                                            uint32_t now_ms,
                                            uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                                            uint32_t *out_rep_len)
{
    *out_rep_len = 4U;
    if (req->source_node != YG_MASTER_NODE_ID)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
        return YG_LEGACY_REPLY;
    }
    if (req->payload_length != 4U)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
        return YG_LEGACY_REPLY;
    }
    uint32_t ctr = YgProtocol_ReadU32Le(req->payload);
    uint32_t delta = ctr - s_legacy_renew_ctr;
    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);
    if (ctr == 0U || delta == 0U || delta > 0x7FFFFFFFU || tel.state != AXIS_STATE_RUN ||
        tel.fault_bits != 0U)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
        return YG_LEGACY_REPLY;
    }
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_seq = YgExt_NextCmdSeq();
    cmd.timestamp_ms = now_ms;
    cmd.op = CMD_OP_RENEW_LEASE;
    if (!svc->post_command(svc->user_ctx, 0U, &cmd))
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BUSY);
        return YG_LEGACY_REPLY;
    }
    s_legacy_renew_ctr = ctr;
    YgProtocol_WriteU16Le(rep, YG_RES_OK);
    return YG_LEGACY_REPLY;
}

static YgLegacyDispatch handle_legacy_output_fb(const DriveService *svc,
                                                const yg_protocol_frame_view_t *req,
                                                uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                                                uint32_t *out_rep_len)
{
    *out_rep_len = 4U;
    if (req->source_node != YG_MASTER_NODE_ID)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
        return YG_LEGACY_REPLY;
    }
    if (req->payload_length != 0U)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
        return YG_LEGACY_REPLY;
    }
    AxisTelemetry tel;
    memset(&tel, 0, sizeof(tel));
    svc->read_telemetry(svc->user_ctx, 0U, &tel);
    uint16_t dummy_v = 0U;
    uint16_t oflags = (uint16_t)(tel.output_flags &
                                 (uint8_t)~(AXIS_OUT_FLAG_HALL_FRESH | AXIS_OUT_FLAG_TRACKED_FRESH));
    int32_t hall_mrad =
        (tel.output_flags & AXIS_OUT_FLAG_HALL_FRESH) != 0U
            ? YgExt_ScaleClamp(
                  tel.output_hall_rad, 1000.0f, INT32_MAX, AXIS_OUT_FLAG_HALL_FRESH, &oflags)
            : INT32_MIN;
    int32_t trk_mrad =
        (tel.output_flags & AXIS_OUT_FLAG_TRACKED_FRESH) != 0U
            ? YgExt_ScaleClamp(
                  tel.joint_pos_rad, 1000.0f, INT32_MAX, AXIS_OUT_FLAG_TRACKED_FRESH, &oflags)
            : INT32_MIN;
    int32_t zero_mrad = YgExt_ScaleClamp(tel.output_zero_rad, 1000.0f, INT32_MAX, 0U, &dummy_v);
    int32_t gear_milli = YgExt_ScaleClamp(tel.gear_ratio, 1000.0f, INT32_MAX, 0U, &dummy_v);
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
    *out_rep_len = 32U;
    return YG_LEGACY_REPLY;
}

static YgLegacyDispatch handle_legacy_enable_stop_clear(const DriveService *svc,
                                                        const yg_protocol_frame_view_t *req,
                                                        uint32_t now_ms,
                                                        uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                                                        uint32_t *out_rep_len)
{
    *out_rep_len = 4U;
    if (req->message_type == YG_EXT_MSG_ENABLE)
    {
        if (req->source_node != YG_MASTER_NODE_ID)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
            return YG_LEGACY_REPLY;
        }
        if (req->payload_length != 4U)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_BAD_LENGTH);
            return YG_LEGACY_REPLY;
        }
        if (req->payload[0] > 1U || req->payload[1] != 0U || req->payload[2] != 0U ||
            req->payload[3] != 0U)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_BAD_FIELD);
            return YG_LEGACY_REPLY;
        }
        if (req->payload[0] == 1U)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
            return YG_LEGACY_REPLY;
        }
    }
    else
    {
        if (req->payload_length != 0U)
        {
            return YG_LEGACY_CONSUMED;
        }
        if (req->source_node != YG_MASTER_NODE_ID)
        {
            YgProtocol_WriteU16Le(rep, YG_RES_FORBIDDEN);
            return YG_LEGACY_REPLY;
        }
    }

    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_seq = YgExt_NextCmdSeq();
    cmd.timestamp_ms = now_ms;
    cmd.op = (req->message_type == YG_EXT_MSG_CLEAR_FAULT) ? CMD_OP_CLEAR_FAULT : CMD_OP_DISABLE;
    bool ok = svc->post_command(svc->user_ctx, 0U, &cmd);
    s_legacy_pos_unlimited = false;
    if (!ok)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_BUSY);
    }
    else if (req->message_type != YG_EXT_MSG_CLEAR_FAULT)
    {
        AxisTelemetry tel;
        memset(&tel, 0, sizeof(tel));
        svc->read_telemetry(svc->user_ctx, 0U, &tel);
        bool off = (tel.pwm_actually_off != 0U && tel.state == AXIS_STATE_OFF);
        YgProtocol_WriteU16Le(rep + 0U, off ? YG_RES_OK : YG_RES_ACCEPTED);
        YgProtocol_WriteU16Le(rep + 2U, off ? 0U : 1U);
    }
    else
    {
        YgProtocol_WriteU16Le(rep, YG_RES_OK);
    }
    return YG_LEGACY_REPLY;
}

YgLegacyDispatch YgLegacy_TryHandle(const DriveService *svc,
                                    const ProtocolBusLink *link,
                                    const yg_protocol_frame_view_t *req,
                                    uint32_t now_ms,
                                    uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE],
                                    uint32_t *out_rep_len)
{
    switch (req->message_type)
    {
    case YG_EXT_MSG_GET_STATE:
        if (req->payload_length == 1U && req->payload[0] == YG_V5_STATE_SELECTOR)
        {
            return YG_LEGACY_PASS_V5;
        }
        if (req->payload_length == 0U)
        {
            *out_rep_len = encode_feedback_45b(svc, YG_RES_OK, 0U, 0U, rep);
        }
        else if (req->payload_length == 1U && req->payload[0] >= 1U && req->payload[0] <= 3U)
        {
            *out_rep_len = encode_feedback_45b(svc, YG_RES_OK, 0U, req->payload[0], rep);
        }
        else
        {
            uint16_t err = (req->payload_length == 1U) ? YG_RES_BAD_FIELD : YG_RES_BAD_LENGTH;
            *out_rep_len = encode_feedback_45b(svc, err, 0U, 0U, rep);
        }
        return YG_LEGACY_REPLY;

    case YG_EXT_MSG_CONTROL:
        if (req->payload_length != 20U)
        {
            return YG_LEGACY_PASS_V5;
        }
        {
            uint16_t code = handle_legacy_control_20b(svc, req, now_ms);
            YgProtocol_WriteU16Le(rep + 0U, code);
            YgProtocol_WriteU16Le(rep + 2U, 0U);
            YgExt_SendReply(link, req, rep, 4U);
            uint8_t fb124[45];
            uint32_t fb_len = encode_feedback_45b(svc, code, req->sequence, 0U, fb124);
            YgExt_SendFrame(link,
                            0U,
                            req->source_node,
                            YG_EXT_MSG_MOTION_FEEDBACK,
                            s_legacy_fb_seq++,
                            fb124,
                            fb_len);
            return YG_LEGACY_CONSUMED;
        }

    case YG_EXT_MSG_START:
        return handle_legacy_start(svc, req, now_ms, rep, out_rep_len);

    case YG_EXT_MSG_RENEW_MOTION:
        return handle_legacy_renew(svc, req, now_ms, rep, out_rep_len);

    case YG_EXT_MSG_OUTPUT_FEEDBACK:
        return handle_legacy_output_fb(svc, req, rep, out_rep_len);

    case YG_EXT_MSG_ENABLE:
    case YG_EXT_MSG_STOP:
    case YG_EXT_MSG_CLEAR_FAULT:
        return handle_legacy_enable_stop_clear(svc, req, now_ms, rep, out_rep_len);

    case YG_EXT_MSG_READ_PARAM:
    case YG_EXT_MSG_SAVE_PARAM:
    case YG_EXT_MSG_RESTORE_DEF:
        if (req->payload_length == 4U)
        {
            *out_rep_len = YgLegacy_HandleParamCmd(svc, req, rep);
            return YG_LEGACY_REPLY;
        }
        return YG_LEGACY_PASS_V5;

    case YG_EXT_MSG_WRITE_PARAM:
        if (req->payload_length == 12U)
        {
            *out_rep_len = YgLegacy_HandleParamCmd(svc, req, rep);
            return YG_LEGACY_REPLY;
        }
        return YG_LEGACY_PASS_V5;

    case YG_EXT_MSG_READ_SAVED_PARAM:
        *out_rep_len = YgLegacy_HandleParamCmd(svc, req, rep);
        return YG_LEGACY_REPLY;

    case YG_EXT_MSG_CALIBRATION:
        if (req->payload_length == 4U)
        {
            *out_rep_len = YgLegacy_HandleJobCmd(svc, req, now_ms, rep);
            return YG_LEGACY_REPLY;
        }
        return YG_LEGACY_PASS_V5;

    case YG_EXT_MSG_JOB_STATUS:
    case YG_EXT_MSG_JOB_CANCEL:
        *out_rep_len = YgLegacy_HandleJobCmd(svc, req, now_ms, rep);
        return YG_LEGACY_REPLY;

    default:
        return YG_LEGACY_PASS_V5;
    }
}

#endif /* CFG_ENABLE_LEGACY_HOST_COMPAT */
