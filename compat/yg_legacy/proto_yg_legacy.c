#include "proto_yg_legacy.h"
#include "param_store.h"
#include "proto_yg_cyclic.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#if CFG_ENABLE_LEGACY_HOST_COMPAT

/* 现役 5 号机协议标定任务号与阶段常量 */
#define YG_LEGACY_TASK_ROTOR_LUT 4U
#define YG_LEGACY_TASK_ELEC_ZERO 5U
#define YG_LEGACY_TASK_SET_JOINT_ZERO 7U

#define YG_LEGACY_JOB_PHASE_IN_PROGRESS 1U
#define YG_LEGACY_JOB_PHASE_COMPLETED 2U
#define YG_LEGACY_JOB_PHASE_CANCEL_REQ 3U
#define YG_LEGACY_JOB_PHASE_CANCELLED 4U
#define YG_LEGACY_JOB_PHASE_FAILED 5U

#define YG_LEGACY_JOB_EFFECT_UNCOMMITTED 1U
#define YG_LEGACY_JOB_EFFECT_COMMITTED 2U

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
        float i_lim = read_param_f32_or(svc, (uint16_t)PARAM_ID_current_limit_a, false, 7.0f);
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
        float max_spd = read_param_f32_or(svc, (uint16_t)PARAM_ID_max_speed, false, 31.42f);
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
            read_param_u32_or(svc, (uint16_t)PARAM_ID_pos_limit_enabled, false, 0U) != 0U)
        {
            float pmin = read_param_f32_or(svc, (uint16_t)PARAM_ID_pos_min, false, -1000.0f);
            float pmax = read_param_f32_or(svc, (uint16_t)PARAM_ID_pos_max, false, 1000.0f);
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
    {1U, 3U, 1U, 3U, (uint16_t)PARAM_ID_max_speed},
    {2U, 3U, 0U, 3U, (uint16_t)PARAM_ID_current_limit_a},
    {6U, 1U, 0U, 9U, (uint16_t)PARAM_ID_motor_flux_wb},
    {7U, 1U, 0U, 6U, (uint16_t)PARAM_ID_motor_rs_ohm},
    {8U, 1U, 0U, 9U, (uint16_t)PARAM_ID_motor_ld_h},
    {9U, 1U, 0U, 9U, (uint16_t)PARAM_ID_motor_lq_h},
    {11U, 3U, 4U, 3U, (uint16_t)PARAM_ID_id_kp},
    {12U, 3U, 4U, 3U, (uint16_t)PARAM_ID_id_ki},
    {13U, 3U, 4U, 3U, (uint16_t)PARAM_ID_iq_kp},
    {14U, 3U, 4U, 3U, (uint16_t)PARAM_ID_iq_ki},
    {16U, 3U, 6U, 6U, (uint16_t)PARAM_ID_speed_kp},
    {17U, 3U, 6U, 6U, (uint16_t)PARAM_ID_speed_ki},
    {19U, 3U, 1U, 3U, (uint16_t)PARAM_ID_max_accel},
    {20U, 3U, 1U, 3U, (uint16_t)PARAM_ID_max_accel},
    {21U, 3U, 4U, 6U, (uint16_t)PARAM_ID_pos_kp},
    {22U, 3U, 4U, 6U, (uint16_t)PARAM_ID_pos_kd},
    {23U, 3U, 1U, 3U, (uint16_t)PARAM_ID_max_speed},
    {24U, 3U, 1U, 3U, (uint16_t)PARAM_ID_max_accel},
    {25U, 3U, 1U, 3U, (uint16_t)PARAM_ID_max_accel},
    {0x60U, 3U, 0U, 3U, (uint16_t)PARAM_ID_rated_current_a},
    {0x61U, 3U, 0U, 3U, (uint16_t)PARAM_ID_peak_current_a},
    {0x62U, 3U, 0U, 3U, (uint16_t)PARAM_ID_thermal_tau_s},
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
    float gear = read_param_f32_or(svc, (uint16_t)PARAM_ID_load_trans_ratio, is_saved_read, 1.0f);
    if (gear < 1.0f)
    {
        gear = 1.0f;
    }
    uint32_t pp = read_param_u32_or(svc, (uint16_t)PARAM_ID_motor_pole_pairs, is_saved_read, 7U);
    float flux = read_param_f32_or(svc, (uint16_t)PARAM_ID_motor_flux_wb, is_saved_read, 0.01f);
    float i_lim = read_param_f32_or(svc, (uint16_t)PARAM_ID_current_limit_a, is_saved_read, 7.0f);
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
                     svc->write_param(svc->user_ctx,
                                      0U,
                                      (uint16_t)PARAM_ID_can_nominal_bps,
                                      PARAM_TYPE_U32,
                                      nom_bps) != PLAT_OK ||
                     svc->write_param(svc->user_ctx,
                                      0U,
                                      (uint16_t)PARAM_ID_can_data_bps,
                                      PARAM_TYPE_U32,
                                      dat_bps) != PLAT_OK)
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
                out_val = read_param_u32_or(
                    svc, (uint16_t)PARAM_ID_can_node_id, is_saved_read, YgExt_GetNodeId());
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
                    0.5f *
                        (read_param_f32_or(svc, (uint16_t)PARAM_ID_motor_ld_h, is_saved_read, 0.0f) +
                         read_param_f32_or(svc, (uint16_t)PARAM_ID_motor_lq_h, is_saved_read, 0.0f)),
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
                    read_param_u32_or(
                        svc, (uint16_t)PARAM_ID_can_nominal_bps, is_saved_read, 1000000U),
                    read_param_u32_or(
                        svc, (uint16_t)PARAM_ID_can_data_bps, is_saved_read, 5000000U));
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
            task_id = YG_LEGACY_TASK_ROTOR_LUT;
        }
        else if (kind == 2U)
        {
            task_id = YG_LEGACY_TASK_ELEC_ZERO;
        }
        else if (kind == 6U)
        {
            task_id = YG_LEGACY_TASK_SET_JOINT_ZERO;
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
        cmd.cmd_seq = YgExt_NextCmdSeq();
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
        rep[10] = YG_LEGACY_JOB_PHASE_IN_PROGRESS;
        rep[11] = YG_LEGACY_JOB_EFFECT_UNCOMMITTED;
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
        cmd.cmd_seq = YgExt_NextCmdSeq();
        cmd.timestamp_ms = now_ms;
        cmd.op = CMD_OP_CANCEL_COMMISSIONING;
        (void)svc->post_command(svc->user_ctx, 0U, &cmd);
        YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
        YgProtocol_WriteU16Le(rep + 2U, 0U);
        YgProtocol_WriteU32Le(rep + 4U, s_legacy_job_ticket);
        YgProtocol_WriteU16Le(rep + 8U, s_legacy_job_kind);
        rep[10] = YG_LEGACY_JOB_PHASE_CANCEL_REQ;
        rep[11] = YG_LEGACY_JOB_EFFECT_UNCOMMITTED;
        return 12U;
    }

fill_job_status:
    {
        uint8_t phase = YG_LEGACY_JOB_PHASE_IN_PROGRESS;
        uint16_t detail = 0U;
        uint8_t effects = tel.last_comm_committed != 0U ? YG_LEGACY_JOB_EFFECT_COMMITTED
                                                        : YG_LEGACY_JOB_EFFECT_UNCOMMITTED;
        if (tel.comm_epoch == s_legacy_job_comm_epoch && tel.state == AXIS_STATE_OFF)
        {
            phase = YG_LEGACY_JOB_PHASE_IN_PROGRESS; /* 尚未被外环消费 */
            detail = 0x1000U;
        }
        else if (tel.state == AXIS_STATE_CALIBRATE ||
                 tel.last_comm_result == (uint8_t)COMM_RES_RUNNING)
        {
            phase = YG_LEGACY_JOB_PHASE_IN_PROGRESS;
            detail = (s_legacy_job_kind == 1U) ? 0x1001U
                     : (s_legacy_job_kind == 2U) ? 0x1002U
                                                 : 0x1003U;
        }
        else if (tel.last_comm_result == (uint8_t)COMM_RES_SUCCEEDED)
        {
            phase = YG_LEGACY_JOB_PHASE_COMPLETED;
            effects = YG_LEGACY_JOB_EFFECT_COMMITTED;
        }
        else if (tel.last_comm_result == (uint8_t)COMM_RES_CANCELLED)
        {
            phase = YG_LEGACY_JOB_PHASE_CANCELLED;
        }
        else
        {
            phase = YG_LEGACY_JOB_PHASE_FAILED;
            detail = (tel.last_comm_result == (uint8_t)COMM_RES_SAVE_FAILED) ? 8U : 7U;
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

void YgLegacy_ResetSession(void)
{
    s_legacy_fb_seq = 0U;
    s_legacy_has_target = false;
    s_legacy_pos_unlimited = false;
    s_legacy_renew_ctr = 0U;
    s_legacy_job_ticket = 0U;
    s_legacy_job_kind = 0U;
    s_legacy_job_seq = 0U;
    s_legacy_job_comm_epoch = 0U;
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
            *out_rep_len = handle_legacy_param_cmd(svc, req, rep);
            return YG_LEGACY_REPLY;
        }
        return YG_LEGACY_PASS_V5;

    case YG_EXT_MSG_WRITE_PARAM:
        if (req->payload_length == 12U)
        {
            *out_rep_len = handle_legacy_param_cmd(svc, req, rep);
            return YG_LEGACY_REPLY;
        }
        return YG_LEGACY_PASS_V5;

    case YG_EXT_MSG_READ_SAVED_PARAM:
        *out_rep_len = handle_legacy_param_cmd(svc, req, rep);
        return YG_LEGACY_REPLY;

    case YG_EXT_MSG_CALIBRATION:
        if (req->payload_length == 4U)
        {
            *out_rep_len = handle_legacy_job_cmd(svc, req, now_ms, rep);
            return YG_LEGACY_REPLY;
        }
        return YG_LEGACY_PASS_V5;

    case YG_EXT_MSG_JOB_STATUS:
    case YG_EXT_MSG_JOB_CANCEL:
        *out_rep_len = handle_legacy_job_cmd(svc, req, now_ms, rep);
        return YG_LEGACY_REPLY;

    default:
        return YG_LEGACY_PASS_V5;
    }
}

#endif /* CFG_ENABLE_LEGACY_HOST_COMPAT */
