#include "proto_yg_legacy_internal.h"
#include "param_store.h"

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

/* 现役 5 号机主控标定票据会话状态（纯 Service 域串行访问） */
static uint32_t s_legacy_job_ticket = 0U;
static uint16_t s_legacy_job_kind = 0U;
static uint16_t s_legacy_job_seq = 0U;
static uint32_t s_legacy_job_comm_epoch = 0U;

void YgLegacy_ResetJobSession(void)
{
    s_legacy_job_ticket = 0U;
    s_legacy_job_kind = 0U;
    s_legacy_job_seq = 0U;
    s_legacy_job_comm_epoch = 0U;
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

typedef struct
{
    AxisTelemetry tel;
    float gear;
    float spd_norm_den;
    uint32_t pp;
    uint32_t ram_rev;
    uint32_t saved_rev;
    uint8_t pflags;
    bool idle_off;
} LegacyParamCtx;

typedef struct
{
    uint8_t vtype;
    uint8_t access;
    uint32_t out_val;
    uint16_t err_code;
    uint16_t err_detail;
} LegacyParamReply;

static const LegacyFloatMap *find_legacy_fmap(uint8_t lid)
{
    for (size_t i = 0U; i < sizeof(s_legacy_fmap) / sizeof(s_legacy_fmap[0]); ++i)
    {
        if (s_legacy_fmap[i].lid == lid)
        {
            return &s_legacy_fmap[i];
        }
    }
    return NULL;
}

static void legacy_fmap_scale_unit(const LegacyFloatMap *fm,
                                   float gear,
                                   float spd_norm_den,
                                   float *out_scale,
                                   float *out_unit_k)
{
    *out_scale = (fm->exp10 == 3U) ? 1e3f : ((fm->exp10 == 6U) ? 1e6f : 1e9f);
    *out_unit_k = ((fm->flags & 1U) != 0U)
                      ? gear
                      : (((fm->flags & 2U) != 0U) ? (1.0f / spd_norm_den) : 1.0f);
}

static uint32_t legacy_param_commit_or_restore(const DriveService *svc,
                                               const yg_protocol_frame_view_t *req,
                                               const LegacyParamCtx *ctx,
                                               uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE])
{
    uint32_t exp_rev = YgProtocol_ReadU32Le(req->payload);
    if (!ctx->idle_off || exp_rev != ctx->ram_rev)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_DENIED);
        YgProtocol_WriteU16Le(rep + 2U, !ctx->idle_off ? 5U : 6U);
        return 4U;
    }
    PlatformStatus st =
        (req->message_type == YG_EXT_MSG_SAVE_PARAM)
            ? ((ctx->saved_rev != ctx->ram_rev) ? svc->save_user_params(svc->user_ctx, 0U) : PLAT_OK)
            : svc->restore_defaults(svc->user_ctx, 0U);
    if (st != PLAT_OK)
    {
        YgProtocol_WriteU16Le(rep, YG_RES_FAILED);
        YgProtocol_WriteU16Le(rep + 2U, 7U);
        return 4U;
    }
    uint32_t ram_rev = ctx->ram_rev;
    uint32_t saved_rev = ctx->saved_rev;
    uint8_t pflags = ctx->pflags;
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

static void legacy_param_write(const DriveService *svc,
                               const uint8_t *d,
                               const LegacyParamCtx *ctx,
                               const LegacyFloatMap *fm,
                               LegacyParamReply *r)
{
    uint8_t lid = d[0];
    uint8_t req_vtype = d[1];
    uint32_t exp_rev = YgProtocol_ReadU32Le(d + 4U);
    uint32_t raw_val = YgProtocol_ReadU32Le(d + 8U);
    int32_t sval = (int32_t)raw_val;

    if (!ctx->idle_off)
    {
        r->err_code = YG_RES_DENIED;
        r->err_detail = 5U;
    }
    else if (exp_rev != ctx->ram_rev)
    {
        r->err_code = YG_RES_DENIED;
        r->err_detail = 6U;
    }
    else if (fm != NULL)
    {
        r->access = fm->access;
        if ((fm->access & 2U) == 0U)
        {
            r->err_code = YG_RES_DENIED;
            r->err_detail = 2U;
        }
        else if (req_vtype != 1U)
        {
            r->err_code = YG_RES_BAD_FIELD;
            r->err_detail = 3U;
        }
        else
        {
            float scale = 1.0f;
            float unit_k = 1.0f;
            legacy_fmap_scale_unit(fm, ctx->gear, ctx->spd_norm_den, &scale, &unit_k);
            bool sign_ok = ((fm->flags & 4U) != 0U) ? (sval >= 0) : (sval > 0);
            PlatformStatus st = PLAT_OK;
            float phys = ((float)sval / scale) / unit_k;
            if (!sign_ok || !write_f32_to_svc(svc, fm->pid, phys, &st))
            {
                r->err_code = YG_RES_OUT_OF_RANGE;
                r->err_detail = 4U;
            }
            else
            {
                r->out_val = (uint32_t)round_i32_scale(
                    YgLegacy_ReadParamF32Or(svc, fm->pid, false, 0.0f) * unit_k, scale);
            }
        }
    }
    else if (lid == 0x71U)
    {
        r->vtype = 2U;
        r->access = 3U;
        uint32_t nom_bps = 0U;
        uint32_t dat_bps = 0U;
        if (req_vtype != 2U)
        {
            r->err_code = YG_RES_BAD_FIELD;
            r->err_detail = 3U;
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
            r->err_code = YG_RES_OUT_OF_RANGE;
            r->err_detail = 4U;
        }
        else
        {
            r->out_val = raw_val;
        }
    }
    else if (lid == 0U || lid == 3U || lid == 4U || lid == 5U || lid == 10U || lid == 26U ||
             (lid >= 0x40U && lid <= 0x43U) || lid == 0x70U)
    {
        r->err_code = YG_RES_DENIED;
        r->err_detail = 2U;
    }
    else
    {
        r->err_code = YG_RES_UNSUPPORTED;
        r->err_detail = 1U;
    }
}

static void legacy_param_read(const DriveService *svc,
                              uint8_t lid,
                              bool is_saved_read,
                              const LegacyParamCtx *ctx,
                              const LegacyFloatMap *fm,
                              LegacyParamReply *r)
{
    if (is_saved_read && ctx->tel.state != AXIS_STATE_OFF && ctx->tel.state != AXIS_STATE_FAULT)
    {
        r->err_code = YG_RES_DENIED;
        r->err_detail = 5U;
        return;
    }
    if (fm != NULL)
    {
        float scale = 1.0f;
        float unit_k = 1.0f;
        legacy_fmap_scale_unit(fm, ctx->gear, ctx->spd_norm_den, &scale, &unit_k);
        r->access = fm->access;
        r->out_val = (uint32_t)round_i32_scale(
            YgLegacy_ReadParamF32Or(svc, fm->pid, is_saved_read, 0.0f) * unit_k, scale);
        return;
    }

    r->vtype = 2U;
    switch (lid)
    {
    case 0U:
        r->out_val = ctx->ram_rev;
        break;
    case 3U:
        r->out_val = YgLegacy_ReadParamU32Or(
            svc, (uint16_t)PARAM_ID_can_node_id, is_saved_read, YgExt_GetNodeId());
        break;
    case 4U:
        r->out_val = 1U;
        break;
    case 5U:
        r->out_val = ctx->pp;
        break;
    case 10U:
        r->vtype = 1U;
        r->out_val = (uint32_t)round_i32_scale(
            0.5f *
                (YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_motor_ld_h, is_saved_read, 0.0f) +
                 YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_motor_lq_h, is_saved_read, 0.0f)),
            1e9f);
        break;
    case 26U:
        r->vtype = 1U;
        r->out_val = 5U;
        break;
    case 0x40U:
        r->access = 5U;
        r->out_val = ctx->tel.elec_zero_q15;
        break;
    case 0x41U:
        r->access = 5U;
        r->out_val = ctx->tel.mech_zero_q15;
        break;
    case 0x42U:
        r->access = 5U;
        r->out_val = (ctx->tel.rotor_direction < 0) ? 1U : 0U;
        break;
    case 0x43U:
        r->access = 5U;
        r->out_val = ctx->tel.calib_ready;
        break;
    case 0x4DU:
        r->access = 3U;
        r->out_val = ctx->tel.calib_ready;
        break;
    case 0x70U:
        if (!ctx->idle_off && ctx->tel.state != AXIS_STATE_FAULT)
        {
            r->err_code = YG_RES_DENIED;
            r->err_detail = 5U;
        }
        else if (svc->read_coord_crc == NULL ||
                 !svc->read_coord_crc(svc->user_ctx, 0U, is_saved_read, &r->out_val))
        {
            r->err_code = YG_RES_FAILED;
            r->err_detail = 7U;
        }
        break;
    case 0x71U:
        r->access = 3U;
        r->out_val = pack_can_bitrate_0x71(
            YgLegacy_ReadParamU32Or(
                svc, (uint16_t)PARAM_ID_can_nominal_bps, is_saved_read, 1000000U),
            YgLegacy_ReadParamU32Or(svc, (uint16_t)PARAM_ID_can_data_bps, is_saved_read, 5000000U));
        break;
    default:
        r->err_code = YG_RES_UNSUPPORTED;
        r->err_detail = 1U;
        break;
    }
}

uint32_t YgLegacy_HandleParamCmd(const DriveService *svc,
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

    LegacyParamCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.ram_rev = 1U;
    if (svc->read_param_status != NULL)
    {
        svc->read_param_status(svc->user_ctx, 0U, &ctx.ram_rev, &ctx.saved_rev, &ctx.pflags);
    }
    svc->read_telemetry(svc->user_ctx, 0U, &ctx.tel);
    ctx.idle_off =
        (ctx.tel.state == AXIS_STATE_OFF && ctx.tel.pwm_actually_off != 0U && ctx.tel.fault_bits == 0U);

    if (req->message_type == YG_EXT_MSG_SAVE_PARAM || req->message_type == YG_EXT_MSG_RESTORE_DEF)
    {
        return legacy_param_commit_or_restore(svc, req, &ctx, rep);
    }

    uint8_t lid = d[0];
    ctx.gear = YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_load_trans_ratio, is_saved_read, 1.0f);
    if (ctx.gear < 1.0f)
    {
        ctx.gear = 1.0f;
    }
    ctx.pp = YgLegacy_ReadParamU32Or(svc, (uint16_t)PARAM_ID_motor_pole_pairs, is_saved_read, 7U);
    float flux = YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_motor_flux_wb, is_saved_read, 0.01f);
    float i_lim = YgLegacy_ReadParamF32Or(svc, (uint16_t)PARAM_ID_current_limit_a, is_saved_read, 7.0f);
    ctx.spd_norm_den =
        (1.5f * (float)ctx.pp * flux) * ctx.gear * ctx.gear * (i_lim > 0.1f ? i_lim : 1.0f);
    if (ctx.spd_norm_den < 1e-6f)
    {
        ctx.spd_norm_den = 1.0f;
    }

    const LegacyFloatMap *fm = find_legacy_fmap(lid);
    LegacyParamReply r = {1U, 1U, 0U, YG_RES_OK, 0U};
    if (is_write)
    {
        legacy_param_write(svc, d, &ctx, fm, &r);
    }
    else
    {
        legacy_param_read(svc, lid, is_saved_read, &ctx, fm, &r);
    }

    if (r.err_code != YG_RES_OK)
    {
        YgProtocol_WriteU16Le(rep + 0U, r.err_code);
        YgProtocol_WriteU16Le(rep + 2U, r.err_detail);
        return 4U;
    }
    if (svc->read_param_status != NULL)
    {
        svc->read_param_status(svc->user_ctx, 0U, &ctx.ram_rev, &ctx.saved_rev, &ctx.pflags);
    }
    YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
    YgProtocol_WriteU16Le(rep + 2U, 0U);
    rep[4] = lid;
    rep[5] = r.vtype;
    rep[6] = r.access;
    rep[7] = ctx.pflags;
    YgProtocol_WriteU32Le(rep + 8U, r.out_val);
    YgProtocol_WriteU32Le(rep + 12U, ctx.ram_rev);
    YgProtocol_WriteU32Le(rep + 16U, ctx.saved_rev);
    return 20U;
}

static uint32_t legacy_job_fill_status(const AxisTelemetry *tel,
                                       uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE])
{
    uint8_t phase = YG_LEGACY_JOB_PHASE_IN_PROGRESS;
    uint16_t detail = 0U;
    uint8_t effects = tel->last_comm_committed != 0U ? YG_LEGACY_JOB_EFFECT_COMMITTED
                                                     : YG_LEGACY_JOB_EFFECT_UNCOMMITTED;
    if (tel->comm_epoch == s_legacy_job_comm_epoch && tel->state == AXIS_STATE_OFF)
    {
        phase = YG_LEGACY_JOB_PHASE_IN_PROGRESS; /* 尚未被外环消费 */
        detail = 0x1000U;
    }
    else if (tel->state == AXIS_STATE_CALIBRATE ||
             tel->last_comm_result == (uint8_t)COMM_RES_RUNNING)
    {
        phase = YG_LEGACY_JOB_PHASE_IN_PROGRESS;
        detail = (s_legacy_job_kind == 1U) ? 0x1001U : (s_legacy_job_kind == 2U) ? 0x1002U : 0x1003U;
    }
    else if (tel->last_comm_result == (uint8_t)COMM_RES_SUCCEEDED)
    {
        phase = YG_LEGACY_JOB_PHASE_COMPLETED;
        effects = YG_LEGACY_JOB_EFFECT_COMMITTED;
    }
    else if (tel->last_comm_result == (uint8_t)COMM_RES_CANCELLED)
    {
        phase = YG_LEGACY_JOB_PHASE_CANCELLED;
    }
    else
    {
        phase = YG_LEGACY_JOB_PHASE_FAILED;
        detail = (tel->last_comm_result == (uint8_t)COMM_RES_SAVE_FAILED) ? 8U : 7U;
    }
    YgProtocol_WriteU16Le(rep + 0U, YG_RES_OK);
    YgProtocol_WriteU16Le(rep + 2U, detail);
    YgProtocol_WriteU32Le(rep + 4U, s_legacy_job_ticket);
    YgProtocol_WriteU16Le(rep + 8U, s_legacy_job_kind);
    rep[10] = phase;
    rep[11] = effects;
    return 12U;
}

uint32_t YgLegacy_HandleJobCmd(const DriveService *svc,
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
                return legacy_job_fill_status(&tel, rep);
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

    return legacy_job_fill_status(&tel, rep);
}

#else
typedef int proto_yg_legacy_param_job_unused_t;
#endif /* CFG_ENABLE_LEGACY_HOST_COMPAT */
