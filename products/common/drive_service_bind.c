#include "drive_service_bind.h"

#include <stddef.h>
#include <string.h>

#ifndef PRODUCT_AXIS_COUNT
#define PRODUCT_AXIS_COUNT 1U
#endif

#ifndef CFG_ENABLE_LEGACY_HOST_COMPAT
#define CFG_ENABLE_LEGACY_HOST_COMPAT 0
#endif

#ifndef CFG_ENABLE_CYCLIC_STREAM
#define CFG_ENABLE_CYCLIC_STREAM 0
#endif

static PLAT_COLD_FUNC bool svc_post_command(void *ctx, uint8_t axis, const AxisCommand *cmd)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_PostCommand(&axes[axis], cmd);
}

static PLAT_COLD_FUNC void svc_read_telemetry(void *ctx, uint8_t axis, AxisTelemetry *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_ReadTelemetry(&axes[axis], out);
    }
}

static PLAT_COLD_FUNC bool svc_read_freeze_frame(void *ctx, uint8_t axis, FaultFreezeFrame *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_ReadFreezeFrame(&axes[axis], out);
}

static PLAT_COLD_FUNC void
svc_read_diagnostics(void *ctx, uint8_t axis, bool reset_peaks, AxisDiagnostics *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_ReadDiagnostics(&axes[axis], reset_peaks, out);
    }
}

static PLAT_COLD_FUNC PlatformStatus svc_scope_arm(void *ctx,
                                                   uint8_t axis,
                                                   uint8_t trigger_mode,
                                                   uint16_t decim,
                                                   uint16_t count,
                                                   int16_t trigger_ma,
                                                   AxisScopeStatus *out_status)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_ScopeArm(&axes[axis], trigger_mode, decim, count, trigger_ma, out_status);
}

static PLAT_COLD_FUNC PlatformStatus svc_scope_read(void *ctx,
                                                    uint8_t axis,
                                                    uint16_t start_idx,
                                                    uint8_t max_count,
                                                    ScopeSample *out_samples,
                                                    uint8_t *out_count,
                                                    AxisScopeStatus *out_status)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_ScopeRead(&axes[axis], start_idx, max_count, out_samples, out_count, out_status);
}

static PLAT_COLD_FUNC PlatformStatus svc_read_param(
    void *ctx, uint8_t axis, uint16_t param_id, ParamType *out_type, uint32_t *out_raw_bits)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_ReadParam(&axes[axis], param_id, out_type, out_raw_bits);
}

static PLAT_COLD_FUNC PlatformStatus
svc_write_param(void *ctx, uint8_t axis, uint16_t param_id, ParamType type, uint32_t raw_bits)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_WriteParam(&axes[axis], param_id, type, raw_bits);
}

static PLAT_COLD_FUNC PlatformStatus svc_save_user_params(void *ctx, uint8_t axis)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_SaveUserParams(&axes[axis]);
}

static PLAT_COLD_FUNC PlatformStatus svc_restore_defaults(void *ctx, uint8_t axis)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_RestoreUserDefaults(&axes[axis]);
}

static PLAT_COLD_FUNC PlatformStatus svc_request_bootloader(void *ctx, uint8_t axis, uint32_t arg)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_ENTER_BOOTLOAD;
    cmd.payload.commissioning.task_arg = arg;
    return Axis_PostCommand(&axes[axis], &cmd) ? PLAT_OK : PLAT_ERR_BUSY;
}

#if CFG_ENABLE_LEGACY_HOST_COMPAT
static PLAT_COLD_FUNC PlatformStatus svc_read_saved_param(
    void *ctx, uint8_t axis, uint16_t param_id, ParamType *out_type, uint32_t *out_raw_bits)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_ReadSavedParam(&axes[axis], param_id, out_type, out_raw_bits);
}

static PLAT_COLD_FUNC void svc_read_param_status(
    void *ctx, uint8_t axis, uint32_t *out_rev, uint32_t *out_saved_rev, uint8_t *out_flags)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_ReadParamStatus(&axes[axis], out_rev, out_saved_rev, out_flags);
    }
}

static PLAT_COLD_FUNC bool
svc_read_coord_crc(void *ctx, uint8_t axis, bool saved_only, uint32_t *out_crc)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_ReadCoordinateCrc(&axes[axis], saved_only, out_crc);
}
#endif

#if CFG_ENABLE_CYCLIC_STREAM
static PLAT_COLD_FUNC CyclicCtrlResult svc_cyclic_control(void *ctx,
                                                          uint8_t axis,
                                                          uint8_t operation,
                                                          uint32_t session,
                                                          const CyclicMitGains *gains,
                                                          CyclicStatusSnap *out_status)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return CYCLIC_RES_DENIED;
    }
    return Axis_CyclicControl(&axes[axis], operation, session, gains, out_status);
}

static PLAT_COLD_FUNC void
svc_cyclic_sync(void *ctx, uint8_t axis, uint32_t session, uint32_t master_ms)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_CyclicSync(&axes[axis], session, master_ms);
    }
}

static PLAT_COLD_FUNC void
svc_cyclic_point(void *ctx, uint8_t axis, const CyclicBroadcastPoint *point)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_CyclicPoint(&axes[axis], point);
    }
}

static PLAT_COLD_FUNC bool
svc_cyclic_pop_feedback(void *ctx, uint8_t axis, CyclicMitFeedbackFrame *out_fb)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_CyclicPopFeedback(&axes[axis], out_fb);
}
#endif

static const DriveService k_default_axis_service = {
    .axis_count = PRODUCT_AXIS_COUNT,
    .post_command = svc_post_command,
    .read_telemetry = svc_read_telemetry,
    .read_freeze_frame = svc_read_freeze_frame,
    .read_param = svc_read_param,
    .write_param = svc_write_param,
    .save_user_params = svc_save_user_params,
    .restore_defaults = svc_restore_defaults,
    .request_bootloader = svc_request_bootloader,
    .read_diagnostics = svc_read_diagnostics,
    .scope_arm = svc_scope_arm,
    .scope_read = svc_scope_read,
#if CFG_ENABLE_LEGACY_HOST_COMPAT
    .read_saved_param = svc_read_saved_param,
    .read_param_status = svc_read_param_status,
    .read_coord_crc = svc_read_coord_crc,
#endif
#if CFG_ENABLE_CYCLIC_STREAM
    .cyclic_control = svc_cyclic_control,
    .cyclic_sync = svc_cyclic_sync,
    .cyclic_point = svc_cyclic_point,
    .cyclic_pop_feedback = svc_cyclic_pop_feedback,
#endif
};

PLAT_COLD_FUNC void DriveService_BindAxes(DriveService *svc, AxisRuntime *axes)
{
    if (svc == NULL)
    {
        return;
    }
    *svc = k_default_axis_service;
    svc->user_ctx = axes;
}
