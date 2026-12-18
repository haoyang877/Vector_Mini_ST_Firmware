#include "axis_runtime.h"
#include "joint_presets.h"
#include "mcu_hal.h"
#include "protocol_port.h"
#include "at32f456_pins.h"
#include "device_identity.h"
#include "image_format.h"
#include "yg_esc_v1_at32f456.h"

#include <stddef.h>
#include <string.h>

/*
 * AT32F456 YG Robot v1 通用电机平台产品入口：
 * - 仅负责静态装配单轴运行时、绑定 6 关节预设、连接 DriveService 门面与片上中断向量。
 * - 零控制算法、零寄存器细节、零参数校验逻辑（全部收敛在 platform/ 正交积木内）。
 */

static AxisRuntime g_axes[PRODUCT_AXIS_COUNT];

/* ─────────────────────────── DriveService 协议门面桥接 ─────────────────────────── */

static bool svc_post_command(void *ctx, uint8_t axis, const AxisCommand *cmd)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_PostCommand(&axes[axis], cmd);
}

static void svc_read_telemetry(void *ctx, uint8_t axis, AxisTelemetry *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_ReadTelemetry(&axes[axis], out);
    }
}

static bool svc_read_freeze_frame(void *ctx, uint8_t axis, FaultFreezeFrame *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_ReadFreezeFrame(&axes[axis], out);
}

static void svc_read_diagnostics(void *ctx, uint8_t axis, bool reset_peaks, AxisDiagnostics *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_ReadDiagnostics(&axes[axis], reset_peaks, out);
    }
}

static PlatformStatus svc_scope_arm(void *ctx,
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

static PlatformStatus svc_scope_read(void *ctx,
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

static PlatformStatus svc_read_param(
    void *ctx, uint8_t axis, uint16_t param_id, ParamType *out_type, uint32_t *out_raw_bits)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_ReadParam(&axes[axis], param_id, out_type, out_raw_bits);
}

static PlatformStatus
svc_write_param(void *ctx, uint8_t axis, uint16_t param_id, ParamType type, uint32_t raw_bits)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_WriteParam(&axes[axis], param_id, type, raw_bits);
}

static PlatformStatus svc_save_user_params(void *ctx, uint8_t axis)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_SaveUserParams(&axes[axis]);
}

static PlatformStatus svc_restore_defaults(void *ctx, uint8_t axis)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_RestoreUserDefaults(&axes[axis]);
}

static PlatformStatus svc_read_saved_param(
    void *ctx, uint8_t axis, uint16_t param_id, ParamType *out_type, uint32_t *out_raw_bits)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    return Axis_ReadSavedParam(&axes[axis], param_id, out_type, out_raw_bits);
}

static void svc_read_param_status(
    void *ctx, uint8_t axis, uint32_t *out_rev, uint32_t *out_saved_rev, uint8_t *out_flags)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_ReadParamStatus(&axes[axis], out_rev, out_saved_rev, out_flags);
    }
}

static bool svc_read_coord_crc(void *ctx, uint8_t axis, bool saved_only, uint32_t *out_crc)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_ReadCoordinateCrc(&axes[axis], saved_only, out_crc);
}

#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
static uint16_t svc_cyclic_control(void *ctx,
                                   uint8_t axis,
                                   uint8_t operation,
                                   uint32_t session,
                                   const CyclicMitGains *gains,
                                   CyclicStatusSnap *out_status)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis >= PRODUCT_AXIS_COUNT)
    {
        return 5U;
    }
    return Axis_CyclicControl(&axes[axis], operation, session, gains, out_status);
}

static void svc_cyclic_sync(void *ctx, uint8_t axis, uint32_t session, uint32_t master_ms)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_CyclicSync(&axes[axis], session, master_ms);
    }
}

static void svc_cyclic_point(void *ctx, uint8_t axis, const CyclicBroadcastPoint *point)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (axis < PRODUCT_AXIS_COUNT)
    {
        Axis_CyclicPoint(&axes[axis], point);
    }
}

static bool svc_cyclic_pop_feedback(void *ctx, uint8_t axis, CyclicMitFeedbackFrame *out_fb)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return axis < PRODUCT_AXIS_COUNT && Axis_CyclicPopFeedback(&axes[axis], out_fb);
}
#endif

static PlatformStatus svc_request_bootloader(void *ctx, uint8_t axis, uint32_t arg)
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

static void svc_read_identity(void *ctx, DeviceIdentityInfo *out)
{
    (void)ctx;
    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    McuAt32_ReadUid(out->uid);
    out->product_id = TARGET_PRODUCT;
    out->hardware_revision = (uint16_t)TARGET_HARDWARE;
    out->boot_api = (uint16_t)TARGET_BOOT_API;
    out->app_version = TARGET_APP_VERSION;
    out->boot_version = TARGET_LOADER_VERSION;
    out->image_crc32 = McuAt32_ReadImageCrc32();
    out->boot_state = McuAt32_GetBootState();
    out->profile_magic = YGI_PROFILE;

    uint8_t id_raw[DEVICE_IDENTITY_RECORD_BYTES];
    memcpy(id_raw, (const void *)(uintptr_t)TARGET_IDENTITY_BASE, sizeof(id_raw));
    DeviceIdentity prod_id;
    if (DeviceIdentity_Decode(id_raw, &prod_id))
    {
        memcpy(out->sn, prod_id.sn, sizeof(out->sn));
        out->motor_type = prod_id.motor_type;
        out->sn_valid = true;
    }

    static const uint32_t s_layout[8] = {
        TARGET_MCU,
        TARGET_LAYOUT,
        TARGET_PARAM_ABI,
        TARGET_SCHEMA,
        TARGET_APP_BASE,
        TARGET_APP_BYTES,
        TARGET_LOADER_BYTES,
        TARGET_IDENTITY_BASE,
    };
    memcpy(out->target_layout, s_layout, sizeof(s_layout));
}

static bool svc_confirm_boot_image(void *ctx, uint32_t version, uint32_t crc32)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    if (!Axis_IsSafeForFlash(&axes[0]))
    {
        return false;
    }
    return McuAt32_ConfirmAppImage(version, crc32);
}

/* ─────────────────────────── Cortex-M4F 实机中断向量桥接 ─────────────────────────── */

PLAT_FAST_FUNC void ADC1_2_IRQHandler(void)
{
    if (McuAt32_AdcCompleteFast())
    {
        Axis_FastTick20kHz(&g_axes[0]);
    }
}

void PendSV_Handler(void)
{
    Axis_ControlTickOuter(&g_axes[0]);
}

PLAT_FAST_FUNC void TMR6_DAC_GLOBAL_IRQHandler(void)
{
    McuAt32_OnTmr6Irq();
}

PLAT_FAST_FUNC void SysTick_Handler(void)
{
    McuAt32_OnSysTick();
}

void CAN1_RX_IRQHandler(void)
{
    McuAt32_OnCanRxIrq();
}

void NMI_Handler(void)
{
    McuAt32_EmergencyHalt();
}

void HardFault_Handler(void)
{
    McuAt32_EmergencyHalt();
}

void MemManage_Handler(void)
{
    McuAt32_EmergencyHalt();
}

void BusFault_Handler(void)
{
    McuAt32_EmergencyHalt();
}

void UsageFault_Handler(void)
{
    McuAt32_EmergencyHalt();
}

/* ─────────────────────────── 产品主入口（Service 域） ─────────────────────────── */

static void update_status_led(const AxisRuntime *axis, uint32_t now_ms)
{
    AxisTelemetry tel;
    Axis_ReadTelemetry(axis, &tel);
    if (tel.state == AXIS_STATE_FAULT)
    {
        Mcu_StatusLedSet(3U); /* 红灯常亮 */
    }
    else if (tel.state == AXIS_STATE_CALIBRATE || tel.state == AXIS_STATE_BOOTLOAD)
    {
        Mcu_StatusLedSet(((now_ms / 150U) & 1U) != 0U ? 4U : 0U); /* 红蓝快闪 */
    }
    else if (tel.state == AXIS_STATE_RUN)
    {
        Mcu_StatusLedSet(1U); /* 蓝灯常亮 */
    }
    else
    {
        Mcu_StatusLedSet(((now_ms / 500U) & 1U) != 0U ? 1U : 0U); /* 待机蓝灯慢闪 */
    }
}

int main(void)
{
    if (Mcu_Init() != PLAT_OK)
    {
        McuAt32_EmergencyHalt();
    }

    const AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = PRODUCT_PWM_FREQ_HZ,
        .outer_freq_hz = PRODUCT_OUTER_FREQ_HZ,
        .rotor_sensor = PRODUCT_ROTOR_SENSOR,
        .output_sensor = PRODUCT_OUTPUT_SENSOR,
        .default_fusion_mode = PRODUCT_FUSION_MODE,
        .preset_fn = YgRobotV1_ApplyJointPreset,
        .spi_profile = SensorFusion_GetMt6835Profile(),
    };
    (void)Axis_Init(&g_axes[0], &opt);

    (void)Mcu_CanConfigure(
        0U, g_axes[0].param_store.ram.can_nominal_bps, g_axes[0].param_store.ram.can_data_bps);

    const DriveService service = {
        .axis_count = PRODUCT_AXIS_COUNT,
        .user_ctx = g_axes,
        .post_command = svc_post_command,
        .read_telemetry = svc_read_telemetry,
        .read_freeze_frame = svc_read_freeze_frame,
        .read_param = svc_read_param,
        .write_param = svc_write_param,
        .save_user_params = svc_save_user_params,
        .restore_defaults = svc_restore_defaults,
        .request_bootloader = svc_request_bootloader,
        .read_identity = svc_read_identity,
        .confirm_boot_image = svc_confirm_boot_image,
        .read_diagnostics = svc_read_diagnostics,
        .scope_arm = svc_scope_arm,
        .scope_read = svc_scope_read,
        .read_saved_param = svc_read_saved_param,
        .read_param_status = svc_read_param_status,
        .read_coord_crc = svc_read_coord_crc,
#if defined(CFG_ENABLE_LEGACY_HOST_COMPAT) && CFG_ENABLE_LEGACY_HOST_COMPAT
        .cyclic_control = svc_cyclic_control,
        .cyclic_sync = svc_cyclic_sync,
        .cyclic_point = svc_cyclic_point,
        .cyclic_pop_feedback = svc_cyclic_pop_feedback,
#endif
    };
    const ProtocolBusLink link = {
        .bus_index = 0U,
        .pop_rx = Mcu_CanPopRx,
        .push_tx = Mcu_CanPushTx,
    };
    (void)Protocol_Init(&service, &link, (uint8_t)g_axes[0].param_store.ram.can_node_id);

    Mcu_StartIrqs();

    for (;;)
    {
        uint32_t now_ms = Mcu_TimeMs();
        Axis_ServicePoll(&g_axes[0]);
        Protocol_Poll(&service, &link, now_ms);
        Mcu_CanPollRecovery(0U);
        update_status_led(&g_axes[0], now_ms);
    }
}
