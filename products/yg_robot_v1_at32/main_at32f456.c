#include "axis_runtime.h"
#include "drive_service_bind.h"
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
 * - 仅负责静态装配单轴运行时、绑定 6 关节预设、注入芯片特有身份/OTA 回调与片上中断向量。
 * - 通用 DriveService 轴桥接复用 products/common/drive_service_bind.c，零重复胶水。
 */

static AxisRuntime g_axes[PRODUCT_AXIS_COUNT];

/* ─────────────────────────── 芯片特有身份与引导确认回调 ─────────────────────────── */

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

    DriveService service;
    DriveService_BindAxes(&service, g_axes);
    service.read_identity = svc_read_identity;
    service.confirm_boot_image = svc_confirm_boot_image;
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
