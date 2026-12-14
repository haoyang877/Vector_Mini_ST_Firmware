#include "app.h"

#include "app_protocol.h"
#include "motor_axis.h"
#include "motor_state_machine.h"
#include "yg_protocol.h"

#include "boot_hw.h"
#include "bsp_system.h"
#include "device_identity.h"
#include "yg_protocol_common.h"
#include <string.h>

#include "application_config.h"
#include "board_config.h"
#include "can_bitrate.h"
#if defined(YG_APP_LOADER_IMAGE) && YG_APP_LOADER_IMAGE
#include "loader_target.h"
#elif APP_USE_BRINGUP_TARGET_PROFILE
#include "at32f456_bringup.h"
#else
#include "vector_mini_st_g431.h"
#endif

/* 应用组合层：前台组织通信、标定发布与 Loader 事务。 */
#if defined(__CC_ARM) && defined(BSP_TARGET_OPTIMIZE_FOR_TIME) && BSP_TARGET_OPTIMIZE_FOR_TIME
#pragma O2
#pragma Ospace
#endif

static void update_identity_info_page(void *context)
{
    AppContext *app = context;
    uint8_t payload[DEVICE_IDENTITY_INFO_BYTES];
    uint8_t boot_state = 0U;
#if defined(YG_APP_LOADER_IMAGE) && YG_APP_LOADER_IMAGE
    boot_state = BootHw_IsConfirmed() ? 1U : 2U;
#endif
    DeviceIdentity_EncodeInfo(&app->identity,
                              app->axis.configuration.device.node_id,
                              1U,
                              boot_state,
                              BootHw_ImageCrc32(),
                              payload);
    (void)Protocol_SetInfoPage(&app->endpoint, 1U, payload);
}

static bool configure_protocol_device_info(AppContext *app)
{
    ProtocolInfo info = {.product_id = TARGET_PRODUCT,
                         .hardware_revision = TARGET_HARDWARE,
                         .application_version = TARGET_APP_VERSION,
                         .boot_version = TARGET_LOADER_VERSION,
                         .boot_api = TARGET_BOOT_API};
    ProtocolCaps caps = {
        .default_watchdog_ms = PROTOCOL_MOTION_LEASE_MS,
        .max_watchdog_ms = PROTOCOL_MOTION_LEASE_MS,
        .features = PROTOCOL_FEATURE_LEAN_V2 | PROTOCOL_FEATURE_OUTPUT_COORDINATES |
                    PROTOCOL_FEATURE_MOTOR_AXIS_SPEED | PROTOCOL_FEATURE_HOST_POSITION_SESSION |
                    PROTOCOL_FEATURE_MOTION_LEASE | PROTOCOL_FEATURE_PARAMETER_SERVICE,
        .supported_modes = (1U << 1) | (1U << 2) | (1U << 3) | (1U << 6) | (1U << 9) | (1U << 10),
        .max_full_frame = YG_PROTOCOL_MAX_FRAME_SIZE,
        .max_block_data = YG_PROTOCOL_MAX_PAYLOAD_SIZE};
    if (app->protocol.hardware_check.handle != NULL)
    {
        caps.features |= PROTOCOL_FEATURE_HARDWARE_CHECK | PROTOCOL_FEATURE_PHASE_RESISTANCE;
    }
    uint8_t target_payload[DEVICE_IDENTITY_INFO_BYTES];
    uint8_t identity_record[DEVICE_IDENTITY_RECORD_BYTES];
    const uint32_t target_desc[8] = {TARGET_MCU,
                                     TARGET_LAYOUT,
                                     TARGET_PARAM_ABI,
                                     TARGET_SCHEMA,
                                     TARGET_APP_BASE,
                                     TARGET_APP_BYTES,
                                     TARGET_LOADER_BYTES,
                                     TARGET_IDENTITY_BASE};
#if !defined(YG_APP_LOADER_IMAGE) || !YG_APP_LOADER_IMAGE
    info.boot_api = 0U;
    info.boot_version = 0U;
#endif
    if (BspSystem_ReadIdentity(identity_record) == BSP_OK)
    {
        (void)DeviceIdentity_Decode(identity_record, &app->identity);
    }
    for (uint32_t i = 0U; i < 8U; ++i)
    {
        YgProtocol_WriteU32Le(target_payload + i * 4U, target_desc[i]);
    }
    update_identity_info_page(app);
    return BspSystem_ReadUid(info.uid) == BSP_OK &&
           Protocol_SetInfo(&app->endpoint, &info, &caps) &&
           Protocol_SetInfoPage(&app->endpoint, 2U, target_payload);
}

void App_Init(AppContext *app)
{
    if (app->initialized)
    {
        return;
    }
    app->initialized = true;
    MotorAxis_Init(&app->axis);
    AppProtocol_Init(&app->protocol, &app->endpoint, &app->axis);
    app->communication_ready =
        Protocol_Init(&app->endpoint, app->axis.configuration.device.node_id);
#if BSP_ENABLED_CAN_BITRATE_CONFIG
    if (app->communication_ready &&
        app->axis.configuration.device.can_bitrate_profile != CAN_BITRATE_DEFAULT_PROFILE)
    {
        app->communication_ready =
            BspCan_ConfigureBitrate(app->axis.configuration.device.can_bitrate_profile);
    }
#endif
    if (app->communication_ready)
    {
        app->communication_ready = configure_protocol_device_info(app);
    }
#if defined(YG_APP_LOADER_IMAGE) && YG_APP_LOADER_IMAGE
    app->loader = (AppLoader){.state_machine = &app->axis.state_machine,
                              .endpoint = &app->endpoint,
                              .communication_ready = &app->communication_ready,
                              .node_id = &app->axis.configuration.device.node_id,
                              .publish_identity = update_identity_info_page,
                              .identity_context = app};
    if (app->communication_ready)
    {
        AppLoader_Init(&app->loader);
    }
#endif
    if (!app->communication_ready)
    {
        app->axis.hardware->power.disable();
    }
}

void App_Start(AppContext *app)
{
    if (app->communication_ready)
    {
        app->communication_ready = Protocol_Start(&app->endpoint);
    }
    if (!app->communication_ready)
    {
        app->axis.hardware->power.disable();
    }
}

void App_Process(AppContext *app)
{
    MotorCalibration_ProcessPublication(&app->axis.calibration);
    Protocol_Process(&app->endpoint, BspSystem_TimeMs());
#if defined(YG_APP_LOADER_IMAGE) && YG_APP_LOADER_IMAGE
    AppLoader_Process(&app->loader, BspSystem_TimeMs());
#endif
}
