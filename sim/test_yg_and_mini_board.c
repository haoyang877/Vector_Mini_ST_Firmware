#include "axis_runtime.h"
#include "math_fast.h"
#include "mcu_hal.h"
#include "motor_presets.h"
#include "plant_pmsm.h"
#include "protocol_port.h"

#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool svc_post_cmd(void *ctx, uint8_t axis, const AxisCommand *cmd)
{
    return Axis_PostCommand(&((AxisRuntime *)ctx)[axis], cmd);
}

static void svc_read_tel(void *ctx, uint8_t axis, AxisTelemetry *out)
{
    Axis_ReadTelemetry(&((AxisRuntime *)ctx)[axis], out);
}

static bool svc_read_freeze(void *ctx, uint8_t axis, FaultFreezeFrame *out)
{
    return Axis_ReadFreezeFrame(&((AxisRuntime *)ctx)[axis], out);
}

static PlatformStatus
svc_read_param(void *ctx, uint8_t axis, uint16_t id, ParamType *type, uint32_t *raw)
{
    return Axis_ReadParam(&((AxisRuntime *)ctx)[axis], id, type, raw);
}

static PlatformStatus
svc_write_param(void *ctx, uint8_t axis, uint16_t id, ParamType type, uint32_t raw)
{
    return Axis_WriteParam(&((AxisRuntime *)ctx)[axis], id, type, raw);
}

static PlatformStatus svc_save(void *ctx, uint8_t axis)
{
    return Axis_SaveUserParams(&((AxisRuntime *)ctx)[axis]);
}

static PlatformStatus svc_restore(void *ctx, uint8_t axis)
{
    return Axis_RestoreUserDefaults(&((AxisRuntime *)ctx)[axis]);
}

static PlatformStatus svc_boot(void *ctx, uint8_t axis, uint32_t arg)
{
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_ENTER_BOOTLOAD;
    cmd.payload.commissioning.task_arg = arg;
    return Axis_PostCommand(&((AxisRuntime *)ctx)[axis], &cmd) ? PLAT_OK : PLAT_ERR_BUSY;
}

int main(void)
{
    SimMcu_ResetAll();
    const BoardSpec *board = Board_GetSpec();
    /* 确认本次链接的是 mini_g431_v1 小功率板（12 A 硬红线，无母线电流采样，无电机 NTC） */
    assert(board->board_id == 0x0102U);
    assert(fabsf(board->abs_max_phase_current_a - 12.0f) < 1e-4f);
    assert(!board->has_ibus_sense && !board->has_motor_temp);

    static AxisRuntime axis;
    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = VectorMiniG431_ApplyPreset,
        .spi_profile = SensorFusion_GetTle5012Profile(),
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    /* 验证 Vector Mini G431 默认 CAN 位时序对齐现役 500K/2M Loader 契约 */
    assert(axis.param_store.ram.can_nominal_bps == 500000U);
    assert(axis.param_store.ram.can_data_bps == 2000000U);

    /* 验证小功率板自动把大电流请求 (50 A) 硬钳位到 12 A，防止误参数炸板 */
    float big_i = 50.0f;
    uint32_t big_bits = 0U;
    memcpy(&big_bits, &big_i, 4U);
    assert(Axis_WriteParam(&axis, 0x0501U, PARAM_TYPE_F32, big_bits) == PLAT_OK);

    DriveService svc = {
        .axis_count = 1U,
        .user_ctx = &axis,
        .post_command = svc_post_cmd,
        .read_telemetry = svc_read_tel,
        .read_freeze_frame = svc_read_freeze,
        .read_param = svc_read_param,
        .write_param = svc_write_param,
        .save_user_params = svc_save,
        .restore_defaults = svc_restore,
        .request_bootloader = svc_boot,
    };
    ProtocolBusLink link = {.bus_index = 0U, .pop_rx = Mcu_CanPopRx, .push_tx = Mcu_CanPushTx};
    assert(Protocol_Init(&svc, &link, 3U) == PLAT_OK);

    /* 通过可插拔 YG v2 协议读取 0x0501 参数，确认回读结果为 12.0 A */
    CanFrame rx;
    memset(&rx, 0, sizeof(rx));
    rx.id = 0x303U;
    rx.dlc = 8U;
    rx.data[0] = 0x10U; /* 读参数 */
    rx.data[1] = 0x00U; /* axis 0 */
    rx.data[2] = 0x01U; /* 0x0501 LE */
    rx.data[3] = 0x05U;
    SimMcu_PushCanRx(0U, &rx);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());

    CanFrame tx;
    assert(SimMcu_PopCanTx(0U, &tx) && tx.id == 0x383U && tx.data[2] == (uint8_t)PLAT_OK);
    uint32_t read_bits = (uint32_t)tx.data[4] | ((uint32_t)tx.data[5] << 8U) |
                         ((uint32_t)tx.data[6] << 16U) | ((uint32_t)tx.data[7] << 24U);
    float read_i = 0.0f;
    memcpy(&read_i, &read_bits, 4U);
    assert(fabsf(read_i - 12.0f) < 1e-4f);

    /* 验证通过 YG v2 下发速度目标 10 rad/s 闭环跟踪（核心代码 0 行改动完成换板+换协议） */
    for (unsigned t = 0U; t < 100U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
    }
    float spd_target = 10.0f;
    uint32_t spd_bits = 0U;
    memcpy(&spd_bits, &spd_target, 4U);
    memset(&rx, 0, sizeof(rx));
    rx.id = 0x303U;
    rx.dlc = 8U;
    rx.data[0] = 0x01U; /* 设目标 */
    rx.data[1] = 0x00U;
    rx.data[2] = (uint8_t)CTRL_MODE_SPEED;
    rx.data[3] = 0x00U;
    memcpy(&rx.data[4], &spd_bits, 4U);
    SimMcu_PushCanRx(0U, &rx);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());
    assert(SimMcu_PopCanTx(0U, &tx) && tx.data[2] == (uint8_t)PLAT_OK);

    for (unsigned t = 0U; t < 9000U; ++t)
    {
        SimMcu_StepPhysics(0U, axis.fast_dt_s);
        Axis_FastTick20kHz(&axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(&axis);
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(&axis);
        }
    }
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert(fabsf(tel.joint_vel_rad_s - 10.0f) < 0.4f);

    puts(
        "[PASS] Mini G431 board (12A hard clamp, TLE5012B 15b, 500K/2M preset) + YG v2 closed-loop "
        "test");
    return 0;
}
