#include "axis_runtime.h"
#include "protocol_port.h"
#include "math_fast.h"
#include "mcu_hal.h"
#include "plant_pmsm.h"

#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 将双轴 AxisRuntime 适配成协议层唯一可见的 DriveService 门面 */
static bool svc_post_cmd(void *ctx, uint8_t axis, const AxisCommand *cmd)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return Axis_PostCommand(&axes[axis], cmd);
}

static void svc_read_tel(void *ctx, uint8_t axis, AxisTelemetry *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    Axis_ReadTelemetry(&axes[axis], out);
}

static bool svc_read_freeze(void *ctx, uint8_t axis, FaultFreezeFrame *out)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return Axis_ReadFreezeFrame(&axes[axis], out);
}

static PlatformStatus
svc_read_param(void *ctx, uint8_t axis, uint16_t id, ParamType *type, uint32_t *raw)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return Axis_ReadParam(&axes[axis], id, type, raw);
}

static PlatformStatus
svc_write_param(void *ctx, uint8_t axis, uint16_t id, ParamType type, uint32_t raw)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return Axis_WriteParam(&axes[axis], id, type, raw);
}

static PlatformStatus svc_save(void *ctx, uint8_t axis)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return Axis_SaveUserParams(&axes[axis]);
}

static PlatformStatus svc_restore(void *ctx, uint8_t axis)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    return Axis_RestoreUserDefaults(&axes[axis]);
}

static PlatformStatus svc_boot(void *ctx, uint8_t axis, uint32_t arg)
{
    AxisRuntime *axes = (AxisRuntime *)ctx;
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_ENTER_BOOTLOAD;
    cmd.payload.commissioning.task_arg = arg;
    return Axis_PostCommand(&axes[axis], &cmd) ? PLAT_OK : PLAT_ERR_BUSY;
}

static uint32_t f32_to_bits(float v)
{
    uint32_t b = 0U;
    memcpy(&b, &v, 4U);
    return b;
}

static float bits_to_f32(uint32_t b)
{
    float v = 0.0f;
    memcpy(&v, &b, 4U);
    return v;
}

static void run_sim_ticks(AxisRuntime *axes, uint8_t count, unsigned fast_ticks)
{
    for (unsigned t = 0U; t < fast_ticks; ++t)
    {
        for (uint8_t a = 0U; a < count; ++a)
        {
            SimMcu_StepPhysics(a, axes[a].fast_dt_s);
            Axis_FastTick20kHz(&axes[a]);
            if (SimMcu_ConsumeOuterIrq(a))
            {
                Axis_ControlTickOuter(&axes[a]);
            }
        }
        if ((t % 20U) == 19U)
        {
            SimMcu_AdvanceTimeMs(1U);
            for (uint8_t a = 0U; a < count; ++a)
            {
                Axis_ServicePoll(&axes[a]);
            }
        }
    }
}

static void test_1_param_store_tlv_ab_and_xip_calib(void)
{
    SimMcu_ResetAll();
    const BoardSpec *board = Board_GetSpec();
    ParamStoreContext store;
    MotorConfig cfg;
    SensorCalibView calib;

    /* 1. 写入包含 1024 点 LUT 的 Page A 出厂标定区，验证 XIP 零 RAM 拷贝直读 */
    struct
    {
        FactoryCalibBlobHeader hdr;
        int16_t lut[1024];
    } blob;
    memset(&blob, 0, sizeof(blob));
    blob.hdr.magic = FACTORY_CALIB_MAGIC;
    blob.hdr.version = FACTORY_CALIB_VERSION;
    blob.hdr.elec_zero_q15 = 1234U;
    blob.hdr.rotor_direction = 1;
    blob.hdr.calib_flags = SENSOR_CALIB_FLAG_ROTOR_LUT | SENSOR_CALIB_FLAG_ELEC_ZERO;
    blob.hdr.hall_sin_offset = 2048.0f;
    blob.hdr.hall_cos_offset = 2048.0f;
    blob.hdr.hall_sin_amp = 1200.0f;
    blob.hdr.hall_cos_amp = 1200.0f;
    blob.hdr.output_direction = 1;
    blob.hdr.rotor_lut_count = 1024U;
    for (int i = 0; i < 1024; ++i)
    {
        blob.lut[i] = (int16_t)(i - 512);
    }
    blob.hdr.crc32 = 0U;
    blob.hdr.crc32 = MathFast_Crc32(&blob, sizeof(blob));

    /* 校验分段 CRC 与 ParamStore_SaveFactoryCalib 一致性 */
    assert(ParamStore_LoadAll(&store, 0U, board, NULL, &cfg, &calib) == PLAT_OK);
    assert(ParamStore_SaveFactoryCalib(&store, 0U, &blob, sizeof(blob), &calib) == PLAT_OK);
    assert(calib.rotor_lut_q15_xip != NULL);
    assert(calib.elec_zero_q15 == 1234U);
    assert(SensorFusion_LinearizeQ15(&calib, 0U) == (uint16_t)(0 - 512));

    /* 2. 板级安全硬钳位：尝试写入 100 A 必须自动被钳位到 BoardSpec.abs_max_phase_current_a */
    bool recompute = false;
    assert(ParamStore_Write(&store,
                            board,
                            0x0501U,
                            PARAM_TYPE_F32,
                            f32_to_bits(100.0f),
                            AXIS_STATE_OFF,
                            &recompute) == PLAT_OK);
    ParamType pt;
    uint32_t raw;
    assert(ParamStore_Read(&store, 0x0501U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - board->abs_max_phase_current_a) < 1e-4f);

    /* 3. 权限隔离：运行态拒绝 RW_IDLE (0x0201 极对数)，允许 RW_LIVE (0x0406 speed_kp) */
    assert(ParamStore_Write(&store, board, 0x0201U, PARAM_TYPE_U32, 14U, AXIS_STATE_RUN, NULL) ==
           PLAT_ERR_DENIED_STATE);
    assert(ParamStore_Write(
               &store, board, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.15f), AXIS_STATE_RUN, NULL) ==
           PLAT_OK);

    /* 4. A/B 双页交替保存 + 写半截断电回滚验证 */
    assert(ParamStore_SaveUser(&store, 0U) == PLAT_OK); /* seq=1 -> Page B1 */
    assert(store.active_sequence == 1U);

    assert(ParamStore_Write(
               &store, board, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.25f), AXIS_STATE_OFF, NULL) ==
           PLAT_OK);
    assert(ParamStore_SaveUser(&store, 0U) == PLAT_OK); /* seq=2 -> Page B2 */
    assert(store.active_sequence == 2U);

    /* 注入写半截断电故障，尝试写 seq=3（写往 Page B1，失败且半损坏） */
    assert(ParamStore_Write(
               &store, board, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.99f), AXIS_STATE_OFF, NULL) ==
           PLAT_OK);
    SimMcu_InjectFlashWriteFail(true);
    assert(ParamStore_SaveUser(&store, 0U) == PLAT_ERR_IO);
    SimMcu_InjectFlashWriteFail(false);

    /* 模拟重启重新装载：必须自动回滚到完整的 seq=2 (speed_kp=0.25)，且 Page A 标定丝毫无损！ */
    ParamStoreContext rebooted;
    SensorCalibView reboot_calib;
    assert(ParamStore_LoadAll(&rebooted, 0U, board, NULL, &cfg, &reboot_calib) == PLAT_OK);
    assert(rebooted.active_sequence == 2U);
    assert(ParamStore_Read(&rebooted, 0x0406U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - 0.25f) < 1e-5f);
    assert(reboot_calib.elec_zero_q15 == 1234U);
    assert(reboot_calib.rotor_lut_q15_xip != NULL);

    /* 恢复默认调参：只重置用户调参，绝不破坏 Page A 出厂标定 */
    assert(ParamStore_RestoreDefaults(&rebooted, board, NULL, &cfg) == PLAT_OK);
    assert(ParamStore_Read(&rebooted, 0x0406U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - 0.08f) < 1e-5f);
    assert(rebooted.factory_calib_valid);
    puts("[PASS] Test 1: 8B-TLV A/B power-cut rollback, BoardSpec clamping, permissions, Page A "
         "XIP LUT");
}

static void test_2_dual_encoder_multiturn_fusion(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->gear_ratio = 10.0f;
    /* 将输出轴放在第 3 个电机整圈中间（joint_pos = 2.15 rad => rotor = 21.5 rad = 3.42 turns） */
    p->rotor_angle_rad = 21.5f;

    /* 预写 Page A 输出轴 Hall 标定 */
    FactoryCalibBlobHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = FACTORY_CALIB_MAGIC;
    hdr.version = FACTORY_CALIB_VERSION;
    hdr.rotor_direction = 1;
    hdr.calib_flags = SENSOR_CALIB_FLAG_DUAL_ALIGNED | SENSOR_CALIB_FLAG_ELEC_ZERO;
    hdr.hall_sin_offset = 2048.0f;
    hdr.hall_cos_offset = 2048.0f;
    hdr.hall_sin_amp = 1200.0f;
    hdr.hall_cos_amp = 1200.0f;
    hdr.output_direction = 1;
    hdr.crc32 = 0U;
    hdr.crc32 = MathFast_Crc32(&hdr, sizeof(hdr));
    assert(Mcu_FlashErasePage(Mcu_FlashGetLayout()->factory_page_addr) == PLAT_OK);
    assert(Mcu_FlashWrite(Mcu_FlashGetLayout()->factory_page_addr, &hdr, sizeof(hdr)) == PLAT_OK);

    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_LINEAR_HALL,
        .default_fusion_mode = FUSION_MODE_DUAL_MULTITURN,
        .preset_fn = NULL,
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    /* 设置 10:1 减速比（通过标准参数写入自动同步到融合层） */
    assert(Axis_WriteParam(&axis, 0x0301U, PARAM_TYPE_F32, f32_to_bits(10.0f)) == PLAT_OK);

    run_sim_ticks(&axis, 1U, 200U);
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert((tel.sensor_health & SENSOR_HEALTH_MULTITURN_READY) != 0U);
    assert(fabsf(tel.joint_pos_rad - 2.15f) < 0.02f);
    puts("[PASS] Test 2: Dual-encoder multi-turn absolute location (10:1 gear ratio)");
}

static void test_3_closed_loop_speed_otg_mit_and_dual_axis(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axes[2];

    for (uint8_t a = 0U; a < 2U; ++a)
    {
        AxisInitOptions opt = {
            .axis_index = a,
            .pwm_freq_hz = 20000U,
            .outer_freq_hz = 4000U,
            .rotor_sensor = SENSOR_KIND_SPI_ABS,
            .output_sensor = SENSOR_KIND_NONE,
            .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
            .preset_fn = NULL,
        };
        assert(Axis_Init(&axes[a], &opt) == PLAT_OK);
        /* 放宽本测试超时方便长时仿真验证 */
        assert(Axis_WriteParam(&axes[a], 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    }

    /* 先运行 100 拍完成上电关波电流零偏采集 */
    run_sim_ticks(axes, 2U, 100U);

    /* 双轴同时运行不同模式：Axis 0 速度闭环 15 rad/s，Axis 1 位置 OTG 到 +2.0 rad */
    AxisCommand cmd0;
    memset(&cmd0, 0, sizeof(cmd0));
    cmd0.op = CMD_OP_SET_TARGET;
    cmd0.mode = CTRL_MODE_SPEED;
    cmd0.payload.speed.speed_rad_s = 15.0f;
    assert(Axis_PostCommand(&axes[0], &cmd0));

    AxisCommand cmd1;
    memset(&cmd1, 0, sizeof(cmd1));
    cmd1.op = CMD_OP_SET_TARGET;
    cmd1.mode = CTRL_MODE_POSITION_OTG;
    cmd1.payload.position.pos_rad = 2.0f;
    cmd1.payload.position.max_speed_rad_s = 15.0f;
    assert(Axis_PostCommand(&axes[1], &cmd1));

    run_sim_ticks(axes, 2U, 12000U); /* 0.6 s 物理仿真 */

    AxisTelemetry tel0;
    AxisTelemetry tel1;
    Axis_ReadTelemetry(&axes[0], &tel0);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel0.state == AXIS_STATE_RUN && tel0.fault_bits == 0U);
    assert(tel1.state == AXIS_STATE_RUN && tel1.fault_bits == 0U);
    assert(fabsf(tel0.joint_vel_rad_s - 15.0f) < 0.4f);
    assert(fabsf(tel1.joint_pos_rad - 2.0f) < 0.05f);

    /* 通过可插拔 MIT 8B CAN 协议向 Axis 1 下发 MIT 阻抗目标 -1.0 rad */
    DriveService svc = {
        .axis_count = 2U,
        .user_ctx = axes,
        .post_command = svc_post_cmd,
        .read_telemetry = svc_read_tel,
        .read_freeze_frame = svc_read_freeze,
        .read_param = svc_read_param,
        .write_param = svc_write_param,
        .save_user_params = svc_save,
        .restore_defaults = svc_restore,
        .request_bootloader = svc_boot,
    };
    ProtocolBusLink link = {
        .bus_index = 0U,
        .pop_rx = Mcu_CanPopRx,
        .push_tx = Mcu_CanPushTx,
    };
    assert(Protocol_Init(&svc, &link, 1U) == PLAT_OK);

    /* 编码 MIT 帧到 node=2 (axis=1): pos=-1.0, vel=0, kp=2.0, kd=0.08, tau=0 */
    CanFrame mit_rx;
    memset(&mit_rx, 0, sizeof(mit_rx));
    mit_rx.id = 2U;
    mit_rx.dlc = 8U;
    uint32_t p_u = (uint32_t)(((-1.0f + 12.5f) / 25.0f) * 65535.0f + 0.5f);
    uint32_t v_u = 2048U;
    uint32_t kp_u = (uint32_t)((2.0f / 500.0f) * 4095.0f + 0.5f);
    uint32_t kd_u = (uint32_t)((0.08f / 10.0f) * 4095.0f + 0.5f);
    uint32_t t_u = 2048U;
    mit_rx.data[0] = (uint8_t)(p_u >> 8U);
    mit_rx.data[1] = (uint8_t)(p_u & 0xFFU);
    mit_rx.data[2] = (uint8_t)(v_u >> 4U);
    mit_rx.data[3] = (uint8_t)(((v_u & 0x0FU) << 4U) | ((kp_u >> 8U) & 0x0FU));
    mit_rx.data[4] = (uint8_t)(kp_u & 0xFFU);
    mit_rx.data[5] = (uint8_t)(kd_u >> 4U);
    mit_rx.data[6] = (uint8_t)(((kd_u & 0x0FU) << 4U) | ((t_u >> 8U) & 0x0FU));
    mit_rx.data[7] = (uint8_t)(t_u & 0xFFU);
    SimMcu_PushCanRx(0U, &mit_rx);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());

    CanFrame mit_tx;
    assert(SimMcu_PopCanTx(0U, &mit_tx) && mit_tx.id == 0x102U && mit_tx.dlc == 8U);

    run_sim_ticks(axes, 2U, 10000U);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel1.active_mode == CTRL_MODE_MIT_IMPEDANCE);
    assert(fabsf(tel1.joint_pos_rad - (-1.0f)) < 0.08f);

    /* 双轴故障隔离：仅对 Axis 0 注入 60 V 过压，Axis 0 瞬间硬关波并冻结 64B 黑匣子，Axis 1 丝毫不受影响 */
    SimMcu_GetPlant(0U)->vbus_v = 60.0f;
    run_sim_ticks(axes, 2U, 40U);
    Axis_ReadTelemetry(&axes[0], &tel0);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel0.state == AXIS_STATE_FAULT);
    assert((tel0.fault_bits & FAULT_BIT_OVERVOLTAGE) != 0U);
    assert(Mcu_PwmIsDisabled(0U));
    assert(tel1.state == AXIS_STATE_RUN && tel1.fault_bits == 0U);

    /* 通过 CAN-FD 特殊帧读取 64 字节故障黑匣子并校验 CRC32 */
    CanFrame req_ff;
    memset(&req_ff, 0, sizeof(req_ff));
    req_ff.id = 1U;
    req_ff.dlc = 8U;
    memset(req_ff.data, 0xFF, 7U);
    req_ff.data[7] = 0xFAU;
    SimMcu_PushCanRx(0U, &req_ff);
    Protocol_Poll(&svc, &link, Mcu_TimeMs());

    CanFrame ff_tx;
    assert(SimMcu_PopCanTx(0U, &ff_tx) && ff_tx.dlc == 64U);
    FaultFreezeFrame freeze;
    memcpy(&freeze, ff_tx.data, sizeof(freeze));
    assert(freeze.magic_version == FREEZE_FRAME_MAGIC_V1);
    assert(freeze.first_fault_bit == FAULT_BIT_OVERVOLTAGE);
    assert(freeze.vbus_10mv >= 5900U);
    uint32_t expected_crc = MathFast_Crc32(&freeze, offsetof(FaultFreezeFrame, crc32));
    assert(freeze.crc32 == expected_crc);

    /* 恢复母线电压后清错回到 OFF 态 */
    SimMcu_GetPlant(0U)->vbus_v = 24.0f;
    run_sim_ticks(axes, 2U, 40U);
    AxisCommand clr;
    memset(&clr, 0, sizeof(clr));
    clr.op = CMD_OP_CLEAR_FAULT;
    assert(Axis_PostCommand(&axes[0], &clr));
    run_sim_ticks(axes, 2U, 40U);
    Axis_ReadTelemetry(&axes[0], &tel0);
    assert(tel0.state == AXIS_STATE_OFF && tel0.fault_bits == 0U);

    /* 验证通信看门狗超时保护：Axis 1 停止喂狗超过 5000 ms 后触发 FAULT_BIT_COMM_TIMEOUT */
    SimMcu_AdvanceTimeMs(6000U);
    run_sim_ticks(axes, 2U, 20U);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel1.state == AXIS_STATE_FAULT && (tel1.fault_bits & FAULT_BIT_COMM_TIMEOUT) != 0U);

    puts("[PASS] Test 3: Dual-axis closed-loop Speed/OTG/MIT-CAN, fault isolation, 64B FreezeFrame "
         "& Comm Watchdog");
}

static void test_4_auto_identify_rl(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    /* 被测陌生电机真实参数：Rs = 0.80 ohm, L = 0.00040 H（与默认 0.50 / 0.00025 不同） */
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->rs_ohm = 0.80f;
    p->ls_h = 0.00040f;
    p->inertia_kg_m2 = 0.05f; /* 静止辨识 */

    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_START_COMMISSIONING;
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_IDENTIFY_RL;
    assert(Axis_PostCommand(&axis, &cmd));

    run_sim_ticks(&axis, 1U, 9000U);

    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);
    const CommissioningResult *res = Commissioning_GetResult(&axis.commissioning);
    assert(res->has_rl);
    printf("  Auto-ID result: Rs=%.4f ohm (true 0.8000), L=%.6f H (true 0.000400)\n",
           res->rs_ohm,
           res->ld_h);
    assert(fabsf(res->rs_ohm - 0.80f) / 0.80f < 0.05f);
    assert(fabsf(res->ld_h - 0.00040f) / 0.00040f < 0.15f);

    /* 验证结果已自动落盘至 Page B 用户参数区 */
    ParamType pt;
    uint32_t raw;
    assert(Axis_ReadParam(&axis, 0x0202U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - res->rs_ohm) < 1e-5f);
    puts("[PASS] Test 4: Auto-ID Rs & Ld/Lq on RL PMSM plant + auto TLV save");
}

int main(void)
{
    test_1_param_store_tlv_ab_and_xip_calib();
    test_2_dual_encoder_multiturn_fusion();
    test_3_closed_loop_speed_otg_mit_and_dual_axis();
    test_4_auto_identify_rl();
    puts("ALL V4 PLATFORM CLOSED-LOOP PHYSICS & ARCHITECTURE TESTS PASSED");
    return 0;
}
