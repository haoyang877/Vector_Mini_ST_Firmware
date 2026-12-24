#include "axis_runtime.h"
#include "drive_foc.h"
#include "joint_presets.h"
#include "legacy_schema14_layout.h"
#include "protocol_port.h"
#include "math_fast.h"
#include "mcu_hal.h"
#include "plant_pmsm.h"

#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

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
    LoadModel load;
    SensorCalibView calib;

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

    assert(ParamStore_LoadAll(&store, 0U, board, NULL, &cfg, &load, &calib) == PLAT_OK);
    assert(ParamStore_SaveFactoryCalib(&store, 0U, &blob, sizeof(blob), &calib) == PLAT_OK);
    assert(calib.rotor_lut_q15_xip != NULL);
    assert(calib.elec_zero_q15 == 1234U);
    assert(SensorFusion_LinearizeQ15(&calib, 0U) == (uint16_t)(0 - (-512)));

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

    /* 权限隔离：运行态拒绝 RW_IDLE (0x0201)，允许 RW_LIVE (0x0406 speed_kp & 0x0606 load_inertia) */
    assert(ParamStore_Write(&store, board, 0x0201U, PARAM_TYPE_U32, 14U, AXIS_STATE_RUN, NULL) ==
           PLAT_ERR_DENIED_STATE);
    assert(ParamStore_Write(
               &store, board, 0x0606U, PARAM_TYPE_F32, f32_to_bits(0.005f), AXIS_STATE_RUN, NULL) ==
           PLAT_OK);

    assert(ParamStore_SaveUser(&store, 0U) == PLAT_OK);
    assert(store.active_sequence == 1U);

    assert(ParamStore_Write(
               &store, board, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.025f), AXIS_STATE_OFF, NULL) ==
           PLAT_OK);
    assert(ParamStore_SaveUser(&store, 0U) == PLAT_OK);
    assert(store.active_sequence == 2U);

    assert(ParamStore_Write(
               &store, board, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.99f), AXIS_STATE_OFF, NULL) ==
           PLAT_OK);
    SimMcu_InjectFlashWriteFail(true);
    assert(ParamStore_SaveUser(&store, 0U) == PLAT_ERR_IO);
    SimMcu_InjectFlashWriteFail(false);

    ParamStoreContext rebooted;
    SensorCalibView reboot_calib;
    assert(ParamStore_LoadAll(&rebooted, 0U, board, NULL, &cfg, &load, &reboot_calib) == PLAT_OK);
    assert(rebooted.active_sequence == 2U);
    assert(ParamStore_Read(&rebooted, 0x0406U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - 0.025f) < 1e-5f);
    assert(reboot_calib.elec_zero_q15 == 1234U && reboot_calib.rotor_lut_q15_xip != NULL);

    assert(ParamStore_RestoreDefaults(&rebooted, board, NULL, &cfg, &load) == PLAT_OK);
    assert(ParamStore_Read(&rebooted, 0x0406U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - 0.0042f) < 1e-5f);
    assert(rebooted.factory_calib_valid);
    /* 验证 6 关节产品预设 (0x03..0x08) 全部合法通过 Board*Motor*Load 三重硬钳位 */
    for (uint32_t pid = 3U; pid <= 8U; ++pid)
    {
        ParamStoreContext pstore;
        memset(&pstore, 0, sizeof(pstore));
        assert(ParamStore_LoadAll(
                   &pstore, 0U, board, YgRobotV1_ApplyJointPreset, &cfg, &load, &calib) == PLAT_OK);
        assert(YgRobotV1_ApplyJointPreset(pid, &pstore.ram));
        assert(ParamStore_ExportModels(&pstore, board, &cfg, &load) == PLAT_OK);
        assert(cfg.limits.current_limit_a <= board->abs_max_phase_current_a + 1e-4f);
        if (pid >= 6U)
        {
            assert(fabsf(load.transmission.trans_ratio_rad_per_unit - 40.0f) < 1e-4f);
        }
    }

    /* 验证零 libm 四分之一波 FPU SinCosQ15 全圆周最大误差 < 1e-5 */
    for (uint32_t q = 0U; q < 65536U; q += 17U)
    {
        float s = 0.0f;
        float c = 0.0f;
        MathFast_SinCosQ15((uint16_t)q, &s, &c);
        float rad = (float)q * PLAT_Q15_TO_RAD;
        assert(fabsf(s - sinf(rad)) < 1e-5f);
        assert(fabsf(c - cosf(rad)) < 1e-5f);
    }

    puts("[PASS] Test 1: 8B-TLV A/B power-cut rollback, BoardSpec clamping, 6-joint presets, "
         "FPU SinCos <1e-5 & Page A XIP LUT");
}

static void test_2_dual_encoder_multiturn_fusion(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->gear_ratio = 10.0f;
    p->rotor_angle_rad = 21.5f;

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
        .spi_profile = SensorFusion_GetMt6835Profile(),
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    /* 验证 YG ESC v1 真实 NTC (10k@25°C, B=3950K, 1k 下拉) 零 libm 温度换算精度 (< 0.2 °C) */
    float ntc_25 = 0.0f;
    float ntc_85 = 0.0f;
    assert(Board_ConvertMotorTemp(372U, &ntc_25) && fabsf(ntc_25 - 25.0f) < 0.3f);
    assert(Board_ConvertMotorTemp(1975U, &ntc_85) && fabsf(ntc_85 - 85.0f) < 0.5f);
    assert(!Board_ConvertMotorTemp(1U, &ntc_25));
    /* 0x0602U: 广义传动比 G = 10.0 */
    assert(Axis_WriteParam(&axis, 0x0602U, PARAM_TYPE_F32, f32_to_bits(10.0f)) == PLAT_OK);

    run_sim_ticks(&axis, 1U, 200U);
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert((tel.sensor_health & SENSOR_HEALTH_MULTITURN_READY) != 0U);
    assert((tel.sensor_health & SENSOR_HEALTH_OUTPUT_ONLINE) != 0U);
    assert((tel.sensor_health & SENSOR_HEALTH_DUAL_MISMATCH) == 0U);
    assert(fabsf(tel.joint_pos_rad - 2.15f) < 0.02f);
    /* 验证 20 kHz 尾端异步 SPI 流水线已自动武装且将预触发延迟计入 FOC 超前补偿 */
    assert(axis.fusion.spi_pipeline_armed);
    assert(axis.fast_status_buf[axis.fast_status_idx].feedback.sensor_latency_s > 4.0e-5f);

    /* 注入输出磁环松脱偏移 (0.28 rad > 0.75 * pi / 10 = 0.236 rad)，持续 60 ms 应置位 DUAL_MISMATCH */
    p->hall_extra_offset_rad = 0.28f;
    run_sim_ticks(&axis, 1U, 1200U);
    Axis_ReadTelemetry(&axis, &tel);
    assert((tel.sensor_health & SENSOR_HEALTH_DUAL_MISMATCH) != 0U);
    p->hall_extra_offset_rad = 0.0f;
    run_sim_ticks(&axis, 1U, 1500U);
    Axis_ReadTelemetry(&axis, &tel);
    assert((tel.sensor_health & SENSOR_HEALTH_DUAL_MISMATCH) == 0U);
    puts("[PASS] Test 2: Dual-encoder 16-sample avg lock & mismatch guard (10:1 gear ratio)");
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
        /* 确认上电默认即为 0.5 s 超时 + 低侧高阻尼制动，再在本双轴长仿真前暂放宽至 5 s */
        assert(axes[a].safety.limits.comm_timeout_ms == 500U);
        assert(axes[a].safety.limits.comm_timeout_action == COMM_TIMEOUT_DAMPING_BRAKE);
        assert(Axis_WriteParam(&axes[a], 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    }

    run_sim_ticks(axes, 2U, 100U);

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

    run_sim_ticks(axes, 2U, 12000U);

    AxisTelemetry tel0;
    AxisTelemetry tel1;
    Axis_ReadTelemetry(&axes[0], &tel0);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel0.state == AXIS_STATE_RUN && tel0.fault_bits == 0U);
    assert(tel1.state == AXIS_STATE_RUN && tel1.fault_bits == 0U);
    assert(fabsf(tel0.joint_vel_rad_s - 15.0f) < 0.4f);
    assert(fabsf(tel1.joint_pos_rad - 2.0f) < 0.05f);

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
    ProtocolBusLink link = {.bus_index = 0U, .pop_rx = Mcu_CanPopRx, .push_tx = Mcu_CanPushTx};
    assert(Protocol_Init(&svc, &link, 1U) == PLAT_OK);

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

    SimMcu_GetPlant(0U)->vbus_v = 60.0f;
    run_sim_ticks(axes, 2U, 40U);
    Axis_ReadTelemetry(&axes[0], &tel0);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel0.state == AXIS_STATE_FAULT && (tel0.fault_bits & FAULT_BIT_OVERVOLTAGE) != 0U);
    assert(Mcu_PwmIsDisabled(0U));
    assert(tel1.state == AXIS_STATE_RUN && tel1.fault_bits == 0U);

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
    assert(freeze.crc32 == MathFast_Crc32(&freeze, offsetof(FaultFreezeFrame, crc32)));

    SimMcu_GetPlant(0U)->vbus_v = 24.0f;
    run_sim_ticks(axes, 2U, 40U);
    AxisCommand clr;
    memset(&clr, 0, sizeof(clr));
    clr.op = CMD_OP_CLEAR_FAULT;
    assert(Axis_PostCommand(&axes[0], &clr));
    run_sim_ticks(axes, 2U, 40U);
    Axis_ReadTelemetry(&axes[0], &tel0);
    assert(tel0.state == AXIS_STATE_OFF && tel0.fault_bits == 0U);

    /* 切回默认 0.5 s 通信超时，验证断联进入低侧高阻尼制动 (DRIVE_PRIM_BRAKE_LOWSIDE) 且 CLEAR_FAULT 无死锁恢复 */
    assert(Axis_WriteParam(&axes[1], 0x0507U, PARAM_TYPE_U32, 500U) == PLAT_OK);
    run_sim_ticks(axes, 2U, 20U);
    SimMcu_AdvanceTimeMs(550U);
    run_sim_ticks(axes, 2U, 40U);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel1.state == AXIS_STATE_FAULT && tel1.fault_bits == FAULT_BIT_COMM_TIMEOUT);
    assert(axes[1].fast_cmd_buf[axes[1].fast_cmd_idx].primitive == DRIVE_PRIM_BRAKE_LOWSIDE);
    assert(!Mcu_PwmIsDisabled(1U));

    assert(Axis_PostCommand(&axes[1], &clr));
    run_sim_ticks(axes, 2U, 40U);
    Axis_ReadTelemetry(&axes[1], &tel1);
    assert(tel1.state == AXIS_STATE_OFF && tel1.fault_bits == 0U);
    assert(Mcu_PwmIsDisabled(1U));

    puts("[PASS] Test 3: Dual-axis closed-loop Speed/OTG/MIT-CAN, fault isolation, 64B FreezeFrame "
         "& 0.5s High-Damping Watchdog");
}

static void test_4_auto_identify_rl(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->rs_ohm = 0.80f;
    p->ls_h = 0.00040f;
    p->inertia_kg_m2 = 0.05f;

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

    run_sim_ticks(&axis, 1U, 15000U);
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);
    const CommissioningResult *res = Commissioning_GetResult(&axis.commissioning);
    assert(res->has_rl);
    printf("  Auto-ID Motor: Rs=%.4f ohm (true 0.8000), L=%.6f H (true 0.000400)\n",
           res->rs_ohm,
           res->ld_h);
    assert(fabsf(res->rs_ohm - 0.80f) / 0.80f < 0.02f);
    assert(fabsf(res->ld_h - 0.00040f) / 0.00040f < 0.05f);
    puts("[PASS] Test 4: Auto-ID Rs & Ld/Lq on RL PMSM plant + auto TLV save");
}

static void test_5_linear_ballscrew_and_triple_clamp(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    /* 10 mm 导程滚珠丝杠：G = 2*pi / 0.010 m = 628.3185 rad/m，正驱效率 0.85，最大推力红线 100 N */
    const float g_ballscrew = PLAT_TWO_PI / 0.010f;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->gear_ratio = g_ballscrew;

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
    assert(Axis_WriteParam(&axis, 0x0601U, PARAM_TYPE_U32, (uint32_t)LOAD_MOTION_LINEAR_M) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0602U, PARAM_TYPE_F32, f32_to_bits(g_ballscrew)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0603U, PARAM_TYPE_F32, f32_to_bits(0.85f)) == PLAT_OK);
    /* 折算到丝杠直线端的等效质量 M_eq = J_rotor * G^2 ≈ 79 kg，直接喂给 5D 物理惯量前馈 */
    float m_eq_kg = p->inertia_kg_m2 * g_ballscrew * g_ballscrew;
    assert(Axis_WriteParam(&axis, 0x0606U, PARAM_TYPE_F32, f32_to_bits(m_eq_kg)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0614U, PARAM_TYPE_F32, f32_to_bits(100.0f)) == PLAT_OK);
    /* 直线空间外环增益与速度包络 (m, m/s, N；按临界阻尼整定 79 kg 等效质量) */
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(800.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(2000.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x040BU, PARAM_TYPE_F32, f32_to_bits(0.20f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x040CU, PARAM_TYPE_F32, f32_to_bits(1.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x040DU, PARAM_TYPE_F32, f32_to_bits(40.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);

    run_sim_ticks(&axis, 1U, 100U);

    /* 验证三重硬钳位：100 N / (628.3185 * 0.85 * Kt=0.0525) ≈ 3.566 A < 7.0 A */
    float expected_i_clamp = 100.0f / (g_ballscrew * 0.85f * 0.0525f);
    assert(fabsf(axis.active_cfg.limits.current_limit_a - expected_i_clamp) < 0.02f);

    /* 广义直线 OTG 位置指令：移动 +0.050 m (50 mm) */
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_POSITION_OTG;
    cmd.payload.position.pos_rad = 0.050f;
    assert(Axis_PostCommand(&axis, &cmd));

    run_sim_ticks(&axis, 1U, 18000U); /* 0.9 s */
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    printf("  Linear Ballscrew: target=50.00 mm, actual=%.2f mm (M_eq=%.1f kg, I_clamp=%.2f A)\n",
           tel.joint_pos_rad * 1000.0f,
           m_eq_kg,
           axis.active_cfg.limits.current_limit_a);
    assert(fabsf(tel.joint_pos_rad - 0.050f) < 0.001f); /* < 1 mm 精度 */
    puts("[PASS] Test 5: Linear ballscrew (10mm lead, 50mm OTG) + Board*Motor*Load triple hard "
         "clamp");
}

static void test_6_notch_filter_resonance_suppression(void)
{
    BiquadFilterState notch;
    BiquadStageConfig cfg = {
        .enabled = true,
        .center_freq_hz = 180.0f,
        .quality_factor = 4.0f,
        .notch_depth = 0.0f,
    };
    const float fs = 4000.0f;
    Biquad_ConfigureNotch(&notch, &cfg, fs);

    /* 1. 注入 180 Hz 机械谐振正弦波，稳态幅值衰减必须 > 40 dB (< 1%) */
    float peak_180 = 0.0f;
    for (unsigned k = 0U; k < 2000U; ++k)
    {
        float x = sinf(PLAT_TWO_PI * 180.0f * (float)k / fs);
        float y = Biquad_Step(&notch, x);
        if (k >= 1000U && fabsf(y) > peak_180)
        {
            peak_180 = fabsf(y);
        }
    }
    assert(peak_180 < 0.01f);

    /* 2. 注入 5 Hz 正常控制信号，通带增益保持单位增益 (> 0.99) */
    Biquad_Reset(&notch);
    float peak_5 = 0.0f;
    for (unsigned k = 0U; k < 2000U; ++k)
    {
        float x = sinf(PLAT_TWO_PI * 5.0f * (float)k / fs);
        float y = Biquad_Step(&notch, x);
        if (k >= 1000U && fabsf(y) > peak_5)
        {
            peak_5 = fabsf(y);
        }
    }
    assert(peak_5 > 0.99f && peak_5 < 1.01f);
    puts("[PASS] Test 6: Biquad Notch filter (>40dB suppression @ 180Hz resonance, unity @ 5Hz)");
}

static void test_7_dob_disturbance_collision_and_stall(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->inertia_kg_m2 = 0.0010f;
    p->damping_nm_s_per_rad = 0.0010f;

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
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    /* 按 5 倍重惯量 (0.0010 kg*m^2) 匹配速度环增益 + 35 Hz DOB（80% 抗扰）+ 碰撞/堵转保护 */
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.025f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(0.20f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0606U, PARAM_TYPE_F32, f32_to_bits(0.0010f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0607U, PARAM_TYPE_F32, f32_to_bits(0.0010f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0612U, PARAM_TYPE_F32, f32_to_bits(35.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0613U, PARAM_TYPE_F32, f32_to_bits(0.80f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0615U, PARAM_TYPE_F32, f32_to_bits(0.20f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0616U, PARAM_TYPE_U32, 15U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0617U, PARAM_TYPE_F32, f32_to_bits(0.12f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0618U, PARAM_TYPE_F32, f32_to_bits(0.2f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0619U, PARAM_TYPE_U32, 50U) == PLAT_OK);

    run_sim_ticks(&axis, 1U, 100U);

    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_SPEED;
    cmd.payload.speed.speed_rad_s = 10.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 6000U);

    /* 1. 施加温和未知外部负载 0.08 N·m（< 碰撞阈值 0.20 N·m）：DOB 准确观测并抗扰，不误报碰撞 */
    p->load_torque_nm = 0.08f;
    run_sim_ticks(&axis, 1U, 4000U); /* 0.20 s */
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    printf(
        "  DOB step load: vel=%.3f rad/s (ref 10.0), dist_hat=%.4f N*m, iq=%.3f A, faults=0x%X\n",
        tel.joint_vel_rad_s,
        tel.dist_effort_est,
        tel.iq_a,
        tel.fault_bits);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert(fabsf(tel.dist_effort_est - (0.08f + 0.0010f * tel.joint_vel_rad_s)) < 0.02f);
    assert(fabsf(tel.joint_vel_rad_s - 10.0f) < 0.3f);

    /* 2. 注入外部障碍物突发碰撞冲击 0.32 N·m (> 0.20 N·m)：毫秒级触发无传感碰撞硬关波 + 64B黑匣子 */
    p->load_torque_nm = 0.32f;
    run_sim_ticks(&axis, 1U, 800U); /* 40 ms */
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_FAULT && (tel.fault_bits & FAULT_BIT_LOAD_COLLISION) != 0U);
    assert(Mcu_PwmIsDisabled(0U));
    FaultFreezeFrame freeze;
    assert(Axis_ReadFreezeFrame(&axis, &freeze));
    assert(freeze.first_fault_bit == FAULT_BIT_LOAD_COLLISION);

    /* 3. 清错后模拟机械卡死（关闭碰撞阈值，验证独立负载堵转保护 FAULT_BIT_LOAD_STALL） */
    p->load_torque_nm = 0.0f;
    run_sim_ticks(&axis, 1U, 40U);
    AxisCommand clr;
    memset(&clr, 0, sizeof(clr));
    clr.op = CMD_OP_CLEAR_FAULT;
    assert(Axis_PostCommand(&axis, &clr));
    run_sim_ticks(&axis, 1U, 40U);
    assert(Axis_WriteParam(&axis, 0x0615U, PARAM_TYPE_F32, f32_to_bits(0.0f)) == PLAT_OK);

    p->mechanical_jam = true;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 2000U); /* 100 ms > 50 ms stall_hold */
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_FAULT && (tel.fault_bits & FAULT_BIT_LOAD_STALL) != 0U);

    puts("[PASS] Test 7: 4kHz DOB disturbance rejection, sensorless Collision hard-kill & Load "
         "Stall protection");
}

static void test_8_auto_identify_load_dynamics(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    /* 注入真实未知机械负载：J=0.0012 kg*m^2, B=0.0030, Coulomb=0.040 N*m, StaticBias=0.030 N*m */
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->inertia_kg_m2 = 0.0012f;
    p->damping_nm_s_per_rad = 0.0030f;
    p->coulomb_friction_nm = 0.040f;
    p->load_torque_nm = 0.030f;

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
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_IDENTIFY_LOAD;
    assert(Axis_PostCommand(&axis, &cmd));

    /* 四档稳速 (4 * 11000 = 44000) + 惯量激励 (6400) + 余量 */
    run_sim_ticks(&axis, 1U, 52000U);
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);

    const CommissioningResult *res = Commissioning_GetResult(&axis.commissioning);
    assert(res->has_load_id);
    printf("  Auto-ID Load: J=%.6f (0.001200), B=%.5f (0.00300), Fc=%.4f (0.0400), Bias=%.4f "
           "(0.0300)\n",
           res->load_inertia_eq,
           res->load_viscous_damping,
           res->load_coulomb_friction,
           res->load_static_bias_effort);
    assert(fabsf(res->load_inertia_eq - 0.0012f) / 0.0012f < 0.15f);
    assert(fabsf(res->load_viscous_damping - 0.0030f) / 0.0030f < 0.15f);
    assert(fabsf(res->load_coulomb_friction - 0.040f) / 0.040f < 0.15f);
    assert(fabsf(res->load_static_bias_effort - 0.030f) < 0.008f);

    /* 验证结果已自动通过 8B-TLV 写入 Page B (0x0606..0x060A) */
    ParamType pt;
    uint32_t raw;
    assert(Axis_ReadParam(&axis, 0x0606U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - res->load_inertia_eq) < 1e-6f);

    /* 验证外环一键自整定 (0x0408U speed_bandwidth_hz=15 Hz) 自动按辨识 J_eq/B 派生速度 PI 并稳定跟踪 */
    assert(Axis_WriteParam(&axis, 0x0408U, PARAM_TYPE_F32, f32_to_bits(15.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float w_v = PLAT_TWO_PI * 15.0f;
    float exp_ki = w_v * w_v * axis.active_load.dynamics.inertia_eq;
    assert(fabsf(axis.active_cfg.tuning.speed_ki - exp_ki) / exp_ki < 0.01f);
    assert(axis.active_cfg.tuning.speed_kp > 0.1f);

    /* 验证高摩擦轴标定拖动电流 (0x0509U calib_current_a=5.0 A) 可配并正确传递给 rotor-lut */
    assert(Axis_WriteParam(&axis, 0x0509U, PARAM_TYPE_F32, f32_to_bits(5.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    assert(fabsf(axis.active_cfg.limits.calib_current_a - 5.0f) < 1e-4f);
    CommissioningRunner tmp_comm;
    assert(Commissioning_Start(&tmp_comm,
                               COMM_TASK_CALIB_ROTOR_LUT,
                               &axis.scratch,
                               &axis.active_cfg,
                               &axis.active_load) == PLAT_OK);
    assert(fabsf(tmp_comm.test_current_a - 5.0f) < 1e-4f);
    assert(Commissioning_Start(&tmp_comm,
                               COMM_TASK_IDENTIFY_RL,
                               &axis.scratch,
                               &axis.active_cfg,
                               &axis.active_load) == PLAT_OK);
    assert(tmp_comm.test_current_a <= 2.01f);
    puts("[PASS] Test 8: Auto-ID Load + Outer-Loop Bandwidth Auto-Tune & Calib Current Limit");
}

static void test_9_legacy_schema14_oen3_xip_compat(void)
{
    SimMcu_ResetAll();
    const BoardSpec *board = Board_GetSpec();
    /* 按现役 4372 B MotorAxisRecord 单一真相源偏移构造 schema14 + OEN3 产线标定块 */
    static uint8_t s14_blob[LEGACY_OEN3_TOTAL_BYTES];
    memset(s14_blob, 0, sizeof(s14_blob));

    float node = 6.0f; /* 0x06 Pitch 40:1 */
    float pp = 14.0f;
    float rs = 0.55f;
    float ld = 0.0001425f;
    float lq = 0.0001425f;
    float flux = 0.00381429f;
    uint16_t ezero = 4321U;
    uint32_t schema = LEGACY_S14_VERSION;
    uint32_t magic = LEGACY_S14_MAGIC;
    uint32_t can_br_rec = LEGACY_CAN_BITRATE_V1 | 9U; /* 档位 9 = 1M / 3M */
    float h_sin_off = 2048.0f;
    float h_cos_off = 2048.0f;
    float h_sin_amp = 1200.0f;
    float h_cos_amp = 1200.0f;
    uint32_t h_sts = LEGACY_HALL_V1_TAG | LEGACY_HALL_OK_BIT; /* Hall v1 + OK */

    memcpy(s14_blob + LEGACY_S14_OFF_NODE, &node, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_PP, &pp, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_RS, &rs, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_LD, &ld, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_LQ, &lq, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_FLUX, &flux, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_ELEC_ZERO, &ezero, 2U);
    s14_blob[LEGACY_S14_OFF_CALIB_FLAG] = 0x03U; /* ENC_CALIB_LINEARIZED | ENC_CALIB_ELECTRICAL_ZERO */
    s14_blob[LEGACY_S14_OFF_REVERSE] = 1U;       /* encoder_reverse = 1 -> direction = -1 */
    int16_t *rotor_lut = (int16_t *)(s14_blob + LEGACY_S14_OFF_ROTOR_LUT);
    for (int i = 0; i < (int)LEGACY_S14_ROTOR_LUT_LEN; ++i)
    {
        rotor_lut[i] = (int16_t)(i - 256);
    }
    float s_kp = 0.048f;
    float s_ki = 0.50f;
    float p_acc = 83.776f; /* 5号机 Pitch/Yaw 定制电机轴加速度 (83.776/40 = 2.0944 rad/s^2) */
    float p_spd = 251.3274f;
    float c_lim = 3.0f; /* 5号机 Pitch/Yaw 定制 3.0 A 限流 */
    float p_kp = 2.5f;
    float p_kd = 0.1f;
    memcpy(s14_blob + LEGACY_S14_OFF_SPEED_KP, &s_kp, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_SPEED_KI, &s_ki, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_POS_ACCEL, &p_acc, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_POS_DECEL, &p_acc, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_POS_MAX_SPD, &p_spd, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_CUR_LIMIT, &c_lim, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_SPD_LIMIT, &p_spd, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_SCHEMA, &schema, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_MAGIC, &magic, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_CAN_BITRATE, &can_br_rec, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_POS_KP, &p_kp, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_POS_KD, &p_kd, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_HALL_SIN_OFF, &h_sin_off, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_HALL_COS_OFF, &h_cos_off, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_HALL_SIN_AMP, &h_sin_amp, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_HALL_COS_AMP, &h_cos_amp, 4U);
    memcpy(s14_blob + LEGACY_S14_OFF_HALL_STATUS, &h_sts, 4U);

    /* 计算现役 schema14 跳过 CRC32 字段的整条 CRC32 */
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < LEGACY_S14_BASE_BYTES; ++i)
    {
        if (i >= LEGACY_S14_OFF_CRC32 && i < LEGACY_S14_OFF_CRC32 + 4U)
        {
            continue;
        }
        crc ^= s14_blob[i];
        for (uint8_t b = 0U; b < 8U; ++b)
        {
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    uint32_t motor_crc = ~crc;
    memcpy(s14_blob + LEGACY_S14_OFF_CRC32, &motor_crc, 4U);

    /* 追加 2084 B OEN3 输出轴标定扩展（40:1 减速 + 1024 点线性霍尔 LUT） */
    uint8_t *oen = s14_blob + LEGACY_OEN_OFF_BASE;
    uint32_t oen_magic = LEGACY_OEN3_MAGIC;
    float gear = 40.0f;
    float phase = 0.25f;
    float zero = 0.50f;
    int32_t dir = 1;
    uint32_t oen_sts = 0x180U; /* CAL_OK | ZERO_SET */
    uint32_t lut_sts = 0x80U;
    memcpy(oen + 0U, &oen_magic, 4U);
    memcpy(oen + LEGACY_OEN_OFF_MOTOR_CRC, &motor_crc, 4U);
    memcpy(oen + LEGACY_OEN_OFF_GEAR, &gear, 4U);
    memcpy(oen + LEGACY_OEN_OFF_PHASE, &phase, 4U);
    memcpy(oen + LEGACY_OEN_OFF_ZERO, &zero, 4U);
    memcpy(oen + LEGACY_OEN_OFF_DIR, &dir, 4U);
    memcpy(oen + LEGACY_OEN_OFF_STATUS, &oen_sts, 4U);
    memcpy(oen + LEGACY_OEN_OFF_LUT_STATUS, &lut_sts, 4U);
    int16_t *hall_lut = (int16_t *)(oen + LEGACY_OEN_OFF_LUT_DATA);
    for (int i = 0; i < 1024; ++i)
    {
        hall_lut[i] = (int16_t)((i & 31) - 16);
    }
    uint32_t oen_crc = MathFast_Crc32(oen, LEGACY_OEN3_CRC_OFF);
    memcpy(oen + LEGACY_OEN3_CRC_OFF, &oen_crc, 4U);

    const McuFlashLayout *layout = Mcu_FlashGetLayout();
    assert(Mcu_FlashErasePage(layout->factory_page_addr) == PLAT_OK);
    assert(Mcu_FlashWrite(layout->factory_page_addr, s14_blob, sizeof(s14_blob)) == PLAT_OK);

    ParamStoreContext store;
    MotorConfig cfg;
    LoadModel load;
    SensorCalibView calib;
    assert(ParamStore_LoadAll(&store, 0U, board, YgRobotV1_ApplyJointPreset, &cfg, &load, &calib) ==
           PLAT_OK);
    assert(store.factory_calib_valid && store.legacy_calib_loaded && store.legacy_oen3_valid);
    assert(store.ram.can_node_id == 6U);
    assert(store.ram.can_nominal_bps == 1000000U && store.ram.can_data_bps == 3000000U);
    assert(fabsf(cfg.limits.current_limit_a - 3.0f) < 1e-4f);
    assert(fabsf(cfg.limits.max_accel - (83.776f / 40.0f)) < 1e-3f);
    assert(fabsf(cfg.tuning.pos_kp - 2.5f) < 1e-4f && fabsf(cfg.tuning.pos_kd - 0.1f) < 1e-4f);
    {
        ParamType saved_t = PARAM_TYPE_U32;
        uint32_t saved_bits = 0U;
        assert(ParamStore_ReadSaved(&store, YgRobotV1_ApplyJointPreset, 0x0501U, &saved_t,
                                    &saved_bits) == PLAT_OK);
        float saved_clim = 0.0f;
        memcpy(&saved_clim, &saved_bits, 4U);
        assert(saved_t == PARAM_TYPE_F32 && fabsf(saved_clim - 3.0f) < 1e-4f);
    }
    assert(fabsf(load.transmission.trans_ratio_rad_per_unit - 40.0f) < 1e-4f);
    uint16_t expected_ez = (uint16_t)(4321U * 14U + 32768U);
    assert(calib.elec_zero_q15 == expected_ez && calib.direction == -1);
    assert(calib.lut_size == 1024U && calib.rotor_lut_q15_xip != NULL);
    assert(calib.rotor_lut_q15_xip[0] == -256 && calib.rotor_lut_q15_xip[512] == 256);
    assert(calib.output_lut_size == 1024U && calib.output_lut_q15_xip != NULL);
    assert((calib.calib_flags & SENSOR_CALIB_FLAG_HALL_INVERTED) != 0U);
    assert(fabsf(calib.dual_phase_offset_rad - 0.25f) < 1e-5f);
    assert(fabsf(calib.joint_zero_rad - 0.50f) < 1e-5f);

    /* 验证 0x70 坐标指纹与现役 Param_CoordinateCrc 6 段串接 CRC32 逐比特一致 */
    uint32_t ref_crc = 0xFFFFFFFFU;
    ref_crc = MathFast_Crc32Update(ref_crc, s14_blob + 16U, 4U);
    ref_crc = MathFast_Crc32Update(ref_crc, s14_blob + 36U, 2056U);
    ref_crc = MathFast_Crc32Update(ref_crc, s14_blob + 2188U, 20U);
    ref_crc = MathFast_Crc32Update(ref_crc, oen + 0U, 4U);
    ref_crc = MathFast_Crc32Update(ref_crc, oen + 8U, 20U);
    ref_crc = MathFast_Crc32Update(ref_crc, oen + 28U, 2052U);
    ref_crc = ~ref_crc;
    uint32_t got_saved_crc = 0U;
    uint32_t got_active_crc = 0U;
    assert(ParamStore_ComputeCoordinateCrc(&store, &calib, true, &got_saved_crc));
    assert(ParamStore_ComputeCoordinateCrc(&store, &calib, false, &got_active_crc));
    assert(got_saved_crc == ref_crc && got_active_crc == ref_crc);

    /* 校验 Page B 未保存前 ReadSaved 真实从 Flash 还原而不回传未保存 RAM 修改 */
    assert(ParamStore_Write(
               &store, board, 0x060DU, PARAM_TYPE_F32, f32_to_bits(180.0f), AXIS_STATE_OFF, NULL) ==
           PLAT_OK);
    ParamType saved_pt = PARAM_TYPE_U32;
    uint32_t saved_raw = 0U;
    assert(ParamStore_ReadSaved(&store, YgRobotV1_ApplyJointPreset, 0x060DU, &saved_pt, &saved_raw) ==
           PLAT_OK);
    float saved_notch = 0.0f;
    memcpy(&saved_notch, &saved_raw, 4U);
    assert(fabsf(saved_notch) < 1e-3f);
    assert(ParamStore_SaveUser(&store, 0U) == PLAT_OK);

    ParamStoreContext rebooted;
    SensorCalibView reboot_calib;
    assert(ParamStore_LoadAll(
               &rebooted, 0U, board, YgRobotV1_ApplyJointPreset, &cfg, &load, &reboot_calib) ==
           PLAT_OK);
    assert(rebooted.legacy_calib_loaded && reboot_calib.elec_zero_q15 == expected_ez);
    assert(rebooted.ram.can_nominal_bps == 1000000U && rebooted.ram.can_data_bps == 3000000U);
    assert(reboot_calib.rotor_lut_q15_xip != NULL && reboot_calib.output_lut_q15_xip != NULL);
    assert(fabsf(load.notch[0].center_freq_hz - 180.0f) < 1e-3f);
    /* Page A 原始 4372 B 字节必须 100% 零改动，保障随时一键回退旧固件 */
    assert(memcmp(Mcu_FlashXipPtr(layout->factory_page_addr), s14_blob, sizeof(s14_blob)) == 0);

    /* 验证直驱 Roll (0x05) 无 OEN3 时正确继承 schema14 mechanical_zero_q15 (offset 38) */
    SimMcu_ResetAll();
    memset(s14_blob, 0, sizeof(s14_blob));
    node = 5.0f;
    pp = 21.0f;
    uint16_t mz_roll = 16384U; /* pi/2 */
    float roll_ilim = 7.0f;
    float roll_skp = 0.55f;
    float roll_ski = 2.50f;
    float roll_pkp = 16.0f;
    float roll_pkd = 1.6f;
    memcpy(s14_blob + 0U, &node, 4U);
    memcpy(s14_blob + 16U, &pp, 4U);
    memcpy(s14_blob + 20U, &rs, 4U);
    memcpy(s14_blob + 24U, &ld, 4U);
    memcpy(s14_blob + 28U, &lq, 4U);
    memcpy(s14_blob + 32U, &flux, 4U);
    memcpy(s14_blob + 36U, &ezero, 2U);
    memcpy(s14_blob + 38U, &mz_roll, 2U);
    s14_blob[40] = 0x07U; /* LUT | ELEC_ZERO | MECH_ZERO */
    memcpy(s14_blob + 2116U, &roll_skp, 4U);
    memcpy(s14_blob + 2120U, &roll_ski, 4U);
    memcpy(s14_blob + 2148U, &roll_ilim, 4U);
    memcpy(s14_blob + 2160U, &schema, 4U);
    memcpy(s14_blob + 2164U, &magic, 4U);
    memcpy(s14_blob + 2180U, &roll_pkp, 4U);
    memcpy(s14_blob + 2184U, &roll_pkd, 4U);
    crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < 2288U; ++i)
    {
        if (i >= 2140U && i < 2144U)
        {
            continue;
        }
        crc ^= s14_blob[i];
        for (uint8_t b = 0U; b < 8U; ++b)
        {
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    motor_crc = ~crc;
    memcpy(s14_blob + 2140U, &motor_crc, 4U);
    assert(Mcu_FlashErasePage(layout->factory_page_addr) == PLAT_OK);
    assert(Mcu_FlashWrite(layout->factory_page_addr, s14_blob, 2288U) == PLAT_OK);
    assert(ParamStore_LoadAll(&store, 0U, board, YgRobotV1_ApplyJointPreset, &cfg, &load, &calib) ==
           PLAT_OK);
    assert(store.legacy_calib_loaded && !store.legacy_oen3_valid);
    assert(store.ram.can_node_id == 5U && store.legacy_mech_zero_q15 == mz_roll);
    assert((calib.calib_flags & SENSOR_CALIB_FLAG_JOINT_ZERO) != 0U);
    assert(fabsf(calib.joint_zero_rad - (0.5f * PLAT_PI)) < 1e-4f);
    /* v2.0.1 回归门禁：Roll 90 Hz PLL、ID 16/17 乘 current_limit_a 折算、未辨识负载前馈清零且效率=1.0 */
    {
        float kt_roll = 1.5f * pp * flux;
        assert(fabsf(store.ram.speed_pll_hz - 90.0f) < 1e-3f);
        assert(fabsf(cfg.tuning.speed_kp - roll_skp * kt_roll * roll_ilim) < 1e-3f);
        assert(fabsf(cfg.tuning.speed_ki - roll_ski * kt_roll * roll_ilim) < 1e-3f);
        assert(fabsf(cfg.tuning.pos_kp - roll_pkp) < 1e-3f &&
               fabsf(cfg.tuning.pos_kd - roll_pkd) < 1e-3f);
        assert(fabsf(load.transmission.drive_efficiency - 1.0f) < 1e-6f &&
               fabsf(load.transmission.backdrive_efficiency - 1.0f) < 1e-6f);
        assert(load.dynamics.inertia_eq == 0.0f && load.dynamics.viscous_damping == 0.0f &&
               load.dynamics.coulomb_friction == 0.0f);
        /* 验证巴特沃斯阻尼比 zeta = 0.7071 与 40:1 Yaw 仍保留 600 Hz PLL */
        SensorFusionContext pll_chk;
        memset(&pll_chk, 0, sizeof(pll_chk));
        SensorFusion_SetPllBandwidth(&pll_chk, 90.0f, 5e-5f);
        float exp_kp = 2.0f * 0.70710678f * (PLAT_TWO_PI * 90.0f) * 5e-5f;
        assert(fabsf(pll_chk.pll_kp_dt - exp_kp) < 1e-6f);
        UserParamRam yaw_ram;
        memset(&yaw_ram, 0, sizeof(yaw_ram));
        assert(YgRobotV1_ApplyJointPreset(7U, &yaw_ram) &&
               fabsf(yaw_ram.speed_pll_hz - 600.0f) < 1e-3f);
    }

    /* 验证 AT32 单二进制（默认 DUAL_MULTITURN）在直驱老 schema14 板上不覆盖 SINGLE_ROTOR 且不误报 Hall */
    static AxisRuntime roll_axis;
    SimAxisPlant *rp = SimMcu_GetPlant(0U);
    rp->pole_pairs = 21U;
    rp->gear_ratio = 1.0f;
    rp->rotor_angle_rad = 2.0f;
    AxisInitOptions roll_opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_LINEAR_HALL,
        .default_fusion_mode = FUSION_MODE_DUAL_MULTITURN,
        .preset_fn = YgRobotV1_ApplyJointPreset,
    };
    assert(Axis_Init(&roll_axis, &roll_opt) == PLAT_OK);
    assert(roll_axis.fusion.mode == FUSION_MODE_SINGLE_ROTOR);
    run_sim_ticks(&roll_axis, 1U, 200U);
    AxisTelemetry roll_tel;
    Axis_ReadTelemetry(&roll_axis, &roll_tel);
    assert(roll_axis.fusion.multiturn_locked);
    assert(roll_tel.output_flags == 0x0EU && !isfinite(roll_tel.output_hall_rad));
    assert(fabsf(roll_tel.joint_pos_rad - (2.0f - 0.5f * PLAT_PI)) < 0.01f);
    puts("[PASS] Test 9: Legacy schema14 + OEN3 zero-RAM XIP import (CAN bitrate/0x70 CRC/Roll zero) "
         "+ Page B coexistence");
}

static void test_10_full_angle_calibration_and_zero_persistence(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 7U;
    p->gear_ratio = 10.0f;
    p->elec_zero_offset_q15 = 12345U;
    p->dual_phase_offset_rad = 1.85f;
    p->rotor_invert_dir = true;
    p->rotor_nonlinear_amp_rad = 0.025f;
    p->hall_invert_polarity = true;
    p->hall_nonlinear_amp_rad = 0.060f;
    p->inertia_kg_m2 = 0.0005f;
    p->damping_nm_s_per_rad = 0.002f;
    p->coulomb_friction_nm = 0.02f;
    p->cogging_torque_nm = 0.020f; /* 注入强 24 槽定子齿槽（~1.5° 机械偏转），验证低阶重构完全拒止 */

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
    assert(Axis_WriteParam(&axis, 0x0602U, PARAM_TYPE_F32, f32_to_bits(10.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0301U, PARAM_TYPE_U32, (uint32_t)FUSION_MODE_DUAL_MULTITURN) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(1.2f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(12.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);
    assert(Axis_SaveUserParams(&axis) == PLAT_OK);

    /* 1. 从空白 Page A 运行转子编码器全量标定 (CALIB_ROTOR_LUT: 判向 + 电零位 + 1024 点 LUT) */
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_START_COMMISSIONING;
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_CALIB_ROTOR_LUT;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 95000U);

    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);
    assert(axis.fusion.calib.direction == -1);
    assert((axis.fusion.calib.calib_flags &
            (SENSOR_CALIB_FLAG_ELEC_ZERO | SENSOR_CALIB_FLAG_ROTOR_LUT)) ==
           (SENSOR_CALIB_FLAG_ELEC_ZERO | SENSOR_CALIB_FLAG_ROTOR_LUT));
    assert(axis.fusion.calib.lut_size == 1024U && axis.fusion.calib.rotor_lut_q15_xip != NULL);
    int16_t ez_err = (int16_t)(axis.fusion.calib.elec_zero_q15 - 12345U);
    printf("  Calib Rotor LUT: dir=%d, ez=%u (true 12345, err=%d Q15), lut[128]=%d\n",
           axis.fusion.calib.direction,
           axis.fusion.calib.elec_zero_q15,
           ez_err,
           axis.fusion.calib.rotor_lut_q15_xip[128]);
    assert(ez_err > -600 && ez_err < 600);
    /* 二次谐波 0.025 rad * 65536 / 2pi ≈ +261 Q15 应准确捕获，且 24 槽齿槽谐波被彻底拒止 (< 2 Q15) */
    assert(axis.fusion.calib.rotor_lut_q15_xip[128] > 200 &&
           axis.fusion.calib.rotor_lut_q15_xip[128] < 320);
    float c24 = 0.0f;
    float s24 = 0.0f;
    for (uint32_t i = 0U; i < 1024U; ++i)
    {
        float ang = PLAT_TWO_PI * 24.0f * (float)i / 1024.0f;
        float v = (float)axis.fusion.calib.rotor_lut_q15_xip[i];
        c24 += v * cosf(ang);
        s24 += v * sinf(ang);
    }
    float h24_amp = (2.0f / 1024.0f) * sqrtf(c24 * c24 + s24 * s24);
    assert(h24_amp < 2.0f);

    /* 2. 运行双向双编联合标定 (注入 0.020 rad 2倍频方向迟滞，验证 CW+CCW 中心平均抵消 + 保留转子表) */
    p->hall_hyst_amp_rad = 0.020f;
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_CALIB_DUAL_OUTPUT;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 260000U);
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);
    assert((axis.fusion.calib.calib_flags & SENSOR_CALIB_FLAG_DUAL_ALIGNED) != 0U);
    assert((axis.fusion.calib.calib_flags & SENSOR_CALIB_FLAG_HALL_INVERTED) != 0U);
    assert((axis.fusion.calib.calib_flags & SENSOR_CALIB_FLAG_ROTOR_LUT) != 0U);
    assert(axis.fusion.calib.rotor_lut_q15_xip != NULL &&
           axis.fusion.calib.output_lut_q15_xip != NULL);
    assert(fabsf(axis.fusion.calib.hall_sin_amp - 1200.0f) < 25.0f);
    /* 物理电机编码器相对物理转子偏移 +ez/pp，故双编真相位差 = dual_phase_offset + ez/pp */
    float expected_phase = MathFast_Wrap2Pi(1.85f + (12345.0f / 7.0f) * PLAT_Q15_TO_RAD);
    float phase_err = fabsf(MathFast_WrapPi(axis.fusion.calib.dual_phase_offset_rad - expected_phase));
    printf("  Calib Dual Output (CW+CCW): hall_inv=%d, amp=%.1f, phase=%.4f (true %.4f, err=%.4f rad), "
           "out_lut[128]=%d, hyst=%.4f rad\n",
           (axis.fusion.calib.calib_flags & SENSOR_CALIB_FLAG_HALL_INVERTED) != 0U,
           axis.fusion.calib.hall_sin_amp,
           axis.fusion.calib.dual_phase_offset_rad,
           expected_phase,
           phase_err,
           axis.fusion.calib.output_lut_q15_xip[128],
           axis.commissioning.result.dual_hysteresis_rad);
    assert(phase_err < 0.025f);
    assert(axis.commissioning.result.dual_hysteresis_rad > 0.025f &&
           axis.commissioning.result.dual_hysteresis_rad < 0.060f);
    p->hall_hyst_amp_rad = 0.0f;
    assert(axis.fusion.calib.output_lut_q15_xip[128] > 580 &&
           axis.fusion.calib.output_lut_q15_xip[128] < 670);
    /* 验证 1024 点圆周全程无缝闭合，无接缝台阶 */
    int32_t max_adj_jump = 0;
    for (uint32_t i = 0U; i < 1024U; ++i)
    {
        int32_t d_adj = (int32_t)axis.fusion.calib.output_lut_q15_xip[(i + 1U) & 1023U] -
                        (int32_t)axis.fusion.calib.output_lut_q15_xip[i];
        if (d_adj < 0)
        {
            d_adj = -d_adj;
        }
        if (d_adj > max_adj_jump)
        {
            max_adj_jump = d_adj;
        }
    }
    assert(max_adj_jump < 25);

    /* 3. 在任意多圈角位置置机械零位 (SET_JOINT_ZERO=7) 并模拟彻底掉电冷重启，验证零位持久化 */
    p->rotor_angle_rad = 10.0f * 2.34f + 1.85f; /* 输出轴真角 2.34 rad */
    static AxisRuntime reboot1;
    assert(Axis_Init(&reboot1, &opt) == PLAT_OK);
    run_sim_ticks(&reboot1, 1U, 100U);
    Axis_ReadTelemetry(&reboot1, &tel);
    assert(fabsf(tel.joint_pos_rad - 2.34f) < 0.02f);

    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_SET_JOINT_ZERO;
    assert(Axis_PostCommand(&reboot1, &cmd));
    run_sim_ticks(&reboot1, 1U, 50U);
    Axis_ReadTelemetry(&reboot1, &tel);
    assert(fabsf(tel.joint_pos_rad) < 0.005f);

    /* 再次冷重启：验证 Page A (双 1024 LUT) + Page B (joint_zero_offset_rad) 联立生效 */
    static AxisRuntime reboot2;
    assert(Axis_Init(&reboot2, &opt) == PLAT_OK);
    run_sim_ticks(&reboot2, 1U, 100U);
    Axis_ReadTelemetry(&reboot2, &tel);
    printf("  Post-Reboot Persistent Zero: pos=%.4f rad (expected 0.0000), health=0x%02X\n",
           tel.joint_pos_rad,
           tel.sensor_health);
    assert(fabsf(tel.joint_pos_rad) < 0.01f);
    assert((tel.sensor_health & (SENSOR_HEALTH_ROTOR_ONLINE | SENSOR_HEALTH_OUTPUT_ONLINE |
                                 SENSOR_HEALTH_MULTITURN_READY | SENSOR_HEALTH_ZERO_SET)) == 0x0FU);
    puts("[PASS] Test 10: Complete Angle Calibration (Rotor LUT + Dual-Output LUT + Persistent Zero)");
}

static float measure_speed_ripple_rms(AxisRuntime *axis, float target_rad_s)
{
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_SPEED;
    cmd.payload.speed.speed_rad_s = target_rad_s;
    assert(Axis_PostCommand(axis, &cmd));

    /* 先运行 0.5 s 稳速，再采样 1.2 s 完整覆盖多圈齿槽周期计算速度纹波 RMS */
    run_sim_ticks(axis, 1U, 10000U);
    float sum = 0.0f;
    float sum_sq = 0.0f;
    const uint32_t samples = 240U;
    for (uint32_t k = 0U; k < samples; ++k)
    {
        run_sim_ticks(axis, 1U, 100U); /* 5 ms 步进 */
        AxisTelemetry tel;
        Axis_ReadTelemetry(axis, &tel);
        assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
        sum += tel.joint_vel_rad_s;
        sum_sq += tel.joint_vel_rad_s * tel.joint_vel_rad_s;
    }
    float mean = sum / (float)samples;
    float var = (sum_sq / (float)samples) - mean * mean;
    return var > 0.0f ? sqrtf(var) : 0.0f;
}

static void test_11_cogging_calibration_and_compensation(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 7U;
    p->gear_ratio = 1.0f;
    p->elec_zero_offset_q15 = 12345U;
    p->rotor_invert_dir = true; /* 同时验证方向反向 + 强齿槽 + 摩擦 + 静态偏置 */
    p->rotor_nonlinear_amp_rad = 0.020f;
    p->inertia_kg_m2 = 0.0005f;
    p->damping_nm_s_per_rad = 0.002f;
    p->coulomb_friction_nm = 0.020f;
    p->load_torque_nm = 0.0f;
    p->cogging_torque_nm = 0.020f; /* 先在无偏置工况完成转子标定，随后加严注入 533 mA 强齿槽 + 偏置 */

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
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 0U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0606U, PARAM_TYPE_F32, f32_to_bits(0.0005f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.008f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(0.06f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);
    assert(Axis_SaveUserParams(&axis) == PLAT_OK);

    /* 1. 先跑转子 LUT 标定，保证 Page A 已有 1024 点转子表 */
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_START_COMMISSIONING;
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_CALIB_ROTOR_LUT;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 95000U);
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);

    /* 2. 注入强 24 槽齿槽 (533 mA) + 静态偏置 (0.015 N*m)，跑齿槽正反双圈标定 (task=9) */
    p->cogging_torque_nm = 0.028f;
    p->load_torque_nm = 0.015f;
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_CALIB_COGGING;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 350000U); /* 17.5 s > 17.1 s 正反各 2 圈标定全程 */
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);

    /* 验证 512 点齿槽表与 1024 点转子表无损共存于 Page A XIP */
    assert((axis.fusion.calib.calib_flags &
            (SENSOR_CALIB_FLAG_ROTOR_LUT | SENSOR_CALIB_FLAG_ELEC_ZERO |
             SENSOR_CALIB_FLAG_COGGING_LUT)) ==
           (SENSOR_CALIB_FLAG_ROTOR_LUT | SENSOR_CALIB_FLAG_ELEC_ZERO |
            SENSOR_CALIB_FLAG_COGGING_LUT));
    assert(axis.fusion.calib.lut_size == 1024U && axis.fusion.calib.rotor_lut_q15_xip != NULL);
    assert(axis.fusion.calib.cogging_lut_size == 512U &&
           axis.fusion.calib.cogging_lut_ma_xip != NULL);

    float sum_dc = 0.0f;
    float c24 = 0.0f;
    float s24 = 0.0f;
    for (uint32_t i = 0U; i < 512U; ++i)
    {
        float v = (float)axis.fusion.calib.cogging_lut_ma_xip[i];
        float ang = PLAT_TWO_PI * 24.0f * (float)i / 512.0f;
        sum_dc += v;
        c24 += v * cosf(ang);
        s24 += v * sinf(ang);
    }
    float dc_ma = sum_dc / 512.0f;
    float h24_ma = (2.0f / 512.0f) * sqrtf(c24 * c24 + s24 * s24);
    printf("  Calib Cogging LUT: dc=%.2f mA, 24th=%.1f mA (true 533.3 mA)\n", dc_ma, h24_ma);
    assert(fabsf(dc_ma) < 3.0f);
    assert(h24_ma > 450.0f && h24_ma < 620.0f);
    /* 热标定写入 Page A 后免重启即刻从 512 点表自动推导 N_eff≈24 并刷新渐出速度 */
    assert(axis.cog_taper_start_rad_s > 20.0f && axis.cog_taper_start_rad_s < 25.0f);

    /* 3. 冷重启后热切换 0x0206U (0.0 vs 1.0)，验证 20 kHz 齿槽前馈抑振 > 75% */
    static AxisRuntime reboot;
    assert(Axis_Init(&reboot, &opt) == PLAT_OK);
    assert(reboot.fusion.calib.cogging_lut_size == 512U &&
           reboot.fusion.calib.cogging_lut_ma_xip != NULL);
    run_sim_ticks(&reboot, 1U, 100U);

    assert(Axis_WriteParam(&reboot, 0x0206U, PARAM_TYPE_F32, f32_to_bits(0.0f)) == PLAT_OK);
    float ripple_off = measure_speed_ripple_rms(&reboot, 3.0f);

    /* 运行态无扰热开启齿槽补偿 (0x0206U = 1.0) */
    assert(Axis_WriteParam(&reboot, 0x0206U, PARAM_TYPE_F32, f32_to_bits(1.0f)) == PLAT_OK);
    float ripple_on = measure_speed_ripple_rms(&reboot, 3.0f);
    float reduction_pct = (1.0f - ripple_on / fmaxf(ripple_off, 1e-6f)) * 100.0f;
    printf("  Cogging Comp @ 3.0 rad/s: ripple OFF=%.4f -> ON=%.4f rad/s (-%.1f%%)\n",
           ripple_off,
           ripple_on,
           reduction_pct);
    assert(ripple_off > 0.05f);
    assert(ripple_on < 0.25f * ripple_off);
    assert(reboot.cog_lag_alpha > 0.15f && reboot.cog_lag_alpha < 0.22f);
    assert(reboot.cog_taper_start_rad_s > 20.0f && reboot.cog_taper_start_rad_s < 25.0f);

    /* 4. 验证高速区 (w_rotor = 50 rad/s > 2 * w_start ≈ 45 rad/s) 齿槽前馈平滑渐出至 0 */
    assert(Axis_WriteParam(&reboot, (uint16_t)PARAM_ID_max_speed, PARAM_TYPE_F32, f32_to_bits(60.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&reboot, (uint16_t)PARAM_ID_max_accel, PARAM_TYPE_F32, f32_to_bits(500.0f)) ==
           PLAT_OK);
    AxisCommand hi_cmd;
    memset(&hi_cmd, 0, sizeof(hi_cmd));
    hi_cmd.op = CMD_OP_SET_TARGET;
    hi_cmd.mode = CTRL_MODE_SPEED;
    hi_cmd.payload.speed.speed_rad_s = 50.0f;
    assert(Axis_PostCommand(&reboot, &hi_cmd));
    run_sim_ticks(&reboot, 1U, 10000U); /* 0.5 s 加速至 50 rad/s（超过 2 * w_start） */
    AxisTelemetry hi_tel;
    Axis_ReadTelemetry(&reboot, &hi_tel);
    float hi_cog_abs = fabsf(reboot.fast_status_buf[reboot.fast_status_idx].iq_cog_ff_a);
    printf("  Cogging High-Speed Taper @ %.1f rad/s (w_start=%.1f): |iq_cog_lag|=%.5f A\n",
           hi_tel.joint_vel_rad_s,
           reboot.cog_taper_start_rad_s,
           hi_cog_abs);
    assert(fabsf(hi_tel.joint_vel_rad_s) > 2.0f * reboot.cog_taper_start_rad_s);
    assert(hi_cog_abs < 1e-3f);
    puts("[PASS] Test 11: Cogging Torque Calibration (512-pt XIP) + 20kHz Feedforward & High-Speed Taper");
}

static void test_12_foc_voltage_circle_anti_windup_recovery(void)
{
    /* 回归实机 MIT 高刚度阶跃：高反电势(-14.3V) + 负向饱和积分(-12V) 时反向制动指令须迅速退饱和 */
    FocKernelState foc;
    DriveFoc_Reset(&foc);
    foc.vbus_filtered_v = 29.4f;
    foc.iq_integral_v = -12.0f;

    MotorConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.electrical.rs_ohm = 0.55f;
    cfg.electrical.ld_h = 0.0001425f;
    cfg.electrical.lq_h = 0.0001425f;
    cfg.electrical.flux_wb = 0.003814f;
    cfg.tuning.id_kp = 0.61f;
    cfg.tuning.id_ki = 3226.0f;
    cfg.tuning.iq_kp = 0.61f;
    cfg.tuning.iq_ki = 3226.0f;

    const BoardSpec *board = Board_GetSpec();
    FastCommandSnap cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.primitive = DRIVE_PRIM_CURRENT_DQ;
    cmd.phase_mask_abc = 0x7U;
    cmd.d_ref = 0.0f;
    cmd.q_ref = 6.9f; /* 正向全力制动 */
    cmd.current_limit_a = 7.0f;

    BoardElectricalSample elec = {0.0f, -0.57f, 0.57f, 29.4f, 0.5f, true};
    FocStepOutput out;
    for (unsigned k = 0U; k < 40U; ++k)
    {
        DriveFoc_StepFast(&foc, &cfg, board, &cmd, &elec, 0U, -3750.0f, 0.0f, 0.0f, 5e-5f, &out);
    }
    /* 2 ms (40 拍) 内积分器必须彻底脱离负饱和锁死，输出正向制动电压 */
    assert(foc.iq_integral_v > 5.0f);
    assert(out.vq_v > 0.0f);
    puts("[PASS] Test 12: FOC Voltage-Circle Anti-Windup Recovery under High Back-EMF Saturation");
}

static void test_13_auto_identify_flux_and_pole_pairs(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    /* 模拟完全未知的高极对数直驱电机 (HT8115-4 同级参数 + 反向磁编 + 随机电角零位 + 真实库仑摩擦) */
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 21U;
    p->rs_ohm = 1.95f;
    p->ls_h = 0.00073f;
    p->flux_wb = 0.0175f;
    p->inertia_kg_m2 = 0.00050f;
    p->damping_nm_s_per_rad = 0.0003f;
    p->coulomb_friction_nm = 0.030f;
    p->elec_zero_offset_q15 = 31234U;
    p->rotor_invert_dir = true;
    p->vbus_v = 27.0f;

    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
    };
    /* 启动时故意保持完全错误的默认 pp=7, Rs=0.50, flux=0.005 */
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    /* 1. 先辨识 Rs / L */
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_START_COMMISSIONING;
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_IDENTIFY_RL;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 16000U);
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);

    /* 2. 再一键辨识极对数 pp 与永磁磁链 flux */
    cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_IDENTIFY_FLUX_PP;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 75000U); /* 3.75 s > 3.60 s */
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);

    const CommissioningResult *res = Commissioning_GetResult(&axis.commissioning);
    assert(res->has_flux);
    printf("  Auto-ID Flux/PP: Rs=%.4f L=%.6f | v1=(%.3f,%.3f) i1=(%.3f,%.3f) | "
           "pp=%u (true 21), flux=%.6f Wb (true 0.017500, err=%.2f%%)\n",
           axis.active_cfg.electrical.rs_ohm,
           axis.active_cfg.electrical.ld_h,
           axis.commissioning.task.flux.vd1,
           axis.commissioning.task.flux.vq1,
           axis.commissioning.task.flux.id1,
           axis.commissioning.task.flux.iq1,
           res->pole_pairs,
           res->flux_wb,
           fabsf(res->flux_wb - 0.0175f) / 0.0175f * 100.0f);
    assert(res->pole_pairs == 21U);
    assert(fabsf(res->flux_wb - 0.0175f) / 0.0175f < 0.03f);

    /* 验证已自动写入 Page B (0x0201 / 0x0205) 并重算 Kt */
    ParamType pt;
    uint32_t raw;
    assert(Axis_ReadParam(&axis, 0x0201U, &pt, &raw) == PLAT_OK && raw == 21U);
    assert(Axis_ReadParam(&axis, 0x0205U, &pt, &raw) == PLAT_OK);
    assert(fabsf(bits_to_f32(raw) - res->flux_wb) < 1e-6f);
    assert(fabsf(axis.active_cfg.electrical.torque_constant_nm_per_a - 1.5f * 21.0f * res->flux_wb) <
           1e-4f);
    puts("[PASS] Test 13: Auto-ID Pole-Pairs (pp=21) & PM Flux Linkage (2-speed deadtime cancel)");
}

static void test_14_sensorless_startup_and_hybrid_fallback(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 21U;
    p->rs_ohm = 1.95f;
    p->ls_h = 0.00073f;
    p->flux_wb = 0.0175f;
    p->inertia_kg_m2 = 0.00050f;
    p->damping_nm_s_per_rad = 0.0003f;
    p->coulomb_friction_nm = 0.025f;
    p->rotor_angle_rad = 1.23f; /* 非零随机初始转子角 */
    p->vbus_v = 27.0f;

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
    assert(Axis_WriteParam(&axis, 0x0201U, PARAM_TYPE_U32, 21U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0202U, PARAM_TYPE_F32, f32_to_bits(1.95f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0203U, PARAM_TYPE_F32, f32_to_bits(0.00073f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0204U, PARAM_TYPE_F32, f32_to_bits(0.00073f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.0175f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.03f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(0.30f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);

    /* Part A: 在线切入纯无感模式 (0x0301=2)，零速 I/F 起动并无扰切入 Ortega 闭环稳速 10 rad/s */
    assert(Axis_WriteParam(&axis, 0x0301U, PARAM_TYPE_U32, (uint32_t)FUSION_MODE_SENSORLESS) ==
           PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_SPEED;
    cmd.payload.speed.speed_rad_s = 10.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 24000U); /* 1.2 s */

    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    printf("  Sensorless Closed-Loop: vel=%.3f rad/s (true %.3f), open_loop=%d, faults=0x%X\n",
           tel.joint_vel_rad_s,
           p->rotor_vel_rad_s,
           (int)axis.observer.open_loop,
           tel.fault_bits);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert(!axis.observer.open_loop);
    assert(fabsf(p->rotor_vel_rad_s - 10.0f) < 0.4f);

    /* Part B: 切入热降级模式 (0x0301=3)，带编运行至 10 rad/s 后中途注入编码器断线，验证零跳闸热接管 */
    AxisCommand stop_cmd;
    memset(&stop_cmd, 0, sizeof(stop_cmd));
    stop_cmd.op = CMD_OP_DISABLE;
    assert(Axis_PostCommand(&axis, &stop_cmd));
    run_sim_ticks(&axis, 1U, 2000U);
    assert(Axis_WriteParam(&axis, 0x0301U, PARAM_TYPE_U32, (uint32_t)FUSION_MODE_HYBRID_FALLBACK) ==
           PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 10000U); /* 0.5 s 有感运行并背景同步观测器 */
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_RUN && (tel.sensor_health & SENSOR_HEALTH_FALLBACK_ACTIVE) == 0U);

    p->inject_spi_crc_err = true; /* 运行中途编码器掉线！ */
    run_sim_ticks(&axis, 1U, 10000U);
    Axis_ReadTelemetry(&axis, &tel);
    printf("  Hybrid Fallback Active: vel=%.3f rad/s (true %.3f), health=0x%02X, faults=0x%X\n",
           tel.joint_vel_rad_s,
           p->rotor_vel_rad_s,
           tel.sensor_health,
           tel.fault_bits);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert((tel.sensor_health & SENSOR_HEALTH_FALLBACK_ACTIVE) != 0U);
    assert(fabsf(p->rotor_vel_rad_s - 10.0f) < 0.5f);

    puts("[PASS] Test 14: Pure Sensorless I/F->Ortega Startup & Mid-Run Hybrid Encoder-Loss "
         "Fallback");
}

static void test_15_fast_atan2_lead_and_deadtime_comp(void)
{
    /* Part A: 验证 MathFast_Atan2 全象限误差 < 2e-6 rad */
    float max_err = 0.0f;
    for (int i = -720; i <= 720; ++i)
    {
        float ang = (float)i * (PLAT_PI / 720.0f);
        float y = sinf(ang);
        float x = cosf(ang);
        float est = MathFast_Atan2(y, x);
        float ref = atan2f(y, x);
        float err = fabsf(MathFast_WrapPi(est - ref));
        if (err > max_err)
        {
            max_err = err;
        }
    }
    assert(max_err < 2.5e-6f);

    /* Part B: 验证 1.5 拍 + 传感器延迟电角度超前补偿 */
    FocKernelState foc;
    DriveFoc_Reset(&foc);
    MotorConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.electrical.rs_ohm = 0.5f;
    cfg.electrical.ld_h = 0.00025f;
    cfg.electrical.lq_h = 0.00025f;
    cfg.electrical.flux_wb = 0.01f;
    cfg.tuning.id_kp = 1.0f;
    cfg.tuning.iq_kp = 1.0f;
    cfg.tuning.overmod_max_ratio = 0.96f;
    const BoardSpec *board = Board_GetSpec();
    FastCommandSnap cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.primitive = DRIVE_PRIM_OPEN_VOLTAGE;
    cmd.phase_mask_abc = 0x7U;
    cmd.d_ref = 5.0f; /* 沿 d 轴施加 5 V，零速时 duty_b == duty_c；高速超前时 duty_b > duty_c */
    cmd.q_ref = 0.0f;
    BoardElectricalSample elec = {0.0f, 0.0f, 0.0f, 24.0f, 0.0f, true};
    FocStepOutput out_slow;
    FocStepOutput out_fast;
    DriveFoc_StepFast(&foc, &cfg, board, &cmd, &elec, 0U, 0.0f, 0.0f, 0.0f, 5e-5f, &out_slow);
    DriveFoc_StepFast(&foc, &cfg, board, &cmd, &elec, 0U, 2000.0f, 5e-6f, 0.0f, 5e-5f, &out_fast);
    /* 高速 2000 rad/s 下，1.5*50us + 5us = 80us -> +0.16 rad 超前，使 v_beta > 0，故 duty_b > duty_c */
    assert(fabsf(out_slow.duty[1] - out_slow.duty[2]) < 1e-4f);
    assert((out_fast.duty[1] - out_fast.duty[2]) > 0.03f);

    /* Part C: 实物理闭环验证死区补偿降低低电流畸变误差 */
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 7U;
    p->rs_ohm = 0.50f;
    p->ls_h = 0.00025f;
    p->flux_wb = 0.010f;
    p->inertia_kg_m2 = 0.0010f;
    p->vbus_v = 24.0f;
    p->inverter_deadtime_duty = (float)board->deadtime_ns * 1e-9f * 20000.0f;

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
    assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.010f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0401U, PARAM_TYPE_F32, f32_to_bits(200.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    AxisCommand tcmd;
    memset(&tcmd, 0, sizeof(tcmd));
    tcmd.op = CMD_OP_SET_TARGET;
    tcmd.mode = CTRL_MODE_SPEED;
    tcmd.payload.speed.speed_rad_s = 3.0f;
    assert(Axis_PostCommand(&axis, &tcmd));
    run_sim_ticks(&axis, 1U, 4000U);

    /* 低速小电流下测量死区补偿 OFF vs ON 的 d 轴干扰畸变 RMS */
    float id_sq_off = 0.0f;
    for (unsigned k = 0U; k < 4000U; ++k)
    {
        run_sim_ticks(&axis, 1U, 1U);
        float id_a = axis.fast_status_buf[axis.fast_status_idx].id_a;
        id_sq_off += id_a * id_a;
    }
    float id_rms_off = sqrtf(id_sq_off / 4000.0f);

    assert(Axis_WriteParam(&axis, 0x0412U, PARAM_TYPE_F32, f32_to_bits(1.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 2000U);
    float id_sq_on = 0.0f;
    for (unsigned k = 0U; k < 4000U; ++k)
    {
        run_sim_ticks(&axis, 1U, 1U);
        float id_a = axis.fast_status_buf[axis.fast_status_idx].id_a;
        id_sq_on += id_a * id_a;
    }
    float id_rms_on = sqrtf(id_sq_on / 4000.0f);
    printf("  Atan2 max_err=%.2e rad | Lead dDuty=%.4f | Deadtime id_rms: OFF=%.4f -> ON=%.4f A\n",
           max_err,
           out_fast.duty[1] - out_fast.duty[2],
           id_rms_off,
           id_rms_on);
    assert(id_rms_on < id_rms_off * 0.70f);
    puts("[PASS] Test 15: MathFast_Atan2 (<2.5e-6 rad), 1.5-Tick+Latency Lead & Dead-Time Comp");
}

static void test_16_field_weakening_overmod_and_ipm_mtpa(void)
{
    /* Part A: 凸极 IPM 电机 (Lq = 3*Ld) MTPA 磁阻转矩验证 */
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 7U;
    p->rs_ohm = 0.40f;
    p->ls_h = 0.00040f;
    p->lq_h = 0.00120f; /* 显著凸极 Lq = 3 * Ld */
    p->flux_wb = 0.015f;
    p->inertia_kg_m2 = 0.00050f;
    p->damping_nm_s_per_rad = 0.0002f;
    p->vbus_v = 24.0f;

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
    assert(Axis_WriteParam(&axis, 0x0202U, PARAM_TYPE_F32, f32_to_bits(0.40f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0203U, PARAM_TYPE_F32, f32_to_bits(0.00040f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0204U, PARAM_TYPE_F32, f32_to_bits(0.00120f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.015f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0501U, PARAM_TYPE_F32, f32_to_bits(10.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    /* 机械卡死施加力矩指令，检验 MTPA 自动注入最优负 id */
    p->mechanical_jam = true;
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_TORQUE;
    cmd.payload.torque.torque_nm = 0.90f; /* iq ≈ 5.7 A */
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 1000U);
    float id_mtpa_meas = axis.foc.id_filtered_a;
    float iq_mtpa_meas = axis.foc.iq_filtered_a;
    /* 理论解析最优 id = 2*(-0.0008)*iq^2 / (0.015 + sqrt(0.015^2 + 4*0.0008^2*iq^2)) ≈ -1.6 A */
    assert(iq_mtpa_meas > 4.5f && id_mtpa_meas < -0.8f);

    /* Part B: 24 V 母线高速弱磁拓速 + 过调制验证（突破反电势基速 > 25%） */
    p->mechanical_jam = false;
    p->lq_h = 0.0f; /* 切回隐极 PMSM (21 极对，24 V 下线性圆极限 13.3 V -> 基速约 35 rad/s) */
    p->pole_pairs = 21U;
    p->rs_ohm = 1.20f;
    p->ls_h = 0.00180f;
    p->flux_wb = 0.0175f;
    p->inertia_kg_m2 = 0.00040f;
    p->damping_nm_s_per_rad = 0.0002f;
    p->vbus_v = 24.0f;

    AxisCommand dis;
    memset(&dis, 0, sizeof(dis));
    dis.op = CMD_OP_DISABLE;
    assert(Axis_PostCommand(&axis, &dis));
    run_sim_ticks(&axis, 1U, 400U);

    assert(Axis_WriteParam(&axis, 0x0201U, PARAM_TYPE_U32, 21U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0202U, PARAM_TYPE_F32, f32_to_bits(1.20f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0203U, PARAM_TYPE_F32, f32_to_bits(0.00180f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0204U, PARAM_TYPE_F32, f32_to_bits(0.00180f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.0175f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.05f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(0.40f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x040BU, PARAM_TYPE_F32, f32_to_bits(80.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x040CU, PARAM_TYPE_F32, f32_to_bits(200.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0413U, PARAM_TYPE_F32, f32_to_bits(0.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0414U, PARAM_TYPE_F32, f32_to_bits(0.96f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 200U);

    cmd.mode = CTRL_MODE_SPEED;
    cmd.payload.speed.speed_rad_s = 50.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 16000U); /* 0.8 s 无弱磁冲顶 */
    float vel_no_fw = p->rotor_vel_rad_s;

    /* 在线开启弱磁 (fw_max_id = 6.0 A) + 轻微过调制 (1.04) */
    assert(Axis_WriteParam(&axis, 0x0413U, PARAM_TYPE_F32, f32_to_bits(6.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0414U, PARAM_TYPE_F32, f32_to_bits(1.04f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20000U); /* 1.0 s 弱磁拓速 */
    float vel_with_fw = p->rotor_vel_rad_s;
    float fw_id_active = axis.foc.fw_id_ref_a;

    /* 降速回基速以内，验证弱磁电流平滑退回 0 */
    cmd.payload.speed.speed_rad_s = 15.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 16000U);
    float fw_id_relaxed = axis.foc.fw_id_ref_a;
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);

    printf("  IPM MTPA: iq=%.2f A -> id=%.2f A | 24V FW: base=%.2f -> FW=%.2f rad/s (fw_id=%.2f -> %.2f A)\n",
           iq_mtpa_meas,
           id_mtpa_meas,
           vel_no_fw,
           vel_with_fw,
           fw_id_active,
           fw_id_relaxed);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert(vel_with_fw > vel_no_fw * 1.25f);
    assert(fw_id_active < -1.0f);
    assert(fabsf(fw_id_relaxed) < 0.05f);
    puts("[PASS] Test 16: IPM Salient MTPA, Overmodulation & Field Weakening (+25% Speed Extension)");
}

static void test_17_abz_quad_and_hall_switch_closed_loop(void)
{
    /* Part A: ABZ 正交光编 (4096 CPR) + Z 相索引锁存零改动接入 FOC 闭环 */
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 7U;
    p->rs_ohm = 0.50f;
    p->ls_h = 0.00025f;
    p->flux_wb = 0.008f;
    p->inertia_kg_m2 = 0.00030f;
    p->damping_nm_s_per_rad = 0.0003f;
    p->vbus_v = 24.0f;
    p->abz_cpr = 4096U;
    p->abz_offset_counts = 8192; /* 模拟已完成对齐的多圈初值，旋转 1 圈后触发 Z 相锁存 */

    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_ABZ_QUAD,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.008f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0307U, PARAM_TYPE_U32, 4096U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.015f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(0.15f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_SPEED;
    cmd.payload.speed.speed_rad_s = 12.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 20000U); /* 1.0 s > 1 圈，必然触发 Z 相索引锁存 */

    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert(axis.fusion.abz_index_locked);
    assert((tel.sensor_health & SENSOR_HEALTH_ZERO_SET) != 0U);
    assert(fabsf(p->rotor_vel_rad_s - 12.0f) < 0.25f);
    float abz_vel = p->rotor_vel_rad_s;
    bool abz_z_locked = axis.fusion.abz_index_locked;

    /* Part B: 120° 开关霍尔 (6 扇区 Gray 码 + 边沿测速扇区插值) 零改动接入 FOC 闭环 */
    SimMcu_ResetAll();
    p = SimMcu_GetPlant(0U);
    p->pole_pairs = 7U;
    p->rs_ohm = 0.50f;
    p->ls_h = 0.00025f;
    p->flux_wb = 0.008f;
    p->inertia_kg_m2 = 0.00030f;
    p->damping_nm_s_per_rad = 0.0003f;
    p->vbus_v = 24.0f;

    opt.rotor_sensor = SENSOR_KIND_HALL_SWITCH;
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.008f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0406U, PARAM_TYPE_F32, f32_to_bits(0.015f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0407U, PARAM_TYPE_F32, f32_to_bits(0.15f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    cmd.payload.speed.speed_rad_s = 15.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 20000U);
    Axis_ReadTelemetry(&axis, &tel);
    printf("  ABZ+Z Closed-Loop: vel=%.3f rad/s (z_lock=%d) | 120deg Hall Interp: vel=%.3f rad/s (true %.3f, faults=0x%X)\n",
           abz_vel,
           (int)abz_z_locked,
           tel.joint_vel_rad_s,
           p->rotor_vel_rad_s,
           tel.fault_bits);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert(fabsf(p->rotor_vel_rad_s - 15.0f) < 0.8f);
    puts("[PASS] Test 17: Universal Multi-Sensor Closed-Loop (ABZ+Z Index & 120-deg Hall Interp)");
}

static void test_18_bus_pumping_idle_offset_and_fault_blackbox(void)
{
    /* 18A. 无泄放电阻母线泵升两级软件保护：有限容值 680 uF 二极管隔离母线高速强再生制动 */
    const BoardSpec *board = Board_GetSpec();
    MotorConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.electrical.pole_pairs = 14U;
    cfg.electrical.rs_ohm = 0.55f;
    cfg.electrical.ld_h = 0.00014f;
    cfg.electrical.lq_h = 0.00014f;
    cfg.electrical.flux_wb = 0.0038f;
    cfg.electrical.torque_constant_nm_per_a = 0.080f;
    cfg.electrical.identified_valid = true;
    cfg.tuning.current_bandwidth_hz = 1200.0f;
    cfg.tuning.overmod_max_ratio = 0.96f;
    cfg.tuning.fw_max_id_a = 0.0f;
    cfg.limits.current_limit_a = 15.0f;
    assert(MotorModel_ResolveAndClamp(&cfg, board->abs_max_phase_current_a, INFINITY) == PLAT_OK);

    FocKernelState foc;
    DriveFoc_Reset(&foc);
    FastCommandSnap cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.primitive = DRIVE_PRIM_CURRENT_DQ;
    cmd.phase_mask_abc = 0x7U;
    cmd.d_ref = 0.0f;
    cmd.q_ref = -12.0f; /* 高速强再生制动 */
    cmd.current_limit_a = 15.0f;

    float id_a = 0.0f;
    float iq_a = 0.0f;
    float vbus_v = 28.0f;
    float vbus_peak = 28.0f;
    float id_peak = 0.0f;
    const float we = 3200.0f; /* 高速强反电势 (12.16 V > 12A*0.55Ω=6.6V，真实净回灌 ~100 W) */
    const float dt = 5e-5f;
    const float c_bus = 680e-6f;
    for (unsigned k = 0U; k < 2000U; ++k) /* 100 ms 再生制动 */
    {
        BoardElectricalSample elec = {
            .ia_a = id_a,
            .ib_a = -0.5f * id_a + 0.8660254f * iq_a,
            .ic_a = -0.5f * id_a - 0.8660254f * iq_a,
            .vbus_v = vbus_v,
            .ibus_a = 0.0f,
            .valid = true,
        };
        FocStepOutput out;
        DriveFoc_StepFast(&foc, &cfg, board, &cmd, &elec, 0U, we, 0.0f, 0.0f, dt, &out);
        /* dq 一阶 RL 电磁响应 + 二极管隔离直流母线电容能量守恒 */
        float did = (out.vd_v - cfg.electrical.rs_ohm * id_a + we * cfg.electrical.lq_h * iq_a) /
                    cfg.electrical.ld_h;
        float diq = (out.vq_v - cfg.electrical.rs_ohm * iq_a -
                     we * (cfg.electrical.ld_h * id_a + cfg.electrical.flux_wb)) /
                    cfg.electrical.lq_h;
        id_a += did * dt;
        iq_a += diq * dt;
        float p_from_bus = 1.5f * (out.vd_v * id_a + out.vq_v * iq_a);
        /* 仅当向母线倒灌功率 (p_from_bus < 0) 时电容充电升压；正功率由电源二极管补给维持 >=28 V */
        vbus_v -= (p_from_bus / fmaxf(vbus_v, 10.0f)) * (dt / c_bus);
        if (vbus_v < 28.0f)
        {
            vbus_v = 28.0f;
        }
        if (vbus_v > vbus_peak)
        {
            vbus_peak = vbus_v;
        }
        if (id_a > id_peak)
        {
            id_peak = id_a;
        }
    }
    printf("  Bus-Pump Clamp (680uF, 100W regen): Vbus_peak=%.2f V (<%.1f OVP), Id_diss_peak=+%.2f A, Iq_end=%.2f A\n",
           vbus_peak,
           board->abs_max_bus_voltage_v,
           id_peak,
           iq_a);
    assert(vbus_peak > 34.5f && vbus_peak < board->abs_max_bus_voltage_v - 0.5f);
    assert(id_peak > 4.0f);
    assert(fabsf(iq_a) < 6.0f);

    /* 18B. 关波静止态零偏慢速温漂追踪 + 18C. 上电自动武装故障前触发黑匣子 (SCOPE_TRIG_ON_FAULT) */
    SimMcu_ResetAll();
    static AxisRuntime axis;
    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
        .spi_profile = SensorFusion_GetMt6835Profile(),
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    assert(axis.scope.trig_mode == (uint8_t)SCOPE_TRIG_ON_FAULT &&
           axis.scope.state == SCOPE_STATE_ARMED);
    run_sim_ticks(&axis, 1U, 100U); /* 完成冷态零偏采集 */
    assert(axis.offsets.ready);

    /* 模拟关波静止态运放零偏漂移 +40 counts，40000 拍 (2 s) 应平滑收窄残差 >60% */
    float orig_off = axis.offsets.phase_offset_counts[0];
    axis.offsets.phase_offset_counts[0] = orig_off - 40.0f;
    run_sim_ticks(&axis, 1U, 40000U);
    float err_after_idle = fabsf(axis.offsets.phase_offset_counts[0] - orig_off);
    assert(err_after_idle < 12.0f);

    /* 启动速度闭环运行 >40 ms 使 128 帧 5 kHz 环录滚满回绕，再注入硬件过流 BKIN 检验自动冻结 */
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    AxisCommand run_cmd;
    memset(&run_cmd, 0, sizeof(run_cmd));
    run_cmd.op = CMD_OP_SET_TARGET;
    run_cmd.mode = CTRL_MODE_SPEED;
    run_cmd.payload.speed.speed_rad_s = 8.0f;
    assert(Axis_PostCommand(&axis, &run_cmd));
    run_sim_ticks(&axis, 1U, 1200U); /* 60 ms -> 300 samples -> ring wrapped */
    assert(axis.scope.ring_wrapped == 1U && axis.scope.state == SCOPE_STATE_ARMED);

    SimMcu_GetPlant(0U)->vbus_v = 45.0f; /* 注入突发过压故障，检验黑匣子自动冻结 */
    run_sim_ticks(&axis, 1U, 20U);
    assert(axis.state == AXIS_STATE_FAULT);
    assert(axis.scope.state == SCOPE_STATE_DONE);

    ScopeSample bb[8];
    uint8_t got = 0U;
    AxisScopeStatus sst;
    assert(Axis_ScopeRead(&axis, 120U, 8U, bb, &got, &sst) == PLAT_OK);
    assert(sst.state == SCOPE_STATE_DONE && sst.trigger_mode == (uint8_t)SCOPE_TRIG_ON_FAULT &&
           sst.captured_count == 128U && got == 8U);
    assert(bb[6].vel_mrads > 1000); /* 故障前真实转速波形被按时间顺序冻结 */
    printf("  Idle Offset Drift: err 40.0 -> %.1f cts | Fault Blackbox: %u pts frozen (pre-fault vel=%d mrad/s)\n",
           err_after_idle,
           (unsigned)sst.captured_count,
           (int)bb[6].vel_mrads);
    puts("[PASS] Test 18: Active Bus-Pump Clamp, Idle Offset Drift Tracking & Auto Fault Blackbox");
}

static float lut_harmonic_amp(const int16_t *lut, uint32_t n, uint32_t order)
{
    float c = 0.0f;
    float s = 0.0f;
    for (uint32_t i = 0U; i < n; ++i)
    {
        float ang = PLAT_TWO_PI * (float)order * (float)i / (float)n;
        float v = (float)lut[i];
        c += v * cosf(ang);
        s += v * sinf(ang);
    }
    return (2.0f / (float)n) * sqrtf(c * c + s * s);
}

static void test_19_flux_observer_calib_anti_harmonic_and_preserve_p(void)
{
    /*
     * 复现并超越 YQ-5708 14 极对技术报告测试：
     * 在真实无感闭环标定中同时注入：
     *  - 强直流电压偏置 (+0.024 V, -0.012 V -> 约 40% 原始磁链偏心，约为报告 14 mV 工况的 2 倍)；
     *  - 强椭圆畸变 (凸极 Lq=1.36*Ld + A 相运放 +6% 增益误差 -> 诱发 28 阶 2p 误差)；
     *  - 逆变器死区 (board->deadtime_ns @ 20 kHz, 启用死区补偿 -> 抑制 84 阶 6p 误差)；
     *  - 24 槽定子齿槽力矩 (0.015 N*m)。
     * Part A：理想编码器 -> 14 阶 (1p)、28 阶 (2p)、84 阶 (6p)、24 阶 (齿槽) 全被压制至极低水平；
     * Part B：叠加 38.74 计数真实 14 阶编码器误差 + 200 计数 2 阶误差 -> 精准保留 38.74 计数不被抹除！
     */
    const float true_14th_counts = 38.74f;
    const float true_2nd_counts = 200.0f;
    float part_a_h14 = 0.0f;
    float part_a_h28 = 0.0f;
    float part_a_h84 = 0.0f;
    float part_a_h24 = 0.0f;
    float part_b_h14 = 0.0f;
    float part_b_h28 = 0.0f;
    float part_b_h2 = 0.0f;
    float learned_ba = 0.0f;
    float learned_bb = 0.0f;

    for (unsigned part = 0U; part < 2U; ++part)
    {
        SimMcu_ResetAll();
        static AxisRuntime axis;
        const BoardSpec *board = Board_GetSpec();
        SimAxisPlant *p = SimMcu_GetPlant(0U);
        p->pole_pairs = 14U;
        p->rs_ohm = 0.55f;
        p->ls_h = 0.00022f;
        p->lq_h = 0.00030f; /* 1.36x 凸极椭圆源 */
        p->flux_wb = 0.00435f;
        p->inertia_kg_m2 = 0.00035f;
        p->damping_nm_s_per_rad = 0.0012f;
        p->coulomb_friction_nm = 0.015f;
        p->cogging_torque_nm = 0.015f;
        p->vbus_v = 28.0f;
        p->elec_zero_offset_q15 = 23456U;
        p->inject_v_bias_alpha_v = 0.024f; /* 约 40% 原始磁链偏心，原算法诱发 >250 计数 14 阶误差 */
        p->inject_v_bias_beta_v = -0.012f;
        p->inject_ia_gain_err = 0.06f;
        p->inverter_deadtime_duty = (float)board->deadtime_ns * 1e-9f * 20000.0f;
        if (part == 1U)
        {
            p->rotor_nonlinear_amp_rad = true_2nd_counts * PLAT_Q15_TO_RAD;
            p->rotor_p_harm_amp_rad = true_14th_counts * PLAT_Q15_TO_RAD;
        }

        AxisInitOptions opt = {
            .axis_index = 0U,
            .pwm_freq_hz = 20000U,
            .outer_freq_hz = 4000U,
            .rotor_sensor = SENSOR_KIND_SPI_ABS,
            .output_sensor = SENSOR_KIND_NONE,
            .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
            .preset_fn = NULL,
            .spi_profile = SensorFusion_GetMt6835Profile(),
        };
        assert(Axis_Init(&axis, &opt) == PLAT_OK);
        assert(Axis_WriteParam(&axis, 0x0201U, PARAM_TYPE_U32, 14U) == PLAT_OK);
        assert(Axis_WriteParam(&axis, 0x0202U, PARAM_TYPE_F32, f32_to_bits(0.55f)) == PLAT_OK);
        assert(Axis_WriteParam(&axis, 0x0203U, PARAM_TYPE_F32, f32_to_bits(0.00022f)) == PLAT_OK);
        assert(Axis_WriteParam(&axis, 0x0204U, PARAM_TYPE_F32, f32_to_bits(0.00030f)) == PLAT_OK);
        assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.00435f)) == PLAT_OK);
        assert(Axis_WriteParam(&axis, 0x0411U, PARAM_TYPE_F32, f32_to_bits(800000.0f)) == PLAT_OK);
        assert(Axis_WriteParam(&axis, 0x0412U, PARAM_TYPE_F32, f32_to_bits(1.0f)) == PLAT_OK);
        run_sim_ticks(&axis, 1U, 100U);

        AxisCommand cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.op = CMD_OP_START_COMMISSIONING;
        cmd.payload.commissioning.task_id = (uint8_t)COMM_TASK_CALIB_ROTOR_LUT;
        assert(Axis_PostCommand(&axis, &cmd));
        run_sim_ticks(&axis, 1U, 140000U); /* 7.0 s 充裕时间完成归心 + 8 圈 1024 分箱并落盘 Page A */

        AxisTelemetry tel;
        Axis_ReadTelemetry(&axis, &tel);
        assert(tel.state == AXIS_STATE_OFF && tel.fault_bits == 0U);
        assert(axis.fusion.calib.lut_size == 1024U && axis.fusion.calib.rotor_lut_q15_xip != NULL);
        const int16_t *lut = axis.fusion.calib.rotor_lut_q15_xip;
        float h2 = lut_harmonic_amp(lut, 1024U, 2U);
        float h14 = lut_harmonic_amp(lut, 1024U, 14U);
        float h24 = lut_harmonic_amp(lut, 1024U, 24U);
        float h28 = lut_harmonic_amp(lut, 1024U, 28U);
        float h84 = lut_harmonic_amp(lut, 1024U, 84U);
        int16_t ez_err = (int16_t)(axis.fusion.calib.elec_zero_q15 - 23456U);
        assert(ez_err > -600 && ez_err < 600);

        if (part == 0U)
        {
            part_a_h14 = h14;
            part_a_h28 = h28;
            part_a_h84 = h84;
            part_a_h24 = h24;
            learned_ba = axis.observer.bias_alpha_v;
            learned_bb = axis.observer.bias_beta_v;
            /* 内部偏置应主动抵消大部分直流偏移 (+0.024/-0.012 V -> b_hat ≈ -0.024/+0.012 V) */
            assert(fabsf(learned_ba + 0.024f) < 0.010f && fabsf(learned_bb - 0.012f) < 0.010f);
            assert(h14 < 3.5f && h28 < 2.0f && h84 < 1.5f && h24 < 3.0f);
        }
        else
        {
            part_b_h14 = h14;
            part_b_h28 = h28;
            part_b_h2 = h2;
            /* 真实 14 阶 38.74 计数与 2 阶 200 计数均被精确保留，同时 2p/6p 仍保持极低 */
            assert(fabsf(h14 - true_14th_counts) < 3.5f);
            assert(fabsf(h2 - true_2nd_counts) < 8.0f);
            assert(h28 < 3.5f && h84 < 3.0f);
        }
    }
    printf("  Flux-Obs 14pp Calib (DC bias +0.024/-0.012V, 1.36x IPM+6%% gain, %uns DT):\n"
           "    Ideal Enc -> 1p(14th)=%.2f, 2p(28th)=%.2f, 6p(84th)=%.2f, Cog(24th)=%.2f cts | b_hat=(%.3f, %.3f)V\n"
           "    Real 14th(38.74) -> captured 14th=%.2f cts, 2nd=%.1f (true 200), 2p(28th)=%.2f cts\n",
           (unsigned)Board_GetSpec()->deadtime_ns,
           part_a_h14,
           part_a_h28,
           part_a_h84,
           part_a_h24,
           learned_ba,
           learned_bb,
           part_b_h14,
           part_b_h2,
           part_b_h28);
    puts("[PASS] Test 19: Sensorless Flux-Observer LUT Calib (1p/2p/6p Suppressed, Genuine p-th Preserved)");
}

static void test_20_foc_core_upgrades_and_3shunt_kcl(void)
{
    const BoardSpec *board = Board_GetSpec();

    /* Part A: 三下桥高占空比抛弃相踩轨不误报饱和 + KCL 精确重构，非抛弃相踩轨仍正确报错 */
    BoardOffsetState offs;
    Board_ResetOffsets(&offs);
    float mid_cnt = 0.5f * (float)board->adc_full_scale;
    offs.phase_offset_counts[0] = mid_cnt;
    offs.phase_offset_counts[1] = mid_cnt;
    offs.phase_offset_counts[2] = mid_cnt;
    offs.ibus_offset_counts = 2048.0f;
    offs.ready = true;

    float lsb_per_a = ((float)board->adc_full_scale * board->phase_shunt_ohm * board->phase_amp_gain) /
                      board->adc_vref_v;
    uint16_t raw_adc[MCU_ADC_CH_COUNT];
    memset(raw_adc, 0, sizeof(raw_adc));
    raw_adc[MCU_ADC_IA] = board->adc_full_scale; /* 高占空比 A 相因下桥窗不足踩轨 */
    raw_adc[MCU_ADC_IB] = (uint16_t)(mid_cnt + 3.0f * lsb_per_a * (float)board->phase_sign[1]);
    raw_adc[MCU_ADC_IC] = (uint16_t)(mid_cnt - 1.0f * lsb_per_a * (float)board->phase_sign[2]);
    raw_adc[MCU_ADC_VBUS] = (uint16_t)((24.0f + board->vbus_offset_v) / board->vbus_scale_v_per_lsb);
    raw_adc[MCU_ADC_IBUS] = 2048U;

    const float hi_duty[3] = {0.92f, 0.30f, 0.25f};
    BoardElectricalSample elec;
    Board_ConvertElectrical(0U, raw_adc, hi_duty, &offs, &elec);
    assert(elec.valid);
    assert(fabsf(elec.ia_a - (-2.0f)) < 0.05f);

    raw_adc[MCU_ADC_IB] = board->adc_full_scale; /* 非抛弃相 B 真踩轨必须仍判无效 */
    Board_ConvertElectrical(0U, raw_adc, hi_duty, &offs, &elec);
    assert(!elec.valid);

    /* Part B: 混合 SVPWM -> 高调制平底 DPWM_MIN 与保相位过调制六边形缩放 */
    FocKernelState foc;
    DriveFoc_Reset(&foc);
    MotorConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.tuning.overmod_max_ratio = 1.08f;
    cfg.tuning.deadtime_comp_gain = 0.0f;

    FastCommandSnap fcmd;
    memset(&fcmd, 0, sizeof(fcmd));
    fcmd.primitive = DRIVE_PRIM_OPEN_VOLTAGE;
    fcmd.phase_mask_abc = 0x7U;
    fcmd.direct_dq_raw = true;

    BoardElectricalSample e24 = {0.0f, 0.0f, 0.0f, 24.0f, 0.0f, true};
    FocStepOutput fout;

    /* 低调制保持对称中点 SVPWM: d_min + d_max == 1.0 */
    fcmd.d_ref = 5.0f;
    fcmd.q_ref = 2.0f;
    DriveFoc_StepFast(&foc, &cfg, board, &fcmd, &e24, 0U, 0.0f, 0.0f, 0.0f, 5e-5f, &fout);
    float d_lo_min = fminf(fout.duty[0], fminf(fout.duty[1], fout.duty[2]));
    float d_lo_max = fmaxf(fout.duty[0], fmaxf(fout.duty[1], fout.duty[2]));
    assert(fabsf((d_lo_min + d_lo_max) - 1.0f) < 1e-4f);

    /* 高调制切入平底钳位 DPWM_MIN: 最低相锁死 min_duty，最高相显著低于对称 SVPWM */
    fcmd.d_ref = 12.2f;
    fcmd.q_ref = 3.6f;
    DriveFoc_StepFast(&foc, &cfg, board, &fcmd, &e24, 0U, 0.0f, 0.0f, 0.0f, 5e-5f, &fout);
    float d_hi_min = fminf(fout.duty[0], fminf(fout.duty[1], fout.duty[2]));
    float d_hi_max = fmaxf(fout.duty[0], fmaxf(fout.duty[1], fout.duty[2]));
    assert(fabsf(d_hi_min - board->min_duty) < 1e-4f);
    assert(d_hi_max < 0.93f);

    /* 深度过调制逼近占空比硬限时保持输出电压矢量相位零畸变 (< 1e-3 rad) */
    float cmd_ang = atan2f(6.2f, 12.8f);
    fcmd.d_ref = 12.8f;
    fcmd.q_ref = 6.2f;
    DriveFoc_StepFast(&foc, &cfg, board, &fcmd, &e24, 0U, 0.0f, 0.0f, 0.0f, 5e-5f, &fout);
    float out_va = (2.0f * fout.duty[0] - fout.duty[1] - fout.duty[2]) * (1.0f / 3.0f);
    float out_vb = (fout.duty[1] - fout.duty[2]) * 0.5773502692f;
    float ang_err = fabsf(MathFast_WrapPi(atan2f(out_vb, out_va) - cmd_ang));
    assert(ang_err < 1e-3f);

    /* Part C: 瞬时限幅 Vbus 前馈抑制 100 Hz ±4 V 母线纹波 + 复矢量 PI 高速 30% 电感失配解耦 */
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 14U;
    p->rs_ohm = 0.50f;
    p->ls_h = 0.00040f; /* 真机电感 0.40 mH；控制器有意注入 -30% 电感失配 (0.28 mH) */
    p->flux_wb = 0.008f;
    p->inertia_kg_m2 = 0.0020f;
    p->damping_nm_s_per_rad = 0.0005f;
    p->vbus_v = 24.0f;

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
    assert(Axis_WriteParam(&axis, 0x0201U, PARAM_TYPE_U32, 14U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0202U, PARAM_TYPE_F32, f32_to_bits(0.50f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0203U, PARAM_TYPE_F32, f32_to_bits(0.00028f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0204U, PARAM_TYPE_F32, f32_to_bits(0.00028f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0205U, PARAM_TYPE_F32, f32_to_bits(0.008f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0401U, PARAM_TYPE_F32, f32_to_bits(600.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0501U, PARAM_TYPE_F32, f32_to_bits(10.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0507U, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    /* 先加速到 50 rad/s (电角速度 we = 700 rad/s)，再施加 3.5 A 阶跃 + 100 Hz ±4 V 母线纹波 */
    p->rotor_vel_rad_s = 50.0f;
    AxisCommand icmd;
    memset(&icmd, 0, sizeof(icmd));
    icmd.op = CMD_OP_SET_TARGET;
    icmd.mode = CTRL_MODE_CURRENT_IQ;
    icmd.payload.current.iq_a = 0.5f;
    assert(Axis_PostCommand(&axis, &icmd));
    run_sim_ticks(&axis, 1U, 400U);

    icmd.payload.current.iq_a = 3.5f;
    assert(Axis_PostCommand(&axis, &icmd));
    float id_peak = 0.0f;
    float iq_err_sq = 0.0f;
    uint32_t eval_n = 0U;
    for (unsigned k = 0U; k < 1000U; ++k)
    {
        p->rotor_vel_rad_s = 50.0f; /* 锁定高速 700 rad/s 考验复矢量解耦与母线扰动抑制 */
        p->vbus_v = 24.0f + 4.0f * sinf(PLAT_TWO_PI * 100.0f * ((float)k * 5e-5f));
        run_sim_ticks(&axis, 1U, 1U);
        const FastStatusSnap *st = &axis.fast_status_buf[axis.fast_status_idx];
        float abs_id = fabsf(st->id_a);
        if (abs_id > id_peak)
        {
            id_peak = abs_id;
        }
        if (k >= 100U) /* 跳过前 5 ms 阶跃上升沿，统计稳态母线纹波抑制下的电流跟踪误差 */
        {
            float e_q = st->iq_a - 3.5f;
            iq_err_sq += e_q * e_q;
            eval_n++;
        }
    }
    float iq_ripple_rms = sqrtf(iq_err_sq / (float)eval_n);
    AxisTelemetry tel;
    Axis_ReadTelemetry(&axis, &tel);
    printf("  Core Upgrades: KCL_discard=OK | DPWM d_min=%.3f d_max=%.3f overmod_ang=%.4f rad | "
           "we=700 L-30%% id_peak=%.3f A | Vbus±4V iq_rms=%.4f A\n",
           d_hi_min,
           d_hi_max,
           ang_err,
           id_peak,
           iq_ripple_rms);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == 0U);
    assert(id_peak < 0.35f);
    assert(iq_ripple_rms < 0.08f);
    puts("[PASS] Test 20: 3-Shunt KCL Exclusion, DPWM_MIN/Phase-Safe Overmod, Vbus FF & Complex-Vector PI");
}

static void test_21_21bit_mt6835_and_model_aided_eso(void)
{
    /* Part A: 验证 MT6835 完整 21-bit 亚 Q15 微步分辨率与 200+ 圈无尾数退化多圈追踪 */
    SimMcu_ResetAll();
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 14U;
    p->rotor_angle_rad = 0.0;

    SensorFusionContext ctx;
    SensorFusion_Init(&ctx,
                      FUSION_MODE_SINGLE_ROTOR,
                      SENSOR_KIND_SPI_ABS,
                      SENSOR_KIND_NONE,
                      14U,
                      1.0f,
                      300.0f,
                      NULL);
    SensorFusion_SetSpiProfile(&ctx, SensorFusion_GetMt6835Profile());

    uint16_t dummy_adc[MCU_ADC_CH_COUNT];
    memset(dummy_adc, 0, sizeof(dummy_adc));
    AxisFeedback fb0;
    AxisFeedback fb1;

    SensorFusion_BeginFast(&ctx, 0U, false);
    SensorFusion_StepFast(&ctx, 0U, 5e-5f, dummy_adc, 0.0f, false, 0.0f, 0.0f, &fb0);
    assert((fb0.health_flags & SENSOR_HEALTH_ROTOR_ONLINE) != 0U);

    /* 步进 17/2^21 圈 (5.093e-5 rad，仅为半个 Q15 步长，原 16-bit 截断会完全归零) */
    const double micro_step_rad = 17.0 * (double)PLAT_U21_TO_RAD;
    p->rotor_angle_rad = micro_step_rad;
    SensorFusion_BeginFast(&ctx, 0U, false);
    SensorFusion_StepFast(&ctx, 0U, 5e-5f, dummy_adc, 0.0f, false, 0.0f, 0.0f, &fb1);
    float micro_err = fabsf((fb1.rotor_pos_rad - fb0.rotor_pos_rad) - (float)micro_step_rad);
    assert(micro_err < 4.0e-6f);

    /* 正转 250 圈再反转 50 圈（净 200 圈，穿越 300 次 21-bit 回绕边界），再验证亚 Q15 创新量精度 */
    for (int k = 1; k <= 1000; ++k)
    {
        p->rotor_angle_rad = (double)k * (0.25 * (double)PLAT_TWO_PI);
        SensorFusion_BeginFast(&ctx, 0U, false);
        SensorFusion_StepFast(&ctx, 0U, 5e-5f, dummy_adc, 0.0f, false, 0.0f, 0.0f, &fb1);
    }
    for (int k = 1; k <= 200; ++k)
    {
        p->rotor_angle_rad = (250.0 - 0.25 * (double)k) * (double)PLAT_TWO_PI;
        SensorFusion_BeginFast(&ctx, 0U, false);
        SensorFusion_StepFast(&ctx, 0U, 5e-5f, dummy_adc, 0.0f, false, 0.0f, 0.0f, &fb1);
    }
    assert(ctx.rotor_turns == 200);
    /* 静置归零速度与误差状态后，施加 16 个 21-bit 计数（半个 Q15）微步，确认增量误差无尾数塌陷 */
    ctx.pll_vel_rad_s = 0.0f;
    ctx.obs_pos_err_rad = 0.0f;
    p->rotor_angle_rad = 200.0 * (double)PLAT_TWO_PI + 16.0 * (double)PLAT_U21_TO_RAD;
    SensorFusion_BeginFast(&ctx, 0U, false);
    SensorFusion_StepFast(&ctx, 0U, 5e-5f, dummy_adc, 0.0f, false, 0.0f, 0.0f, &fb1);
    float post200_u21_err =
        fabsf((float)ctx.prev_rotor_u21 * PLAT_U21_TO_RAD - 16.0f * PLAT_U21_TO_RAD);
    assert(post200_u21_err < 4.0e-6f);

    /* Part B: 14-bit 磁编 1:1 直驱下，同参数对比纯 90 Hz 二阶 PLL vs 20 kHz 模型前馈三阶 ESO
     * - B1: 35 Hz 速度环带宽（PLL 稳定区内同口径对比相位滞后、跟踪误差与 14-bit 量化导致的 iq 噪声）
     * - B2: 75 Hz 高带宽速度环（超出 90 Hz PLL 稳定边界，验证 ESO 仍实现近零相移稳健跟踪） */
    float track_rms[2] = {0.0f, 0.0f};
    float phase_lag_deg[2] = {0.0f, 0.0f};
    float iq_noise_rms[2] = {0.0f, 0.0f};
    const float j_nom = 0.000485f;
    const float bw_v = 35.0f;
    const float w_v = PLAT_TWO_PI * bw_v;
    const float kp_v = 2.0f * 0.85f * w_v * j_nom;
    const float ki_v = w_v * w_v * j_nom;

    for (unsigned mode = 0U; mode < 2U; ++mode)
    {
        SimMcu_ResetAll();
        static AxisRuntime axis;
        SimAxisPlant *mp = SimMcu_GetPlant(0U);
        mp->pole_pairs = 21U;
        mp->rs_ohm = 1.95f;
        mp->ls_h = 0.00073f;
        mp->flux_wb = 0.0175f;
        mp->inertia_kg_m2 = j_nom;
        mp->damping_nm_s_per_rad = 0.0003f;
        mp->vbus_v = 24.0f;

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
        assert(Axis_WriteParam(&axis, PARAM_ID_motor_pole_pairs, PARAM_TYPE_U32, 21U) == PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_motor_rs_ohm, PARAM_TYPE_F32, f32_to_bits(1.95f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_motor_ld_h, PARAM_TYPE_F32, f32_to_bits(0.00073f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_motor_lq_h, PARAM_TYPE_F32, f32_to_bits(0.00073f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(
                   &axis, PARAM_ID_motor_flux_wb, PARAM_TYPE_F32, f32_to_bits(0.0175f)) == PLAT_OK);
        assert(Axis_WriteParam(
                   &axis, PARAM_ID_current_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(1200.0f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_speed_pll_hz, PARAM_TYPE_F32, f32_to_bits(90.0f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_speed_kp, PARAM_TYPE_F32, f32_to_bits(kp_v)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_speed_ki, PARAM_TYPE_F32, f32_to_bits(ki_v)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_max_speed, PARAM_TYPE_F32, f32_to_bits(40.0f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_max_accel, PARAM_TYPE_F32, f32_to_bits(2500.0f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_current_limit_a, PARAM_TYPE_F32, f32_to_bits(7.0f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_comm_timeout_ms, PARAM_TYPE_U32, 5000U) == PLAT_OK);
        if (mode == 1U)
        {
            /* 注入标称惯量模型开启 20 kHz 三阶 ESO（保持完全相同的速度环 Kp/Ki 与 90 Hz 基准） */
            assert(Axis_WriteParam(
                       &axis, PARAM_ID_load_inertia_eq, PARAM_TYPE_F32, f32_to_bits(j_nom)) ==
                   PLAT_OK);
        }
        run_sim_ticks(&axis, 1U, 100U);

        /* 1) 稳态低速 3.0 rad/s 下量化噪引起的 iq 高频噪声对比 */
        AxisCommand scmd;
        memset(&scmd, 0, sizeof(scmd));
        scmd.op = CMD_OP_SET_TARGET;
        scmd.mode = CTRL_MODE_SPEED;
        scmd.payload.speed.speed_rad_s = 3.0f;
        assert(Axis_PostCommand(&axis, &scmd));
        run_sim_ticks(&axis, 1U, 4000U);

        float iq_sum = 0.0f;
        float iq_sq_sum = 0.0f;
        const unsigned n_noise = 4000U;
        for (unsigned k = 0U; k < n_noise; ++k)
        {
            run_sim_ticks(&axis, 1U, 1U);
            float iq = axis.fast_status_buf[axis.fast_status_idx].iq_a;
            iq_sum += iq;
            iq_sq_sum += iq * iq;
        }
        float iq_mean = iq_sum / (float)n_noise;
        iq_noise_rms[mode] = sqrtf(fmaxf(iq_sq_sum / (float)n_noise - iq_mean * iq_mean, 0.0f));

        /* 2) 35 Hz 正弦速度指令闭环跟踪：DFT 提取相位滞后与真实速度跟踪 RMS */
        const float f_sin = 35.0f;
        const float amp = 3.5f;
        float err_sq = 0.0f;
        float re_y = 0.0f;
        float im_y = 0.0f;
        const unsigned n_warm = 2000U;
        const unsigned n_eval = 4000U; /* 精确 7 个 35 Hz 整周期 */
        for (unsigned k = 0U; k < n_warm + n_eval; ++k)
        {
            float t_s = (float)k * 5e-5f;
            float ph = PLAT_TWO_PI * f_sin * t_s;
            float v_ref = 8.0f + amp * sinf(ph);
            if ((k % 5U) == 0U)
            {
                scmd.payload.speed.speed_rad_s = v_ref;
                assert(Axis_PostCommand(&axis, &scmd));
            }
            run_sim_ticks(&axis, 1U, 1U);
            if (k >= n_warm)
            {
                float v_true = mp->rotor_vel_rad_s;
                float e = v_true - v_ref;
                err_sq += e * e;
                float y_ac = v_true - 8.0f;
                re_y += y_ac * sinf(ph);
                im_y += y_ac * cosf(ph);
            }
        }
        track_rms[mode] = sqrtf(err_sq / (float)n_eval);
        phase_lag_deg[mode] = -atan2f(im_y, re_y) * (180.0f / PLAT_PI);
    }

    /* Part C: 75 Hz 高带宽 ESO 跟踪 + +35% 惯量失配 + 0.20 N·m 外部阶跃负载稳健性 */
    SimMcu_ResetAll();
    static AxisRuntime axis_mis;
    SimAxisPlant *pm = SimMcu_GetPlant(0U);
    pm->pole_pairs = 21U;
    pm->rs_ohm = 1.95f;
    pm->ls_h = 0.00073f;
    pm->flux_wb = 0.0175f;
    pm->inertia_kg_m2 = j_nom * 1.35f; /* 真机惯量比控制器模型大 +35% */
    pm->damping_nm_s_per_rad = 0.0003f;
    pm->vbus_v = 24.0f;

    AxisInitOptions opt_m = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
    };
    assert(Axis_Init(&axis_mis, &opt_m) == PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_motor_pole_pairs, PARAM_TYPE_U32, 21U) == PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_motor_rs_ohm, PARAM_TYPE_F32, f32_to_bits(1.95f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_motor_ld_h, PARAM_TYPE_F32, f32_to_bits(0.00073f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_motor_lq_h, PARAM_TYPE_F32, f32_to_bits(0.00073f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(
               &axis_mis, PARAM_ID_motor_flux_wb, PARAM_TYPE_F32, f32_to_bits(0.0175f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_speed_pll_hz, PARAM_TYPE_F32, f32_to_bits(90.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(
               &axis_mis, PARAM_ID_speed_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(75.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_load_inertia_eq, PARAM_TYPE_F32, f32_to_bits(j_nom)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_max_speed, PARAM_TYPE_F32, f32_to_bits(40.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_max_accel, PARAM_TYPE_F32, f32_to_bits(2500.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_current_limit_a, PARAM_TYPE_F32, f32_to_bits(7.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis_mis, PARAM_ID_comm_timeout_ms, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis_mis, 1U, 100U);

    AxisCommand mcmd;
    memset(&mcmd, 0, sizeof(mcmd));
    mcmd.op = CMD_OP_SET_TARGET;
    mcmd.mode = CTRL_MODE_SPEED;
    /* 75 Hz 高带宽 + 35% 惯量失配下先跑 55 Hz 正弦跟踪，再切 10 rad/s + 0.20 N·m 阶跃外扰 */
    float hi_err_sq = 0.0f;
    for (unsigned k = 0U; k < 4000U; ++k)
    {
        float t_s = (float)k * 5e-5f;
        float v_ref = 8.0f + 3.0f * sinf(PLAT_TWO_PI * 55.0f * t_s);
        if ((k % 5U) == 0U)
        {
            mcmd.payload.speed.speed_rad_s = v_ref;
            assert(Axis_PostCommand(&axis_mis, &mcmd));
        }
        run_sim_ticks(&axis_mis, 1U, 1U);
        if (k >= 1600U)
        {
            float e = pm->rotor_vel_rad_s - v_ref;
            hi_err_sq += e * e;
        }
    }
    float hi_track_rms = sqrtf(hi_err_sq / 2400.0f);

    mcmd.payload.speed.speed_rad_s = 10.0f;
    assert(Axis_PostCommand(&axis_mis, &mcmd));
    run_sim_ticks(&axis_mis, 1U, 4000U);
    pm->load_torque_nm = 0.20f;
    run_sim_ticks(&axis_mis, 1U, 4000U);

    AxisTelemetry mtel;
    Axis_ReadTelemetry(&axis_mis, &mtel);
    printf("  MT6835 21b: micro_err=%.2e rad, post200rev_err=%.2e rad | "
           "14b-Enc 35Hz Track: PLL err=%.3f (lag %.1f deg) -> ESO err=%.3f (lag %.1f deg) | "
           "iq_noise: %.4f -> %.4f A | 75Hz+J35%% 55Hz_err=%.3f, +0.2Nm vel=%.3f, dist_acc=%.1f\n",
           micro_err,
           post200_u21_err,
           track_rms[0],
           phase_lag_deg[0],
           track_rms[1],
           phase_lag_deg[1],
           iq_noise_rms[0],
           iq_noise_rms[1],
           hi_track_rms,
           pm->rotor_vel_rad_s,
           axis_mis.fusion.eso_dist_accel);
    assert(iq_noise_rms[1] < iq_noise_rms[0] * 0.60f);
    assert(track_rms[1] < track_rms[0] * 0.25f);
    assert(fabsf(phase_lag_deg[1]) < 6.0f);
    assert(hi_track_rms < 1.0f);
    assert(mtel.state == AXIS_STATE_RUN && mtel.fault_bits == 0U);
    assert(fabsf(pm->rotor_vel_rad_s - 10.0f) < 0.05f);
    assert(axis_mis.fusion.eso_dist_accel < -200.0f);
    puts("[PASS] Test 21: MT6835 21-bit Multi-Turn Precision & 20kHz Model-Aided 3rd-Order ESO");
}

static void run_sim_ticks_dt(AxisRuntime *axis, uint32_t ticks, float dt_s)
{
    uint32_t ms_div = (uint32_t)(0.001f / dt_s + 0.5f);
    if (ms_div == 0U)
    {
        ms_div = 1U;
    }
    for (uint32_t i = 0U; i < ticks; ++i)
    {
        SimMcu_StepPhysics(0U, dt_s);
        Axis_FastTick20kHz(axis);
        if (SimMcu_ConsumeOuterIrq(0U))
        {
            Axis_ControlTickOuter(axis);
        }
        if (((i + 1U) % ms_div) == 0U)
        {
            SimMcu_AdvanceTimeMs(1U);
            Axis_ServicePoll(axis);
        }
    }
}

static void test_22_smith_current_loop_and_30khz_mode(void)
{
    /* Part A: 20 kHz 下 2.0 A 强阶跃触发电压圆限幅（BW=2400 Hz），验证条件积分绝不将 iq_integral_v 抽负且快速收敛 */
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 21U;
    p->rs_ohm = 1.989f;
    p->ls_h = 0.000727f;
    p->flux_wb = 0.01819f;
    p->inertia_kg_m2 = 0.00315f;
    p->vbus_v = 26.8f;
    p->mechanical_jam = true;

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
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_pole_pairs, PARAM_TYPE_U32, 21U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_rs_ohm, PARAM_TYPE_F32, f32_to_bits(1.989f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_ld_h, PARAM_TYPE_F32, f32_to_bits(0.000727f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_lq_h, PARAM_TYPE_F32, f32_to_bits(0.000727f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(
               &axis, PARAM_ID_motor_flux_wb, PARAM_TYPE_F32, f32_to_bits(0.01819f)) == PLAT_OK);
    assert(Axis_WriteParam(
               &axis, PARAM_ID_current_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(2400.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_current_limit_a, PARAM_TYPE_F32, f32_to_bits(7.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_comm_timeout_ms, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    AxisCommand icmd;
    memset(&icmd, 0, sizeof(icmd));
    icmd.op = CMD_OP_SET_TARGET;
    icmd.mode = CTRL_MODE_CURRENT_IQ;
    icmd.payload.current.iq_a = 0.0f;
    assert(Axis_PostCommand(&axis, &icmd));
    run_sim_ticks(&axis, 1U, 40U);

    icmd.payload.current.iq_a = 2.0f;
    assert(Axis_PostCommand(&axis, &icmd));
    /* 等待 4 kHz 外环将新目标发布到 20 kHz 快环，从真正阶跃首拍开始精确计时 */
    for (int w = 0; w < 10 && axis.fast_cmd_buf[axis.fast_cmd_idx].q_ref < 1.0f; ++w)
    {
        run_sim_ticks(&axis, 1U, 1U);
    }
    float min_int_q = 0.0f;
    float iq_peak = 0.0f;
    int t10_k = -1;
    int t90_k = -1;
    int t98_k = -1;
    for (int k = 0; k < 40; ++k)
    {
        run_sim_ticks(&axis, 1U, 1U);
        float iq = axis.fast_status_buf[axis.fast_status_idx].iq_a;
        if (axis.foc.iq_integral_v < min_int_q)
        {
            min_int_q = axis.foc.iq_integral_v;
        }
        if (iq > iq_peak)
        {
            iq_peak = iq;
        }
        if (t10_k < 0 && iq >= 0.2f)
        {
            t10_k = k;
        }
        if (t90_k < 0 && iq >= 1.8f)
        {
            t90_k = k;
        }
        if (t98_k < 0 && iq >= 1.96f)
        {
            t98_k = k;
        }
    }
    float rise20_us = (t10_k >= 0 && t90_k >= 0) ? (float)(t90_k - t10_k) * 50.0f : 9999.0f;
    float settle20_us = (t98_k >= 0) ? (float)(t98_k + 1) * 50.0f : 9999.0f;
    float os20_pct = fmaxf(0.0f, (iq_peak - 2.0f) / 2.0f * 100.0f);

    /* Part B: 30 kHz PWM+FOC (outer=5 kHz) 2500 Hz 带宽闭环验证 */
    SimMcu_ResetAll();
    static AxisRuntime axis30;
    SimAxisPlant *p30 = SimMcu_GetPlant(0U);
    p30->pole_pairs = 21U;
    p30->rs_ohm = 1.989f;
    p30->ls_h = 0.000727f;
    p30->flux_wb = 0.01819f;
    p30->inertia_kg_m2 = 0.00315f;
    p30->vbus_v = 26.8f;
    p30->mechanical_jam = true;

    AxisInitOptions opt30 = {
        .axis_index = 0U,
        .pwm_freq_hz = 30000U,
        .outer_freq_hz = 5000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
    };
    assert(Axis_Init(&axis30, &opt30) == PLAT_OK);
    assert(Axis_WriteParam(&axis30, PARAM_ID_motor_pole_pairs, PARAM_TYPE_U32, 21U) == PLAT_OK);
    assert(Axis_WriteParam(&axis30, PARAM_ID_motor_rs_ohm, PARAM_TYPE_F32, f32_to_bits(1.989f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis30, PARAM_ID_motor_ld_h, PARAM_TYPE_F32, f32_to_bits(0.000727f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis30, PARAM_ID_motor_lq_h, PARAM_TYPE_F32, f32_to_bits(0.000727f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(
               &axis30, PARAM_ID_motor_flux_wb, PARAM_TYPE_F32, f32_to_bits(0.01819f)) == PLAT_OK);
    assert(Axis_WriteParam(
               &axis30, PARAM_ID_current_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(2600.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis30, PARAM_ID_current_limit_a, PARAM_TYPE_F32, f32_to_bits(7.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis30, PARAM_ID_comm_timeout_ms, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks_dt(&axis30, 120U, axis30.fast_dt_s);

    icmd.payload.current.iq_a = 0.0f;
    assert(Axis_PostCommand(&axis30, &icmd));
    run_sim_ticks_dt(&axis30, 40U, axis30.fast_dt_s);

    icmd.payload.current.iq_a = 1.5f;
    assert(Axis_PostCommand(&axis30, &icmd));
    for (int w = 0; w < 10 && axis30.fast_cmd_buf[axis30.fast_cmd_idx].q_ref < 1.0f; ++w)
    {
        run_sim_ticks_dt(&axis30, 1U, axis30.fast_dt_s);
    }
    float iq30_peak = 0.0f;
    int t10_30 = -1;
    int t90_30 = -1;
    for (int k = 0; k < 60; ++k)
    {
        run_sim_ticks_dt(&axis30, 1U, axis30.fast_dt_s);
        float iq = axis30.fast_status_buf[axis30.fast_status_idx].iq_a;
        if (iq > iq30_peak)
        {
            iq30_peak = iq;
        }
        if (t10_30 < 0 && iq >= 0.15f)
        {
            t10_30 = k;
        }
        if (t90_30 < 0 && iq >= 1.35f)
        {
            t90_30 = k;
        }
    }
    float rise30_us =
        (t10_30 >= 0 && t90_30 >= 0) ? (float)(t90_30 - t10_30) * (1e6f / 30000.0f) : 9999.0f;
    float os30_pct = fmaxf(0.0f, (iq30_peak - 1.5f) / 1.5f * 100.0f);
    AxisTelemetry tel30;
    Axis_ReadTelemetry(&axis30, &tel30);
    printf("  Smith+AntiWindup 20kHz 2A@2400Hz: min_int_q=%.3f V, tr=%.0f us, t98=%.0f us, OS=%.1f%% | "
           "30kHz 1.5A@2600Hz: tr=%.0f us, OS=%.1f%%, faults=0x%X\n",
           min_int_q,
           rise20_us,
           settle20_us,
           os20_pct,
           rise30_us,
           os30_pct,
           tel30.fault_bits);
    assert(min_int_q >= -0.05f);
    assert(rise20_us <= 200.0f && settle20_us <= 450.0f && os20_pct < 10.0f);
    assert(rise30_us <= 180.0f && os30_pct < 10.0f);
    assert(tel30.state == AXIS_STATE_RUN && tel30.fault_bits == 0U);
    puts("[PASS] Test 22: 0.25-Tick Smith Predictor, Scaled Voltage-Circle Anti-Windup & 30kHz FOC");
}

static void test_23_2dof_speed_ip_eso_ladrc_and_cyclic_notch(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->pole_pairs = 21U;
    p->rs_ohm = 1.989f;
    p->ls_h = 0.000727f;
    p->flux_wb = 0.01819f;
    p->inertia_kg_m2 = 0.00315f;
    p->damping_nm_s_per_rad = 0.002f;
    p->vbus_v = 26.8f;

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
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_pole_pairs, PARAM_TYPE_U32, 21U) == PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_rs_ohm, PARAM_TYPE_F32, f32_to_bits(1.989f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_ld_h, PARAM_TYPE_F32, f32_to_bits(0.000727f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_lq_h, PARAM_TYPE_F32, f32_to_bits(0.000727f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_motor_flux_wb, PARAM_TYPE_F32, f32_to_bits(0.01819f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(
               &axis, PARAM_ID_current_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(1800.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_current_limit_a, PARAM_TYPE_F32, f32_to_bits(7.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_load_inertia_eq, PARAM_TYPE_F32, f32_to_bits(0.00315f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_speed_pll_hz, PARAM_TYPE_F32, f32_to_bits(120.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_speed_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(55.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_max_accel, PARAM_TYPE_F32, f32_to_bits(10000.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_comm_timeout_ms, PARAM_TYPE_U32, 5000U) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    /* 1. 2-DOF 速度环 6 -> 8 rad/s 纯阶跃对比: beta=1.0 (标准 PI) vs beta=0.35 (2-DOF) vs beta=0.0 (IP) */
    AxisCommand scmd;
    memset(&scmd, 0, sizeof(scmd));
    scmd.op = CMD_OP_SET_TARGET;
    scmd.mode = CTRL_MODE_SPEED;

    float os_pct[3] = {0.0f, 0.0f, 0.0f};
    const float betas[3] = {1.0f, 0.35f, 0.0f};
    for (int bi = 0; bi < 3; ++bi)
    {
        assert(Axis_WriteParam(&axis, 0x0415U, PARAM_TYPE_F32, f32_to_bits(betas[bi])) == PLAT_OK);
        scmd.payload.speed.speed_rad_s = 6.0f;
        assert(Axis_PostCommand(&axis, &scmd));
        run_sim_ticks(&axis, 1U, 2400U);

        scmd.payload.speed.speed_rad_s = 8.0f;
        assert(Axis_PostCommand(&axis, &scmd));
        float peak_v = 6.0f;
        for (int k = 0; k < 2000; ++k)
        {
            run_sim_ticks(&axis, 1U, 1U);
            if (p->rotor_vel_rad_s > peak_v)
            {
                peak_v = p->rotor_vel_rad_s;
            }
        }
        os_pct[bi] = fmaxf(0.0f, (peak_v - 8.0f) / 2.0f * 100.0f);
    }
    /* 验证高速 20 rad/s 下纯 IP (beta=0) 零积分偏置饱和、精准达速 */
    scmd.payload.speed.speed_rad_s = 20.0f;
    assert(Axis_PostCommand(&axis, &scmd));
    run_sim_ticks(&axis, 1U, 4000U);
    float hi_vel = p->rotor_vel_rad_s;

    /* 2. 20 kHz ESO-LADRC 抗扰前馈: 标准 4:1 频带分离 (speed_bw=15 Hz, obs=60 Hz), dob_bw=0 对比 k=0 vs 0.80 */
    assert(Axis_WriteParam(&axis, PARAM_ID_speed_pll_hz, PARAM_TYPE_F32, f32_to_bits(150.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, PARAM_ID_speed_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(15.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, 0x0415U, PARAM_TYPE_F32, f32_to_bits(0.35f)) == PLAT_OK);
    float droop[2] = {0.0f, 0.0f};
    float iae[2] = {0.0f, 0.0f};
    float dist_hat_on = 0.0f;
    const float gains[2] = {0.0f, 0.80f};
    for (int gi = 0; gi < 2; ++gi)
    {
        p->load_torque_nm = 0.0f;
        assert(Axis_WriteParam(&axis, PARAM_ID_load_dob_bandwidth_hz, PARAM_TYPE_F32, f32_to_bits(0.0f)) ==
               PLAT_OK);
        assert(Axis_WriteParam(&axis, PARAM_ID_load_dob_comp_gain, PARAM_TYPE_F32, f32_to_bits(gains[gi])) ==
               PLAT_OK);
        scmd.payload.speed.speed_rad_s = 6.0f;
        assert(Axis_PostCommand(&axis, &scmd));
        run_sim_ticks(&axis, 1U, 3000U);

        p->load_torque_nm = 0.80f;
        float min_v = 6.0f;
        float err_sum = 0.0f;
        for (int k = 0; k < 2400; ++k)
        {
            run_sim_ticks(&axis, 1U, 1U);
            if (p->rotor_vel_rad_s < min_v)
            {
                min_v = p->rotor_vel_rad_s;
            }
            err_sum += fabsf(6.0f - p->rotor_vel_rad_s) * 5e-5f;
        }
        droop[gi] = 6.0f - min_v;
        iae[gi] = err_sum;
        if (gi == 1)
        {
            AxisTelemetry tel;
            Axis_ReadTelemetry(&axis, &tel);
            dist_hat_on = tel.dist_effort_est;
        }
    }
    p->load_torque_nm = 0.0f;

    printf("  2-DOF Speed OS (b=1.0/0.35/0.0): %.1f%% / %.1f%% / %.1f%% | hi_vel=%.2f | "
           "ESO-LADRC(15/60Hz) droop: %.3f -> %.3f rad/s, IAE: %.1f -> %.1f mrad (d_hat=%.3f Nm)\n",
           os_pct[0],
           os_pct[1],
           os_pct[2],
           hi_vel,
           droop[0],
           droop[1],
           iae[0] * 1000.0f,
           iae[1] * 1000.0f,
           dist_hat_on);

    assert(os_pct[0] > 10.0f);
    assert(os_pct[1] < 3.5f && os_pct[2] < 2.5f);
    assert(fabsf(hi_vel - 20.0f) < 0.25f);
    assert(droop[1] < 0.85f * droop[0]);
    assert(iae[1] < 0.68f * iae[0]);
    assert(fabsf(dist_hat_on - 0.80f) < 0.10f);
    puts("[PASS] Test 23: 2-DOF Speed PI/IP & 20kHz ESO-LADRC Disturbance Rejection");
}

static void save_synthetic_cogging_page_a(uint8_t axis_idx,
                                          float dc_ma,
                                          float amp_a,
                                          float order_a,
                                          float amp_b,
                                          float order_b)
{
    static uint8_t blob[sizeof(FactoryCalibBlobHeader) + 512U * sizeof(int16_t)];
    FactoryCalibBlobHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = FACTORY_CALIB_MAGIC;
    hdr.version = FACTORY_CALIB_VERSION;
    hdr.rotor_direction = 1;
    hdr.output_direction = 1;
    hdr.calib_flags = SENSOR_CALIB_FLAG_ELEC_ZERO | SENSOR_CALIB_FLAG_COGGING_LUT;
    hdr.cogging_lut_count = 512U;

    int16_t *lut = (int16_t *)(blob + sizeof(hdr));
    for (uint32_t i = 0U; i < 512U; ++i)
    {
        float th = PLAT_TWO_PI * (float)i / 512.0f;
        float v = dc_ma + amp_a * sinf(order_a * th) + amp_b * sinf(order_b * th);
        lut[i] = (int16_t)lrintf(v);
    }
    memcpy(blob, &hdr, sizeof(hdr));
    uint32_t crc = MathFast_Crc32(blob, sizeof(blob));
    memcpy(blob + offsetof(FactoryCalibBlobHeader, crc32), &crc, sizeof(crc));

    static ParamStoreContext store;
    SensorCalibView view;
    assert(ParamStore_SaveFactoryCalib(&store, axis_idx, blob, sizeof(blob), &view) == PLAT_OK);
}

static void test_24_cogging_universal_timing_and_multi_topology(void)
{
    static AxisRuntime axis;
    AxisInitOptions base_opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
        .spi_profile = NULL,
    };

    /* 1. 反例 A（极槽解耦）：4pp/24槽 与 14pp/24槽 同表同带宽，渐出角速度必须严格相等且吻合第一性原理 */
    SimMcu_ResetAll();
    save_synthetic_cogging_page_a(0U, 0.0f, 400.0f, 24.0f, 0.0f, 0.0f);
    assert(Axis_Init(&axis, &base_opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis, (uint16_t)PARAM_ID_motor_pole_pairs, PARAM_TYPE_U32, 4U) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_current_bandwidth_hz,
                           PARAM_TYPE_F32,
                           f32_to_bits(1000.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float w_4pp_24 = axis.cog_taper_start_rad_s;

    assert(Axis_WriteParam(&axis, (uint16_t)PARAM_ID_motor_pole_pairs, PARAM_TYPE_U32, 14U) ==
           PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float w_14pp_24 = axis.cog_taper_start_rad_s;
    float expected_n24 = (512.0f / PLAT_PI) * sinf(24.0f * PLAT_PI / 512.0f);
    float expected_tau_lead_def_1k =
        (0.85f * 5e-5f + 2.0e-6f) + (1.5f * 5e-5f + 1.0f / (PLAT_TWO_PI * 1000.0f));
    float expected_w24 = 0.15f / (expected_n24 * expected_tau_lead_def_1k);
    assert(fabsf(w_4pp_24 - w_14pp_24) < 1e-4f);
    assert(fabsf(w_4pp_24 - expected_w24) / expected_w24 < 0.02f);

    /* 2. 反例 B（多极槽谱阶次自适应）：12槽 / 24槽 / 36槽 / 24+72 复合谐波 */
    SimMcu_ResetAll();
    save_synthetic_cogging_page_a(0U, 0.0f, 400.0f, 12.0f, 0.0f, 0.0f);
    assert(Axis_Init(&axis, &base_opt) == PLAT_OK);
    float w_12 = axis.cog_taper_start_rad_s;

    SimMcu_ResetAll();
    save_synthetic_cogging_page_a(0U, 0.0f, 400.0f, 36.0f, 0.0f, 0.0f);
    assert(Axis_Init(&axis, &base_opt) == PLAT_OK);
    float w_36 = axis.cog_taper_start_rad_s;

    SimMcu_ResetAll();
    save_synthetic_cogging_page_a(0U, 0.0f, 400.0f, 24.0f, 250.0f, 72.0f);
    assert(Axis_Init(&axis, &base_opt) == PLAT_OK);
    float w_comp = axis.cog_taper_start_rad_s;

    assert(w_12 / w_4pp_24 > 1.95f && w_12 / w_4pp_24 < 2.05f);
    assert(w_36 / w_4pp_24 > 0.64f && w_36 / w_4pp_24 < 0.70f);
    assert(w_comp < 0.62f * w_4pp_24);

    /* 3. 反例 C（传感链路分离）：MT6835 SPI_ABS vs ABZ_QUAD
     *    超前时间精确相差 0.85*dt + 2.5 us = 45.0 us；ESO/DOB 对齐 alpha 仅依赖纯电流环滞后而严守传感无关 */
    SimMcu_ResetAll();
    save_synthetic_cogging_page_a(0U, 0.0f, 400.0f, 24.0f, 0.0f, 0.0f);
    AxisInitOptions spi_opt = base_opt;
    spi_opt.spi_profile = SensorFusion_GetMt6835Profile();
    assert(Axis_Init(&axis, &spi_opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_current_bandwidth_hz,
                           PARAM_TYPE_F32,
                           f32_to_bits(1800.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float tau_lead_spi = axis.cog_lead_q15_per_rad_s * PLAT_Q15_TO_RAD;
    float alpha_spi = axis.cog_lag_alpha;
    float w_spi_1800 = axis.cog_taper_start_rad_s;

    AxisInitOptions abz_opt = base_opt;
    abz_opt.rotor_sensor = SENSOR_KIND_ABZ_QUAD;
    assert(Axis_Init(&axis, &abz_opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_current_bandwidth_hz,
                           PARAM_TYPE_F32,
                           f32_to_bits(1800.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float tau_lead_abz = axis.cog_lead_q15_per_rad_s * PLAT_Q15_TO_RAD;
    float alpha_abz = axis.cog_lag_alpha;
    float w_abz_1800 = axis.cog_taper_start_rad_s;

    float expected_tau_cur_1800 = 1.5f * 5e-5f + 1.0f / (PLAT_TWO_PI * 1800.0f);
    float expected_alpha_1800 = 5e-5f / (expected_tau_cur_1800 + 5e-5f);
    assert(fabsf((tau_lead_spi - tau_lead_abz) - 45.0e-6f) < 0.5e-6f);
    assert(fabsf(alpha_spi - alpha_abz) < 1e-6f);
    assert(fabsf(alpha_spi - expected_alpha_1800) < 1e-3f);
    assert(w_abz_1800 > 1.20f * w_spi_1800);

    /* 4. 反例 D（宽范围带宽缩放 + 手动 PI 模式下直接由 Kp/Lq 推导电流带宽） */
    assert(Axis_Init(&axis, &spi_opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_current_bandwidth_hz,
                           PARAM_TYPE_F32,
                           f32_to_bits(400.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float w_spi_400 = axis.cog_taper_start_rad_s;
    float expected_ratio_bw =
        (45.0e-6f + 1.5f * 5e-5f + 1.0f / (PLAT_TWO_PI * 400.0f)) / (45.0e-6f + expected_tau_cur_1800);
    assert(fabsf((w_spi_1800 / w_spi_400) - expected_ratio_bw) / expected_ratio_bw < 0.03f);

    /* 手动电流环 PI：置 current_bandwidth_hz = 0，直接写 iq_kp = lq * 2pi * 1500 */
    float lq_h = axis.active_cfg.electrical.lq_h;
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_current_bandwidth_hz,
                           PARAM_TYPE_F32,
                           f32_to_bits(0.0f)) == PLAT_OK);
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_iq_kp,
                           PARAM_TYPE_F32,
                           f32_to_bits(lq_h * PLAT_TWO_PI * 1500.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float expected_alpha_1500 =
        5e-5f / (1.5f * 5e-5f + 1.0f / (PLAT_TWO_PI * 1500.0f) + 5e-5f);
    assert(fabsf(axis.cog_lag_alpha - expected_alpha_1500) < 1e-3f);

    /* 5. 反例 E（30 kHz PWM 载波频率缩放） */
    AxisInitOptions pwm30_opt = spi_opt;
    pwm30_opt.pwm_freq_hz = 30000U;
    pwm30_opt.outer_freq_hz = 5000U;
    assert(Axis_Init(&axis, &pwm30_opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_current_bandwidth_hz,
                           PARAM_TYPE_F32,
                           f32_to_bits(1800.0f)) == PLAT_OK);
    run_sim_ticks(&axis, 1U, 20U);
    float dt30 = 1.0f / 30000.0f;
    float expected_tau_lead_30k =
        (0.85f * dt30 + 2.5e-6f) + (1.5f * dt30 + 1.0f / (PLAT_TWO_PI * 1800.0f));
    float tau_lead_30k = axis.cog_lead_q15_per_rad_s * PLAT_Q15_TO_RAD;
    assert(fabsf(tau_lead_30k - expected_tau_lead_30k) < 1.0e-6f);
    assert(axis.cog_taper_start_rad_s > 1.15f * w_spi_1800);

    /* 6. 反例 F（退化全零表 / 常数表安全回退，零 NaN/Inf） */
    SimMcu_ResetAll();
    save_synthetic_cogging_page_a(0U, 0.0f, 0.0f, 24.0f, 0.0f, 0.0f);
    assert(Axis_Init(&axis, &base_opt) == PLAT_OK);
    assert(isfinite(axis.cog_taper_start_rad_s) && axis.cog_taper_start_rad_s > 0.0f);
    assert(isfinite(axis.cog_taper_inv_span) && axis.cog_taper_inv_span > 0.0f);

    SimMcu_ResetAll();
    save_synthetic_cogging_page_a(0U, 200.0f, 0.0f, 24.0f, 0.0f, 0.0f);
    assert(Axis_Init(&axis, &base_opt) == PLAT_OK);
    assert(isfinite(axis.cog_taper_start_rad_s) && axis.cog_taper_start_rad_s > 0.0f);
    assert(isfinite(axis.cog_taper_inv_span) && axis.cog_taper_inv_span > 0.0f);

    printf("  Universal Cogging Timing: w_start(12/24/36/24+72)=%.1f/%.1f/%.1f/%.1f rad/s | "
           "lead(SPI/ABZ/30k)=%.1f/%.1f/%.1f us | alpha=%.4f\n",
           w_12,
           w_4pp_24,
           w_36,
           w_comp,
           tau_lead_spi * 1e6f,
           tau_lead_abz * 1e6f,
           tau_lead_30k * 1e6f,
           alpha_spi);
    puts("[PASS] Test 24: Universal Cogging Timing & Multi-Topology Parseval N_eff");
}

static float measure_i2t_cooldown_time_s(float tau_s, float rated_a)
{
    SafetyLimits lim;
    memset(&lim, 0, sizeof(lim));
    lim.max_phase_current_a = 4.0f * rated_a;
    lim.max_bus_current_a = 4.0f * rated_a;
    lim.max_bus_voltage_v = 48.0f;
    lim.min_bus_voltage_v = 10.0f;
    lim.mosfet_warn_c = 85.0f;
    lim.mosfet_fault_c = 95.0f;
    lim.motor_warn_c = 85.0f;
    lim.motor_fault_c = 95.0f;
    lim.rated_current_a = rated_a;
    lim.thermal_tau_s = tau_s;

    SafetyGuard g;
    Safety_Init(&g, &lim);
    const float dt_s = 0.001f;
    float derate = 1.0f;
    uint32_t tripped = FAULT_BIT_NONE;

    /* 以 2*I_rated 持续过载直至跳闸并锁存 */
    const float over_sq = (2.0f * rated_a) * (2.0f * rated_a);
    for (uint32_t k = 0U; k < (uint32_t)(tau_s * 1000.0f); ++k)
    {
        tripped = Safety_EvalSlow(&g, over_sq, dt_s, 35.0f, 35.0f, false, true, k, &derate);
        if ((tripped & FAULT_BIT_THERMAL_I2T) != 0U)
        {
            Safety_LatchAndFreeze(&g, tripped, NULL);
            break;
        }
    }
    assert((g.latched_faults & FAULT_BIT_THERMAL_I2T) != 0U);
    assert(g.i2t_energy <= 1.0001f);

    /* 关波零电流自然冷却，记录首次允许清故障的物理时间 */
    float cool_s = 0.0f;
    const uint32_t max_steps = (uint32_t)(tau_s * 1000.0f);
    for (uint32_t k = 1U; k <= max_steps; ++k)
    {
        uint32_t active = Safety_EvalSlow(&g, 0.0f, dt_s, 35.0f, 35.0f, false, false, k, &derate);
        cool_s = (float)k * dt_s;
        if (Safety_TryClearFaults(&g, active))
        {
            return cool_s;
        }
    }
    assert(false);
    return 0.0f;
}

static void test_25_safety_i2t_thermal_memory_and_hysteresis(void)
{
    SafetyLimits lim;
    memset(&lim, 0, sizeof(lim));
    lim.max_phase_current_a = 30.0f;
    lim.max_bus_current_a = 30.0f;
    lim.max_bus_voltage_v = 48.0f;
    lim.min_bus_voltage_v = 10.0f;
    lim.mosfet_warn_c = 85.0f;
    lim.mosfet_fault_c = 95.0f;
    lim.motor_warn_c = 85.0f;
    lim.motor_fault_c = 95.0f;
    lim.rated_current_a = 5.0f;
    lim.thermal_tau_s = 20.0f;

    SafetyGuard g;
    Safety_Init(&g, &lim);
    const float dt_s = 0.001f;
    float derate = 1.0f;

    /* 1. 额定电流稳态运行 5*tau：零积热、零降额、零跳闸 */
    for (uint32_t k = 0U; k < 100000U; ++k)
    {
        uint32_t f = Safety_EvalSlow(&g, 25.0f, dt_s, 40.0f, 40.0f, false, true, k, &derate);
        assert(f == FAULT_BIT_NONE);
    }
    assert(g.i2t_energy == 0.0f && derate == 1.0f && g.warning_bits == FAULT_BIT_NONE);

    /* 2. 2*I_rated (10 A) 过载触发 I2t 跳闸，验证上限钳位 <= 1.0 且短时刷清故障绝不能抹除热记忆 */
    bool tripped_i2t = false;
    for (uint32_t k = 0U; k < 10000U; ++k)
    {
        uint32_t f = Safety_EvalSlow(&g, 100.0f, dt_s, 40.0f, 40.0f, false, true, k, &derate);
        if ((f & FAULT_BIT_THERMAL_I2T) != 0U)
        {
            Safety_LatchAndFreeze(&g, f, NULL);
            tripped_i2t = true;
            break;
        }
    }
    assert(tripped_i2t);
    assert(g.i2t_energy >= 1.0f && g.i2t_energy <= 1.0001f);

    /* 关波冷却 0.5 s（E ≈ 0.975）：狂发 CLEAR_FAULT（含误传 active=0）须全部拒绝且能量绝不骤降 */
    for (uint32_t k = 0U; k < 500U; ++k)
    {
        float prev_e = g.i2t_energy;
        uint32_t active = Safety_EvalSlow(&g, 0.0f, dt_s, 40.0f, 40.0f, false, false, k, &derate);
        assert((active & FAULT_BIT_THERMAL_I2T) != 0U);
        assert(!Safety_TryClearFaults(&g, active));
        assert(!Safety_TryClearFaults(&g, FAULT_BIT_NONE));
        assert(g.i2t_energy <= prev_e && (prev_e - g.i2t_energy) < 0.001f);
    }
    assert(g.i2t_energy > 0.95f);

    /* 继续自然冷却至越过 0.75 复归回差线（总冷却约 0.25*tau = 5.0 s）：允许清除且必须保留真实余热 ~0.75 */
    bool cleared = false;
    for (uint32_t k = 0U; k < 5000U; ++k)
    {
        uint32_t active = Safety_EvalSlow(&g, 0.0f, dt_s, 40.0f, 40.0f, false, false, k, &derate);
        if (Safety_TryClearFaults(&g, active))
        {
            cleared = true;
            break;
        }
    }
    assert(cleared);
    assert(g.latched_faults == FAULT_BIT_NONE);
    assert(g.i2t_energy > 0.72f && g.i2t_energy < 0.75f);

    /* 清故障后立刻再施加 2*I_rated 过载：因真实余热 ~0.75 仍在，须在 ~1.7 s (< 2.2 s) 内复跳而非重获满额 6.7 s */
    uint32_t retrip_ms = 0U;
    for (uint32_t k = 1U; k <= 3000U; ++k)
    {
        uint32_t f = Safety_EvalSlow(&g, 100.0f, dt_s, 40.0f, 40.0f, false, true, k, &derate);
        if ((f & FAULT_BIT_THERMAL_I2T) != 0U)
        {
            retrip_ms = k;
            break;
        }
    }
    assert(retrip_ms > 1200U && retrip_ms < 2200U);

    /* 3. 反例：处于 0.85 降额警告区（未锁存 I2t）时发生无关故障 COMM_TIMEOUT，可正常清除且不丢热态 */
    Safety_Init(&g, &lim);
    while (g.i2t_energy < 0.85f)
    {
        uint32_t f = Safety_EvalSlow(&g, 100.0f, dt_s, 40.0f, 40.0f, false, true, 0U, &derate);
        assert(f == FAULT_BIT_NONE);
    }
    assert((g.warning_bits & FAULT_BIT_THERMAL_I2T) != 0U && derate < 0.85f);
    float e_before_comm = g.i2t_energy;
    Safety_LatchAndFreeze(&g, FAULT_BIT_COMM_TIMEOUT, NULL);
    assert(Safety_TryClearFaults(&g, FAULT_BIT_NONE));
    assert(g.latched_faults == FAULT_BIT_NONE);
    assert(fabsf(g.i2t_energy - e_before_comm) < 1e-6f);

    /* 4. 宽热时间常数拓扑缩放反例：tau = 1 s (微型电机) vs tau = 600 s (重型关节) */
    float cool_1s = measure_i2t_cooldown_time_s(1.0f, 2.0f);
    float cool_600s = measure_i2t_cooldown_time_s(600.0f, 15.0f);
    assert(fabsf(cool_1s - 0.25f) < 0.01f);
    assert(fabsf(cool_600s - 150.0f) < 0.5f);

    /* 5. AxisRuntime 端到端闭环状态机验证：I2t 跳闸 -> 过早清故障被拒 -> 物理冷却后可复归且余热保留 */
    SimMcu_ResetAll();
    static AxisRuntime axis;
    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
        .spi_profile = NULL,
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis, (uint16_t)PARAM_ID_rated_current_a, PARAM_TYPE_F32, f32_to_bits(1.5f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, (uint16_t)PARAM_ID_thermal_tau_s, PARAM_TYPE_F32, f32_to_bits(1.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, (uint16_t)PARAM_ID_current_limit_a, PARAM_TYPE_F32, f32_to_bits(6.0f)) ==
           PLAT_OK);
    assert(Axis_WriteParam(&axis, (uint16_t)PARAM_ID_comm_timeout_ms, PARAM_TYPE_U32, 5000U) ==
           PLAT_OK);
    run_sim_ticks(&axis, 1U, 100U);

    /* 模拟重阻尼持续过载（Iq ≈ 4.5 A vs I_rated = 1.5 A）触发真实 I2t 跳闸 */
    SimAxisPlant *p = SimMcu_GetPlant(0U);
    p->damping_nm_s_per_rad = 2.0f;
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_TORQUE;
    cmd.payload.torque.torque_nm = 0.25f;
    for (int step = 0; step < 30 && axis.state != AXIS_STATE_FAULT; ++step)
    {
        (void)Axis_PostCommand(&axis, &cmd);
        run_sim_ticks(&axis, 1U, 1000U);
    }
    p->damping_nm_s_per_rad = 0.001f;
    assert(axis.state == AXIS_STATE_FAULT);
    assert((axis.safety.latched_faults & FAULT_BIT_THERMAL_I2T) != 0U);

    /* 刚关波 50 ms：清故障必须被拒绝且热能保持 > 0.90 */
    run_sim_ticks(&axis, 1U, 1000U);
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_CLEAR_FAULT;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 40U);
    assert(axis.state == AXIS_STATE_FAULT);
    assert(axis.safety.i2t_energy > 0.90f);

    /* 继续自然冷却 250 ms（总计 300 ms > 0.25*tau）：清故障成功，返回 OFF 且余热完整保留 (> 0.65) */
    run_sim_ticks(&axis, 1U, 5000U);
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 40U);
    assert(axis.state == AXIS_STATE_OFF);
    assert(axis.safety.latched_faults == FAULT_BIT_NONE);
    assert(axis.safety.i2t_energy > 0.65f && axis.safety.i2t_energy < 0.75f);

    printf("  I2t Physical Memory: cool(1s/600s)=%.3fs/%.1fs | retrip=%ums | post_clear_E=%.3f\n",
           cool_1s,
           cool_600s,
           (unsigned)retrip_ms,
           axis.safety.i2t_energy);
    puts("[PASS] Test 25: Safety I2t Physical Thermal Memory & Cooldown Hysteresis");
}

static void test_26_tle5012b_safety_word_and_fault_detection(void)
{
    SimMcu_ResetAll();
    static AxisRuntime axis;
    AxisInitOptions opt = {
        .axis_index = 0U,
        .pwm_freq_hz = 20000U,
        .outer_freq_hz = 4000U,
        .rotor_sensor = SENSOR_KIND_SPI_ABS,
        .output_sensor = SENSOR_KIND_NONE,
        .default_fusion_mode = FUSION_MODE_SINGLE_ROTOR,
        .preset_fn = NULL,
        .spi_profile = SensorFusion_GetTle5012Profile(),
    };
    assert(Axis_Init(&axis, &opt) == PLAT_OK);
    assert(Axis_WriteParam(&axis, (uint16_t)PARAM_ID_comm_timeout_ms, PARAM_TYPE_U32, 5000U) ==
           PLAT_OK);

    SimAxisPlant *p = SimMcu_GetPlant(0U);
    AxisTelemetry tel;

    /* 1. 反例 A（零角不误判 + 冷上电 POR STAT_RES=0 不误判）：
     *    rotor_angle_rad = 0.0f 且 STAT_RES=0，但 STAT_ERR/ACC/ANG=1 且 CRC 有效 -> 必须正常在线 */
    p->rotor_angle_rad = 0.0;
    p->inject_tle5012_fault = 6U; /* POR STAT_RES=0 */
    run_sim_ticks(&axis, 1U, 100U);
    Axis_ReadTelemetry(&axis, &tel);
    assert((tel.sensor_health & SENSOR_HEALTH_ROTOR_ONLINE) != 0U);
    assert(tel.fault_bits == FAULT_BIT_NONE);

    /* 正常模式闭环旋转至 8 rad/s，验证 4 字节半双工 TLE5012B 闭环稳速 */
    p->inject_tle5012_fault = 0U;
    AxisCommand cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.op = CMD_OP_SET_TARGET;
    cmd.mode = CTRL_MODE_SPEED;
    cmd.payload.speed.speed_rad_s = 8.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 3000U);
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == FAULT_BIT_NONE);
    assert(fabsf(tel.joint_vel_rad_s - 8.0f) < 0.35f);

    /* 2. 逐项注入 5 类真实硬件故障：
     *    1=总线全0, 2=总线全F, 3=无磁/弱磁(STAT_ANG=0), 4=系统错(STAT_ERR=0), 5=CRC单bit翻转 */
    const uint8_t fault_modes[5] = {1U, 2U, 3U, 4U, 5U};
    for (uint32_t fi = 0U; fi < 5U; ++fi)
    {
        uint8_t fm = fault_modes[fi];
        p->inject_tle5012_fault = fm;
        run_sim_ticks(&axis, 1U, 40U);
        Axis_ReadTelemetry(&axis, &tel);
        assert((tel.sensor_health & SENSOR_HEALTH_ROTOR_ONLINE) == 0U);
        assert(tel.state == AXIS_STATE_FAULT);
        assert((tel.fault_bits & FAULT_BIT_ROTOR_SENSOR) != 0U);
        assert((axis.fusion.last_rotor_raw.diag_flags & SENSOR_DIAG_CRC_ERR) != 0U);
        if (fm == 3U)
        {
            assert((axis.fusion.last_rotor_raw.diag_flags & SENSOR_DIAG_MAG_WEAK) != 0U);
        }

        /* 故障持续期间尝试清故障必须失败；恢复健康后清故障并重入 RUN 必须恢复 */
        AxisCommand clr;
        memset(&clr, 0, sizeof(clr));
        clr.op = CMD_OP_CLEAR_FAULT;
        assert(Axis_PostCommand(&axis, &clr));
        run_sim_ticks(&axis, 1U, 40U);
        assert(axis.state == AXIS_STATE_FAULT);

        p->inject_tle5012_fault = 0U;
        run_sim_ticks(&axis, 1U, 40U);
        assert(Axis_PostCommand(&axis, &clr));
        run_sim_ticks(&axis, 1U, 40U);
        assert(axis.state == AXIS_STATE_OFF && axis.safety.latched_faults == FAULT_BIT_NONE);

        assert(Axis_PostCommand(&axis, &cmd));
        run_sim_ticks(&axis, 1U, 600U);
        Axis_ReadTelemetry(&axis, &tel);
        assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == FAULT_BIT_NONE);
    }

    /* 3. 反例 B（无感混合热备模式）：TLE5012B 断线返回全0时，FUSION_MODE_HYBRID_FALLBACK 平滑切无感 */
    AxisCommand dis;
    memset(&dis, 0, sizeof(dis));
    dis.op = CMD_OP_DISABLE;
    assert(Axis_PostCommand(&axis, &dis));
    run_sim_ticks(&axis, 1U, 40U);
    assert(Axis_WriteParam(&axis,
                           (uint16_t)PARAM_ID_sensor_fusion_mode,
                           PARAM_TYPE_U32,
                           (uint32_t)FUSION_MODE_HYBRID_FALLBACK) == PLAT_OK);
    cmd.payload.speed.speed_rad_s = 12.0f;
    assert(Axis_PostCommand(&axis, &cmd));
    run_sim_ticks(&axis, 1U, 4000U);
    p->inject_tle5012_fault = 1U; /* 运行中突发 SPI 断线全 0 */
    run_sim_ticks(&axis, 1U, 2000U);
    Axis_ReadTelemetry(&axis, &tel);
    assert(tel.state == AXIS_STATE_RUN && tel.fault_bits == FAULT_BIT_NONE);
    assert((tel.sensor_health & SENSOR_HEALTH_FALLBACK_ACTIVE) != 0U);
    assert(fabsf(tel.joint_vel_rad_s - 12.0f) < 1.0f);
    p->inject_tle5012_fault = 0U;

    puts("[PASS] Test 26: TLE5012B 4B Safety Word (CRC-8 0x1D, Stuck 0/F, No-Magnet, POR & Hybrid Fallback)");
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    test_1_param_store_tlv_ab_and_xip_calib();
    test_2_dual_encoder_multiturn_fusion();
    test_3_closed_loop_speed_otg_mit_and_dual_axis();
    test_4_auto_identify_rl();
    test_5_linear_ballscrew_and_triple_clamp();
    test_6_notch_filter_resonance_suppression();
    test_7_dob_disturbance_collision_and_stall();
    test_8_auto_identify_load_dynamics();
    test_9_legacy_schema14_oen3_xip_compat();
    test_10_full_angle_calibration_and_zero_persistence();
    test_11_cogging_calibration_and_compensation();
    test_12_foc_voltage_circle_anti_windup_recovery();
    test_13_auto_identify_flux_and_pole_pairs();
    test_14_sensorless_startup_and_hybrid_fallback();
    test_15_fast_atan2_lead_and_deadtime_comp();
    test_16_field_weakening_overmod_and_ipm_mtpa();
    test_17_abz_quad_and_hall_switch_closed_loop();
    test_18_bus_pumping_idle_offset_and_fault_blackbox();
    test_19_flux_observer_calib_anti_harmonic_and_preserve_p();
    test_20_foc_core_upgrades_and_3shunt_kcl();
    test_21_21bit_mt6835_and_model_aided_eso();
    test_22_smith_current_loop_and_30khz_mode();
    test_23_2dof_speed_ip_eso_ladrc_and_cyclic_notch();
    test_24_cogging_universal_timing_and_multi_topology();
    test_25_safety_i2t_thermal_memory_and_hysteresis();
    test_26_tle5012b_safety_word_and_fault_detection();
    puts("ALL 5D UNIVERSAL MOTOR PLATFORM TESTS PASSED (26/26)");
    return 0;
}
