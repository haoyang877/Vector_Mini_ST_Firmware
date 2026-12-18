#include "axis_runtime_internal.h"
#include "drive_foc.h"
#include "math_fast.h"
#include "mcu_hal.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef CFG_ENABLE_COMMISSIONING
#define CFG_ENABLE_COMMISSIONING 1
#endif

#ifndef CFG_ENABLE_LOAD_NOTCH
#define CFG_ENABLE_LOAD_NOTCH 1
#endif

#ifndef CFG_ENABLE_LOAD_DOB
#define CFG_ENABLE_LOAD_DOB 1
#endif

#ifndef CFG_ENABLE_SENSOR_LINEAR_HALL
#define CFG_ENABLE_SENSOR_LINEAR_HALL 1
#endif

/*
 * 轴运行时前台服务域（纯冷路径 -Oz 非 LTO，与 20 kHz / 4 kHz 实时热域解耦）：
 * - 负责冷启动初始化 Axis_Init、安全与滤波器重算同步、Page A 三表合并落盘、
 *   Axis_ServicePoll 事务编排及跨边界命令/遥测/参数读写门面。
 */

void Axis_SyncSafetyAndFilters(AxisRuntime *axis)
{
    SafetyLimits lim;
    lim.max_phase_current_a =
        fminf(axis->active_cfg.thermal.peak_current_a, axis->board->abs_max_phase_current_a);
    lim.max_bus_current_a = axis->board->abs_max_bus_current_a;
    lim.max_bus_voltage_v = axis->board->abs_max_bus_voltage_v;
    lim.min_bus_voltage_v = axis->board->abs_min_bus_voltage_v;
    lim.mosfet_warn_c = axis->board->abs_max_mosfet_temp_c - 15.0f;
    lim.mosfet_fault_c = axis->board->abs_max_mosfet_temp_c;
    lim.motor_warn_c = axis->active_cfg.thermal.motor_temp_warn_c;
    lim.motor_fault_c = axis->active_cfg.thermal.motor_temp_fault_c;
    lim.rated_current_a = axis->active_cfg.thermal.rated_current_a;
    lim.thermal_tau_s = axis->active_cfg.thermal.thermal_tau_s;
    lim.comm_timeout_ms = axis->param_store.ram.comm_timeout_ms;
    lim.comm_timeout_action = (CommTimeoutAction)axis->param_store.ram.comm_timeout_action;
    axis->safety.limits = lim;

    /* 同步广义传动比、方向、传感融合模式、ABZ 分辨率及测速 PLL 到传感器融合层 */
    axis->fusion.mode = (SensorFusionMode)axis->param_store.ram.sensor_fusion_mode;
    axis->fusion.pole_pairs = axis->active_cfg.electrical.pole_pairs;
    axis->fusion.inv_pole_pairs =
        axis->fusion.pole_pairs > 0U ? (1.0f / (float)axis->fusion.pole_pairs) : 1.0f;
    axis->fusion.gear_ratio = axis->active_load.transmission.trans_ratio_rad_per_unit;
    axis->fusion.inv_gear_ratio =
        axis->fusion.gear_ratio > 1e-6f ? (1.0f / axis->fusion.gear_ratio) : 1.0f;
    axis->fusion.calib.output_direction = axis->active_load.transmission.output_direction;
    SensorFusion_SetPllBandwidth(&axis->fusion, axis->param_store.ram.speed_pll_hz, axis->fast_dt_s);
    SensorFusion_SetAbzCpr(&axis->fusion, axis->param_store.ram.abz_cpr);

    /* 按电流环带宽预计算齿槽超前时间与高速渐出区间（0 ISR 除法，通用适配任意槽数与带宽） */
    float bw_hz = axis->active_cfg.tuning.current_bandwidth_hz;
    if (bw_hz < 100.0f)
    {
        bw_hz = 1000.0f;
    }
    float tau_lead_s = 1.5f * axis->fast_dt_s + (1.0f / (PLAT_TWO_PI * bw_hz));
    axis->cog_lead_q15_per_rad_s = tau_lead_s * PLAT_RAD_TO_Q15;
    float bw_scale = MathFast_Clamp(bw_hz * 0.001f, 0.25f, 2.0f);
    axis->cog_taper_start_rad_s = 40.0f * bw_scale;
    axis->cog_taper_inv_span = 1.0f / (80.0f * bw_scale);

#if CFG_ENABLE_LOAD_NOTCH
    LoadFilterBank_Configure(&axis->load_filters, &axis->active_load, 1.0f / axis->outer_dt_s);
#endif
}

PlatformStatus Axis_Init(AxisRuntime *axis, const AxisInitOptions *opt)
{
    if (axis == NULL || opt == NULL || opt->pwm_freq_hz == 0U || opt->outer_freq_hz == 0U ||
        (opt->pwm_freq_hz % opt->outer_freq_hz) != 0U)
    {
        return PLAT_ERR_INVALID_ARG;
    }

    memset(axis, 0, sizeof(*axis));
    axis->axis_index = opt->axis_index;
    axis->board = Board_GetSpec();
    axis->preset_fn = opt->preset_fn;
    axis->fast_dt_s = 1.0f / (float)opt->pwm_freq_hz;
    axis->outer_dt_s = 1.0f / (float)opt->outer_freq_hz;
    axis->outer_divider = (uint8_t)(opt->pwm_freq_hz / opt->outer_freq_hz);
    axis->outer_budget_cycles = (Mcu_CyclesPerUs() * 1000000U) / opt->outer_freq_hz;
    CyclicStream_Init(axis);
    axis->state = AXIS_STATE_OFF;
    axis->last_iq_ref_a = NAN;
    DiagScope_InitFaultBlackbox(&axis->scope, axis->outer_divider);

    Mcu_PwmDisable(axis->axis_index);
    PlatformStatus st = Board_PowerStageInit(axis->axis_index);
    if (st != PLAT_OK)
    {
        return st;
    }
    st = Mcu_PwmConfigure(axis->axis_index, opt->pwm_freq_hz, axis->board->deadtime_ns);
    if (st != PLAT_OK)
    {
        return st;
    }

    SensorCalibView calib;
    PlatformStatus param_st = ParamStore_LoadAll(&axis->param_store,
                                                 axis->axis_index,
                                                 axis->board,
                                                 opt->preset_fn,
                                                 &axis->active_cfg,
                                                 &axis->active_load,
                                                 &calib);
    axis->factory_joint_zero_rad =
        MathFast_Wrap2Pi(calib.joint_zero_rad - axis->param_store.ram.joint_zero_offset_rad);
    axis->staged_cfg = axis->active_cfg;
    axis->staged_load = axis->active_load;

    if (!axis->param_store.loaded_from_flash && !axis->param_store.legacy_calib_loaded &&
        axis->param_store.ram.sensor_fusion_mode == 0U)
    {
        axis->param_store.ram.sensor_fusion_mode = (uint32_t)opt->default_fusion_mode;
    }

    Board_ResetOffsets(&axis->offsets);
    DriveFoc_Reset(&axis->foc);
    SensorFusion_Init(&axis->fusion,
                      (SensorFusionMode)axis->param_store.ram.sensor_fusion_mode,
                      opt->rotor_sensor,
                      opt->output_sensor,
                      axis->active_cfg.electrical.pole_pairs,
                      axis->active_load.transmission.trans_ratio_rad_per_unit,
                      axis->param_store.ram.speed_pll_hz,
                      &calib);
    if (opt->spi_profile != NULL)
    {
        SensorFusion_SetSpiProfile(&axis->fusion, opt->spi_profile);
    }
    if (!axis->board->has_mosfet_temp)
    {
        axis->mosfet_temp_c = NAN;
    }

    SafetyLimits lim;
    memset(&lim, 0, sizeof(lim));
    Safety_Init(&axis->safety, &lim);
    Axis_SyncSafetyAndFilters(axis);
#if CFG_ENABLE_LOAD_DOB
    LoadDob_Reset(&axis->load_dob, 0.0f);
#endif

    if (param_st != PLAT_OK)
    {
        Safety_LatchAndFreeze(&axis->safety, FAULT_BIT_INVALID_PARAM, NULL);
        axis->state = AXIS_STATE_FAULT;
    }

    FastCommandSnap init_cmd;
    memset(&init_cmd, 0, sizeof(init_cmd));
    init_cmd.primitive = DRIVE_PRIM_FREEWHEEL;
    init_cmd.phase_mask_abc = 0x7U;
    init_cmd.reset_integrators = true;
    axis->fast_cmd_buf[0] = init_cmd;
    axis->fast_cmd_buf[1] = init_cmd;
    return PLAT_OK;
}

#if CFG_ENABLE_COMMISSIONING
static void copy_bytes_fwd(uint8_t *dst, const void *src, size_t n)
{
    if (n == 0U || src == NULL)
    {
        return;
    }
    const uint8_t *s = (const uint8_t *)src;
    for (size_t i = 0U; i < n; ++i)
    {
        dst[i] = s[i];
    }
}

/* 合并已有 Page A 字段与新标定结果，在 ServiceScratch 原地拼装 0 额外 RAM 并写入 Flash */
static bool save_factory_calib_merged(AxisRuntime *axis, const CommissioningResult *res)
{
    if (axis == NULL || res == NULL)
    {
        return false;
    }
    const SensorCalibView prev = axis->fusion.calib;
    FactoryCalibBlobHeader hdr;
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = FACTORY_CALIB_MAGIC;
    hdr.version = FACTORY_CALIB_VERSION;
    hdr.elec_zero_q15 = prev.elec_zero_q15;
    hdr.rotor_direction = prev.direction == -1 ? -1 : 1;
    hdr.calib_flags = prev.calib_flags;
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    hdr.hall_sin_offset = prev.hall_sin_offset;
    hdr.hall_cos_offset = prev.hall_cos_offset;
    hdr.hall_sin_amp = prev.hall_sin_amp > 1e-3f ? prev.hall_sin_amp : 1.0f;
    hdr.hall_cos_amp = prev.hall_cos_amp > 1e-3f ? prev.hall_cos_amp : 1.0f;
    hdr.dual_phase_offset_rad = prev.dual_phase_offset_rad;
#endif
    hdr.joint_zero_rad = axis->factory_joint_zero_rad;
    hdr.output_direction = prev.output_direction == -1 ? -1 : 1;

    if (res->has_elec_zero)
    {
        int8_t new_dir = res->rotor_direction == -1 ? -1 : 1;
        if (!res->has_rotor_lut && new_dir != hdr.rotor_direction)
        {
            hdr.calib_flags &=
                (uint8_t)~(SENSOR_CALIB_FLAG_ROTOR_LUT | SENSOR_CALIB_FLAG_COGGING_LUT);
        }
        hdr.elec_zero_q15 = res->elec_zero_q15;
        hdr.rotor_direction = new_dir;
        hdr.calib_flags |= SENSOR_CALIB_FLAG_ELEC_ZERO;
    }
    if (res->has_rotor_lut)
    {
        hdr.calib_flags |= SENSOR_CALIB_FLAG_ROTOR_LUT;
    }
    if (res->has_cogging_lut)
    {
        hdr.calib_flags |= SENSOR_CALIB_FLAG_COGGING_LUT;
    }
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    if (res->has_dual_output)
    {
        hdr.hall_sin_offset = res->hall_sin_offset;
        hdr.hall_cos_offset = res->hall_cos_offset;
        hdr.hall_sin_amp = res->hall_sin_amp;
        hdr.hall_cos_amp = res->hall_cos_amp;
        hdr.dual_phase_offset_rad = res->dual_phase_offset_rad;
        hdr.output_direction = res->output_direction == -1 ? -1 : 1;
        hdr.calib_flags |= SENSOR_CALIB_FLAG_DUAL_ALIGNED;
        if (res->hall_inverted)
        {
            hdr.calib_flags |= SENSOR_CALIB_FLAG_HALL_INVERTED;
        }
        else
        {
            hdr.calib_flags &= (uint8_t)~SENSOR_CALIB_FLAG_HALL_INVERTED;
        }
    }
#endif

    uint16_t rotor_cnt =
        res->has_rotor_lut
            ? res->rotor_lut_count
            : (((hdr.calib_flags & SENSOR_CALIB_FLAG_ROTOR_LUT) != 0U &&
                prev.rotor_lut_q15_xip != NULL)
                   ? prev.lut_size
                   : 0U);
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    uint16_t out_cnt =
        res->has_dual_output
            ? res->output_lut_count
            : (prev.output_lut_q15_xip != NULL ? prev.output_lut_size : 0U);
#else
    uint16_t out_cnt = 0U;
#endif
    uint16_t cog_cnt =
        res->has_cogging_lut
            ? res->cogging_lut_count
            : (((hdr.calib_flags & SENSOR_CALIB_FLAG_COGGING_LUT) != 0U &&
                prev.cogging_lut_ma_xip != NULL)
                   ? prev.cogging_lut_size
                   : 0U);

    size_t rotor_bytes = (size_t)rotor_cnt * sizeof(int16_t);
    size_t out_bytes = (size_t)out_cnt * sizeof(int16_t);
    size_t cog_bytes = (size_t)cog_cnt * sizeof(int16_t);
    size_t total_bytes = sizeof(FactoryCalibBlobHeader) + rotor_bytes + out_bytes + cog_bytes;
    if (total_bytes > sizeof(axis->scratch.raw_bytes))
    {
        return false;
    }

    uint8_t *buf = axis->scratch.raw_bytes;
    const int16_t *rotor_src = res->has_rotor_lut ? res->rotor_lut_ptr : prev.rotor_lut_q15_xip;
    const int16_t *cog_src = res->has_cogging_lut ? res->cogging_lut_ptr : prev.cogging_lut_ma_xip;
    /* 三段 dst 均严格 <= src（Flash 或 scratch[4096/5120]），正向搬运零重叠且免引入 memmove */
    copy_bytes_fwd(buf + sizeof(hdr), rotor_src, rotor_bytes);
#if CFG_ENABLE_SENSOR_LINEAR_HALL
    const int16_t *out_src = res->has_dual_output ? res->output_lut_ptr : prev.output_lut_q15_xip;
    copy_bytes_fwd(buf + sizeof(hdr) + rotor_bytes, out_src, out_bytes);
#endif
    copy_bytes_fwd(buf + sizeof(hdr) + rotor_bytes + out_bytes, cog_src, cog_bytes);

    hdr.cogging_lut_count = cog_cnt;
    hdr.rotor_lut_count = rotor_cnt;
    hdr.output_lut_count = out_cnt;
    hdr.crc32 = 0U;
    memcpy(buf, &hdr, sizeof(hdr));
    hdr.crc32 = MathFast_Crc32(buf, total_bytes);
    memcpy(buf, &hdr, sizeof(hdr));

    SensorCalibView new_calib;
    bool had_user_page = axis->param_store.loaded_from_flash;
    if (ParamStore_SaveFactoryCalib(
            &axis->param_store, axis->axis_index, buf, total_bytes, &new_calib) != PLAT_OK)
    {
        return false;
    }
    if (!had_user_page)
    {
        /* 首次将老 schema14 迁移至 5D FCAL 时，同步落盘 Page B 保留节点号与预设 */
        (void)Axis_SaveUserParams(axis);
    }
    uint32_t primask = Mcu_CriticalEnter();
    axis->factory_joint_zero_rad = new_calib.joint_zero_rad;
    if (fabsf(axis->param_store.ram.joint_zero_offset_rad) > 1e-6f)
    {
        new_calib.joint_zero_rad =
            MathFast_Wrap2Pi(new_calib.joint_zero_rad + axis->param_store.ram.joint_zero_offset_rad);
        new_calib.calib_flags |= SENSOR_CALIB_FLAG_JOINT_ZERO;
    }
    axis->fusion.calib = new_calib;
    axis->fusion.multiturn_locked = false;
    axis->fusion.lock_sin_sum = 0U;
    axis->fusion.lock_cos_sum = 0U;
    axis->fusion.lock_sample_cnt = 0U;
    axis->fusion.dual_mismatch_streak = 0U;
    if (res->has_elec_zero || res->has_rotor_lut)
    {
        axis->fusion.initialized = false;
    }
    Mcu_CriticalExit(primask);
    return true;
}

static void write_f32_param(AxisRuntime *axis, uint16_t param_id, float value)
{
    uint32_t bits = 0U;
    memcpy(&bits, &value, 4U);
    (void)Axis_WriteParam(axis, param_id, PARAM_TYPE_F32, bits);
}
#endif

void Axis_ServicePoll(AxisRuntime *axis)
{
    Mcu_WatchdogKick();

#if CFG_ENABLE_COMMISSIONING
    if (axis->pending_comm_save != (uint8_t)COMM_SAVE_NONE && Axis_IsSafeForFlash(axis))
    {
        const CommissioningResult *res = Commissioning_GetResult(&axis->commissioning);
        CommSaveKind save_kind = (CommSaveKind)axis->pending_comm_save;
        axis->pending_comm_save = (uint8_t)COMM_SAVE_NONE;

        if (save_kind == COMM_SAVE_USER_PAGE_B)
        {
            if (res->has_rl)
            {
                write_f32_param(axis, (uint16_t)PARAM_ID_motor_rs_ohm, res->rs_ohm);
                write_f32_param(axis, (uint16_t)PARAM_ID_motor_ld_h, res->ld_h);
                write_f32_param(axis, (uint16_t)PARAM_ID_motor_lq_h, res->lq_h);
            }
            if (res->has_flux)
            {
                (void)Axis_WriteParam(axis,
                                      (uint16_t)PARAM_ID_motor_pole_pairs,
                                      PARAM_TYPE_U32,
                                      (uint32_t)res->pole_pairs);
                write_f32_param(axis, (uint16_t)PARAM_ID_motor_flux_wb, res->flux_wb);
            }
            if (res->has_load_id)
            {
                write_f32_param(axis, (uint16_t)PARAM_ID_load_inertia_eq, res->load_inertia_eq);
                write_f32_param(
                    axis, (uint16_t)PARAM_ID_load_viscous_damping, res->load_viscous_damping);
                write_f32_param(
                    axis, (uint16_t)PARAM_ID_load_coulomb_friction, res->load_coulomb_friction);
                write_f32_param(
                    axis, (uint16_t)PARAM_ID_load_static_bias_effort, res->load_static_bias_effort);
            }
            PlatformStatus st_save = Axis_SaveUserParams(axis);
            axis->last_comm_result =
                (uint8_t)((st_save == PLAT_OK) ? COMM_RES_SUCCEEDED : COMM_RES_SAVE_FAILED);
            axis->last_comm_committed = (st_save == PLAT_OK) ? 1U : 0U;
        }
        else if (save_kind == COMM_SAVE_CALIB_PAGE_A)
        {
            if (!Commissioning_Finalize(&axis->commissioning) ||
                !save_factory_calib_merged(axis, Commissioning_GetResult(&axis->commissioning)))
            {
                axis->pending_comm_fault = FAULT_BIT_CALIBRATION_FAIL;
                axis->last_comm_result = (uint8_t)COMM_RES_SAVE_FAILED;
                axis->last_comm_committed = 0U;
            }
            else
            {
                axis->last_comm_result = (uint8_t)COMM_RES_SUCCEEDED;
                axis->last_comm_committed = 1U;
            }
        }
        else if (save_kind == COMM_SAVE_ZERO_PAGE_B)
        {
            if (axis->param_store.ram_revision < 0xFFFFFFFFU)
            {
                axis->param_store.ram_revision++;
            }
            PlatformStatus st_save = Axis_SaveUserParams(axis);
            axis->last_comm_result =
                (uint8_t)((st_save == PLAT_OK) ? COMM_RES_SUCCEEDED : COMM_RES_SAVE_FAILED);
            axis->last_comm_committed = (st_save == PLAT_OK) ? 1U : 0U;
        }
    }
#endif

    if (axis->bootload_requested && Axis_IsSafeForFlash(axis))
    {
        axis->bootload_requested = false;
        Mcu_RequestBootloader(BOOT_REQUEST_MAGIC, axis->bootload_arg);
    }
}

bool Axis_PostCommand(AxisRuntime *axis, const AxisCommand *cmd)
{
    if (axis == NULL || cmd == NULL)
    {
        return false;
    }
    uint8_t next_idx = axis->cmd_write_idx ^ 1U;
    axis->cmd_mailbox[next_idx] = *cmd;
    Mcu_MemoryBarrier();
    axis->cmd_write_idx = next_idx;
    axis->cmd_published_seq = axis->cmd_published_seq + 1U;
    return true;
}

void Axis_ReadTelemetry(const AxisRuntime *axis, AxisTelemetry *out)
{
    if (axis == NULL || out == NULL)
    {
        return;
    }
    *out = axis->telemetry_buf[axis->telemetry_idx];
}

bool Axis_ReadFreezeFrame(const AxisRuntime *axis, FaultFreezeFrame *out)
{
    return axis != NULL && Safety_ReadFreezeFrame(&axis->safety, out);
}

bool Axis_IsSafeForFlash(const AxisRuntime *axis)
{
    if (axis == NULL)
    {
        return false;
    }
    FastStatusSnap st = axis->fast_status_buf[axis->fast_status_idx];
    return (axis->state == AXIS_STATE_OFF || axis->state == AXIS_STATE_FAULT ||
            axis->state == AXIS_STATE_BOOTLOAD) &&
           st.pwm_actually_off;
}

PlatformStatus Axis_ReadParam(const AxisRuntime *axis,
                              uint16_t param_id,
                              ParamType *out_type,
                              uint32_t *out_raw_bits)
{
    return axis != NULL ? ParamStore_Read(&axis->param_store, param_id, out_type, out_raw_bits)
                        : PLAT_ERR_INVALID_ARG;
}

PlatformStatus
Axis_WriteParam(AxisRuntime *axis, uint16_t param_id, ParamType type, uint32_t raw_bits)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    bool needs_recompute = false;
    PlatformStatus st = ParamStore_Write(
        &axis->param_store, axis->board, param_id, type, raw_bits, axis->state, &needs_recompute);
    if (st != PLAT_OK)
    {
        return st;
    }
    MotorConfig cand_cfg;
    LoadModel cand_load;
    st = ParamStore_ExportModels(&axis->param_store, axis->board, &cand_cfg, &cand_load);
    if (st != PLAT_OK)
    {
        return st;
    }
    axis->staged_cfg = cand_cfg;
    axis->staged_load = cand_load;
    Mcu_MemoryBarrier();
    axis->cfg_publish_seq = axis->cfg_publish_seq + 1U;
    (void)needs_recompute;
    return PLAT_OK;
}

PlatformStatus Axis_SaveUserParams(AxisRuntime *axis)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (!Axis_IsSafeForFlash(axis))
    {
        return PLAT_ERR_DENIED_STATE;
    }
    return ParamStore_SaveUser(&axis->param_store, axis->axis_index);
}

PlatformStatus Axis_RestoreUserDefaults(AxisRuntime *axis)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (!Axis_IsSafeForFlash(axis))
    {
        return PLAT_ERR_DENIED_STATE;
    }
    MotorConfig cand_cfg;
    LoadModel cand_load;
    PlatformStatus st = ParamStore_RestoreDefaults(
        &axis->param_store, axis->board, axis->preset_fn, &cand_cfg, &cand_load);
    if (st != PLAT_OK)
    {
        return st;
    }
    axis->staged_cfg = cand_cfg;
    axis->staged_load = cand_load;
    Mcu_MemoryBarrier();
    axis->cfg_publish_seq = axis->cfg_publish_seq + 1U;
    uint32_t primask = Mcu_CriticalEnter();
    axis->fusion.calib.joint_zero_rad = axis->factory_joint_zero_rad;
    axis->fusion.multiturn_locked = false;
    Mcu_CriticalExit(primask);
    return PLAT_OK;
}

PlatformStatus Axis_ReadSavedParam(const AxisRuntime *axis,
                                   uint16_t param_id,
                                   ParamType *out_type,
                                   uint32_t *out_raw_bits)
{
    if (axis == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (!Axis_IsSafeForFlash(axis))
    {
        return PLAT_ERR_DENIED_STATE;
    }
    return ParamStore_ReadSaved(
        &axis->param_store, axis->preset_fn, param_id, out_type, out_raw_bits);
}

void Axis_ReadParamStatus(const AxisRuntime *axis,
                          uint32_t *out_rev,
                          uint32_t *out_saved_rev,
                          uint8_t *out_flags)
{
    if (axis == NULL)
    {
        return;
    }
    uint32_t rev = axis->param_store.ram_revision;
    uint32_t srev = axis->param_store.saved_revision;
    uint8_t flags = 0U;
    if (srev != 0U)
    {
        flags |= PARAM_STS_FLAG_HAS_SAVED;
    }
    if (srev == 0U || rev != srev)
    {
        flags |= PARAM_STS_FLAG_DIRTY;
    }
    if (axis->param_store.last_save_failed)
    {
        flags |= PARAM_STS_FLAG_SAVE_FAILED;
    }
    if (out_rev != NULL)
    {
        *out_rev = rev;
    }
    if (out_saved_rev != NULL)
    {
        *out_saved_rev = srev;
    }
    if (out_flags != NULL)
    {
        *out_flags = flags;
    }
}

bool Axis_ReadCoordinateCrc(const AxisRuntime *axis, bool saved_only, uint32_t *out_crc)
{
    if (axis == NULL || !Axis_IsSafeForFlash(axis))
    {
        return false;
    }
    return ParamStore_ComputeCoordinateCrc(
        &axis->param_store, &axis->fusion.calib, saved_only, out_crc);
}
