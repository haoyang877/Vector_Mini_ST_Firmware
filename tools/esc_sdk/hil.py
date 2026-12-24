"""5D 通用电机驱动平台一键桌面 HIL 自动化回归编排器、基线 Diff 引擎与离线 HTML 体检单。

设计原则：
- 零单机硬编码：测试速度档、齿槽阶次与验收门槛统一由 HilBenchConfig / 外部 JSON 配置驱动；
- 强安全兜底：测试前备份全部将被触及的 RAM 参数，try/finally 无条件恢复并下发 Type 110 关波停机；
- 纯标准库离线闭环：直接复用 Platform5dClient、Mock5dAxisTransport、Bode/齿槽/运动 SDK 算法，
  离线单测与实机台架共用同一套编排与 Diff 引擎。
"""

from __future__ import annotations

import dataclasses
import html
import json
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

from .analysis import run_bode_sweep, run_cogging_verification
from .client import Platform5dClient
from .motion import run_motion_verification
from .protocol import STATE_NAMES

HIL_BACKUP_PARAMS: tuple[str, ...] = (
    "cogging_comp_gain",
    "load_coulomb_friction",
    "load_viscous_damping",
    "load_dob_bandwidth_hz",
    "load_dob_comp_gain",
    "load_collision_effort_thr",
    "pos_kp",
    "pos_kd",
    "max_speed",
    "max_accel",
    "max_jerk",
)


@dataclasses.dataclass(frozen=True)
class HilDiffThresholds:
    """相对历史基线的退化拦截门槛（超界即判 REGRESSED 并返回非零退出码）。"""

    max_fast_avg_delta_pct: float = 10.0
    max_fast_peak_delta_pct: float = 15.0
    max_outer_peak_delta_pct: float = 20.0
    max_current_bw_drop_pct: float = 15.0
    max_cogging_on_rms_increase_pct: float = 20.0
    max_cogging_tone_drop_db: float = 3.0


DEFAULT_HIL_DIFF_THRESHOLDS = HilDiffThresholds()


@dataclasses.dataclass(frozen=True)
class HilBenchConfig:
    """桌面 HIL 一键回归套件配置（支持内置构型预设或外部 JSON 覆盖）。"""

    profile_name: str = "yaw_40to1"
    run_self_test: bool = True
    run_current_bode: bool = True
    current_bode_repeats: int = 2
    current_pulse_torque_nm: float | None = None
    cogging_speeds_rad_s: tuple[float, ...] = (0.15, 0.60, 1.00)
    cogging_settle_s: float = 0.6
    cogging_measure_s: float = 1.6
    cogging_order: int = 24
    cogging_min_tone_db: float = 10.0
    cogging_min_rms_reduction_pct: float = 20.0
    run_motion: bool = True
    otg_step_rad: float = 0.8
    mit_amp_rad: float = 0.4
    mit_freq_hz: float = 0.4
    dob_bw_hz: float = 25.0
    dob_comp_gain: float = 0.70
    # 实时算力红线：20 kHz 周期 50 us（均值 <= 50%，峰值 <= 70%），4 kHz 周期 250 us（峰值 <= 48%）
    max_fast_avg_us: float = 25.0
    max_fast_peak_us: float = 35.0
    max_outer_peak_us: float = 120.0
    min_current_bw_hz: float = 300.0
    diff_thresholds: HilDiffThresholds = dataclasses.field(default_factory=HilDiffThresholds)


HIL_PROFILES: dict[str, HilBenchConfig] = {
    "yaw_40to1": HilBenchConfig(
        profile_name="yaw_40to1",
        # 实测 USB-CAN 往返轮询 ~140 Hz（Nyquist ~70 Hz）：40:1×24 槽下 0.15/0.30/0.40 rad/s 对应 22.9/45.8/61.1 Hz
        cogging_speeds_rad_s=(0.15, 0.30, 0.40),
        cogging_order=24,
        min_current_bw_hz=300.0,
        otg_step_rad=0.8,
        mit_amp_rad=0.4,
    ),
    "direct_drive": HilBenchConfig(
        profile_name="direct_drive",
        cogging_speeds_rad_s=(1.50, 3.00),
        cogging_order=42,
        cogging_min_tone_db=8.0,
        cogging_min_rms_reduction_pct=15.0,
        min_current_bw_hz=300.0,
        otg_step_rad=1.0,
        mit_amp_rad=0.5,
    ),
    "wheel": HilBenchConfig(
        profile_name="wheel",
        cogging_speeds_rad_s=(1.50, 3.00),
        cogging_order=42,
        cogging_min_tone_db=8.0,
        cogging_min_rms_reduction_pct=15.0,
        run_motion=False,
        min_current_bw_hz=300.0,
    ),
}


def load_hil_config(
    *,
    profile: str = "yaw_40to1",
    config_path: Path | None = None,
) -> HilBenchConfig:
    """按内置构型名与可选外部 JSON 文件构建不可变 HilBenchConfig。"""
    if profile not in HIL_PROFILES:
        valid = ", ".join(sorted(HIL_PROFILES))
        raise ValueError(f"未知 HIL 构型预设 '{profile}'，可选: {valid}")
    base = HIL_PROFILES[profile]
    if config_path is None:
        return base

    raw = json.loads(config_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError("HIL JSON 配置文件顶层必须为对象")

    diff_raw = raw.get("diff_thresholds")
    diff_cfg = base.diff_thresholds
    if isinstance(diff_raw, dict):
        diff_fields = {f.name for f in dataclasses.fields(HilDiffThresholds)}
        diff_updates = {k: float(v) for k, v in diff_raw.items() if k in diff_fields}
        diff_cfg = dataclasses.replace(diff_cfg, **diff_updates)

    cfg_fields = {f.name for f in dataclasses.fields(HilBenchConfig)} - {"diff_thresholds"}
    updates: dict[str, Any] = {"diff_thresholds": diff_cfg}
    for key, val in raw.items():
        if key not in cfg_fields:
            continue
        if key == "cogging_speeds_rad_s":
            updates[key] = tuple(float(x) for x in val)
        else:
            updates[key] = val
    return dataclasses.replace(base, **updates)


def _backup_ram_params(client: Platform5dClient) -> dict[str, Any]:
    saved: dict[str, Any] = {}
    for name in HIL_BACKUP_PARAMS:
        try:
            _, val = client.read_param(name)
            saved[name] = val
        except Exception:
            continue
    return saved


def _restore_ram_params(client: Platform5dClient, saved: dict[str, Any]) -> None:
    for name, val in saved.items():
        try:
            client.write_param(name, val)
        except Exception:
            pass


def _extract_metrics_summary(stages: dict[str, Any]) -> dict[str, Any]:
    dwt = stages.get("diagnostics", {}).get("dwt", {})
    bode_stage = stages.get("current_bode", {})
    bode = bode_stage.get("bode", {}) if isinstance(bode_stage, dict) else {}
    cog_runs = stages.get("cogging", {}).get("runs", [])
    mot = stages.get("motion", {})

    cog_rms_pcts = [float(r["rms_reduction_pct"]) for r in cog_runs if "rms_reduction_pct" in r]
    cog_tones = [float(r["tone_suppression_db"]) for r in cog_runs if "tone_suppression_db" in r]
    cog_on_rms = [
        float(r["on"]["vel_rms_rad_s"])
        for r in cog_runs
        if isinstance(r.get("on"), dict) and "vel_rms_rad_s" in r["on"]
    ]

    # 优先采用 RUN 态（如 OTG/MIT）下的最大快环均值，避免停机回 IDLE 后 EWMA 衰减失真
    run_dwts = list((mot.get("dwt_by_mode") or {}).values()) if isinstance(mot, dict) else []
    fast_avg_us = (
        max(float(d["fast_avg_us"]) for d in run_dwts if "fast_avg_us" in d)
        if run_dwts
        else dwt.get("fast_avg_us")
    )
    fast_max_us = (
        max(
            [float(dwt["fast_max_us"])]
            + [float(d["fast_max_us"]) for d in run_dwts if "fast_max_us" in d]
        )
        if "fast_max_us" in dwt
        else None
    )

    return {
        "fast_avg_us": round(fast_avg_us, 3) if fast_avg_us is not None else None,
        "fast_max_us": round(fast_max_us, 3) if fast_max_us is not None else None,
        "fast_idle_avg_us": dwt.get("fast_avg_us"),
        "outer_avg_us": dwt.get("outer_avg_us"),
        "outer_max_us": dwt.get("outer_max_us"),
        "outer_overrun_count": dwt.get("outer_overrun_count"),
        "current_bw_3db_hz": bode.get("bandwidth_3db_hz"),
        "current_phase_at_bw_deg": bode.get("phase_at_bw_deg"),
        "cogging_mean_rms_reduction_pct": (
            round(sum(cog_rms_pcts) / len(cog_rms_pcts), 2) if cog_rms_pcts else None
        ),
        "cogging_mean_tone_db": (round(sum(cog_tones) / len(cog_tones), 2) if cog_tones else None),
        "cogging_worst_on_rms_rad_s": (round(max(cog_on_rms), 6) if cog_on_rms else None),
        "otg_overshoot_pct": mot.get("otg", {}).get("overshoot_pct") if mot else None,
        "mit_sine_rms_err_rad": mot.get("mit", {}).get("sine_rms_err_rad") if mot else None,
        "dob_err_reduction_pct": (
            mot.get("dob_rejection", {}).get("error_reduction_pct") if mot else None
        ),
    }


def compare_hil_baseline(
    current_report: dict[str, Any],
    baseline_report: dict[str, Any],
    thresholds: HilDiffThresholds = DEFAULT_HIL_DIFF_THRESHOLDS,
) -> dict[str, Any]:
    """将当前 HIL 体检指标与历史基线逐项比对，判定 IMPROVED / OK / REGRESSED。"""
    cur = current_report.get("metrics_summary", {})
    base = baseline_report.get("metrics_summary", {})
    items: list[dict[str, Any]] = []
    regressions: list[str] = []

    # (metric_key, label, direction, mode, tolerance)
    # direction: "lower" 越小越好；"higher" 越大越好；"zero" 必须为 0
    specs: tuple[tuple[str, str, str, str, float], ...] = (
        ("fast_avg_us", "20 kHz 快环均值 (us)", "lower", "pct", thresholds.max_fast_avg_delta_pct),
        ("fast_max_us", "20 kHz 快环峰值 (us)", "lower", "pct", thresholds.max_fast_peak_delta_pct),
        (
            "outer_max_us",
            "4 kHz 外环峰值 (us)",
            "lower",
            "pct",
            thresholds.max_outer_peak_delta_pct,
        ),
        ("outer_overrun_count", "外环超时次数", "zero", "abs", 0.0),
        (
            "current_bw_3db_hz",
            "电流环 -3 dB 带宽 (Hz)",
            "higher",
            "pct",
            thresholds.max_current_bw_drop_pct,
        ),
        (
            "cogging_worst_on_rms_rad_s",
            "齿槽 ON 最差稳速 RMS (rad/s)",
            "lower",
            "pct",
            thresholds.max_cogging_on_rms_increase_pct,
        ),
        (
            "cogging_mean_tone_db",
            "齿槽主阶次平均抑制 (dB)",
            "higher",
            "abs",
            thresholds.max_cogging_tone_drop_db,
        ),
    )

    for key, label, direction, mode, tol in specs:
        c_val = cur.get(key)
        b_val = base.get(key)
        if c_val is None or b_val is None:
            items.append(
                {
                    "metric": key,
                    "label": label,
                    "baseline": b_val,
                    "current": c_val,
                    "delta": None,
                    "delta_pct": None,
                    "verdict": "SKIPPED",
                }
            )
            continue

        cf = float(c_val)
        bf = float(b_val)
        delta = cf - bf
        delta_pct = (
            (delta / abs(bf) * 100.0) if abs(bf) > 1e-9 else (0.0 if abs(delta) < 1e-9 else 100.0)
        )

        verdict = "OK"
        if direction == "zero":
            if cf > bf or cf > 0.0:
                verdict = "REGRESSED"
        elif direction == "lower":
            bad_val = delta_pct if mode == "pct" else delta
            if bad_val > tol:
                verdict = "REGRESSED"
            elif bad_val < -2.0:
                verdict = "IMPROVED"
        else:
            drop_val = (-delta_pct) if mode == "pct" else (-delta)
            if drop_val > tol:
                verdict = "REGRESSED"
            elif drop_val < -2.0:
                verdict = "IMPROVED"

        if verdict == "REGRESSED":
            regressions.append(key)
        items.append(
            {
                "metric": key,
                "label": label,
                "baseline": b_val,
                "current": c_val,
                "delta": round(delta, 5),
                "delta_pct": round(delta_pct, 2),
                "verdict": verdict,
            }
        )

    return {
        "passed": len(regressions) == 0,
        "regressions": regressions,
        "items": items,
    }


def run_hil_bench(
    client: Platform5dClient,
    config: HilBenchConfig,
    *,
    expected_uid: bytes | None = None,
    clear_fault_first: bool = False,
    ota_runner: Callable[[], dict[str, Any]] | None = None,
    baseline_report: dict[str, Any] | None = None,
    sample_interval_s: float = 0.005,
    poll_interval_s: float = 0.05,
    clock: Callable[[], float] = time.monotonic,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """执行 6 段标准化桌面 HIL 回归套件，异常必关波恢复参数并返回结构化报告。"""
    started_utc = datetime.now(timezone.utc).isoformat()
    stages: dict[str, Any] = {}
    errors: list[str] = []

    # Stage 0: 身份核验 + 参数备份
    info_before = client.identify(expected_uid=expected_uid)
    caps = client.get_caps()
    state_before = client.get_state()
    if clear_fault_first and state_before.fault_bits != 0:
        client.clear_fault()
    client.stop()
    saved_params = _backup_ram_params(client)

    try:
        # Stage 1: 可选热 OTA 升级 + Page A 健康位守恒校验
        info_active = info_before
        if ota_runner is not None:
            try:
                ota_res = ota_runner()
                info_active = client.identify(expected_uid=info_before["uid_bytes"])
                st_post_ota = client.get_state()
                ota_ok = (
                    bool(ota_res.get("passed", True))
                    and info_active["boot_state"] == 1
                    and st_post_ota.fault_bits == 0
                    and (st_post_ota.sensor_health & 0x01) == (state_before.sensor_health & 0x01)
                )
                stages["ota"] = {
                    "passed": ota_ok,
                    "before_version": info_before["app_version"],
                    "after_version": info_active["app_version"],
                    "after_crc32": info_active["image_crc32"],
                    "boot_state": info_active["boot_state"],
                    "summary": ota_res,
                }
            except Exception as exc:
                stages["ota"] = {"passed": False, "error": str(exc)}
                errors.append(f"OTA 阶段异常: {exc}")

        # Stage 2: 首板自检 + DWT 实时算力体检
        if config.run_self_test:
            try:
                st_res = client.run_commissioning_task("self-test", poll_interval_s=poll_interval_s)
                diag_st = client.get_diagnostics(reset_peaks=False)
                hw = diag_st["hw_check"]
                st_ok = bool(st_res["passed"] and hw["completed"] and hw["passed"])
                stages["self_test"] = {
                    "passed": st_ok,
                    "task": st_res,
                    "hw_check": hw,
                }
            except Exception as exc:
                stages["self_test"] = {"passed": False, "error": str(exc)}
                errors.append(f"self-test 失败: {exc}")

        diag = client.get_diagnostics(reset_peaks=False)
        dwt = diag["dwt"]
        dwt_ok = (
            dwt["outer_overrun_count"] == 0
            and dwt["fast_avg_us"] <= config.max_fast_avg_us
            and dwt["fast_max_us"] <= config.max_fast_peak_us
            and dwt["outer_max_us"] <= config.max_outer_peak_us
        )
        stages["diagnostics"] = {
            "passed": dwt_ok,
            "dwt": dwt,
            "limits": {
                "max_fast_avg_us": config.max_fast_avg_us,
                "max_fast_peak_us": config.max_fast_peak_us,
                "max_outer_peak_us": config.max_outer_peak_us,
            },
        }

        # Stage 3: 电流环宽带阶跃 Bode
        if config.run_current_bode and not errors:
            try:
                bode_res = run_bode_sweep(
                    client,
                    loop="current",
                    repeats=config.current_bode_repeats,
                    pulse_torque_nm=config.current_pulse_torque_nm,
                    clock=clock,
                    sleep_fn=sleep_fn,
                )
                bw_hz = bode_res.get("bode", {}).get("bandwidth_3db_hz")
                bode_ok = bool(
                    bode_res.get("passed")
                    and bw_hz is not None
                    and float(bw_hz) >= config.min_current_bw_hz
                )
                stages["current_bode"] = {**bode_res, "passed": bode_ok}
            except Exception as exc:
                stages["current_bode"] = {"passed": False, "error": str(exc)}
                errors.append(f"电流环 Bode 异常: {exc}")

        # Stage 4A: 多速齿槽 OFF/ON 闭环对比
        if config.cogging_speeds_rad_s and not errors:
            cog_runs: list[dict[str, Any]] = []
            try:
                for spd in config.cogging_speeds_rad_s:
                    ev = run_cogging_verification(
                        client,
                        speed_rad_s=float(spd),
                        settle_s=config.cogging_settle_s,
                        measure_s=config.cogging_measure_s,
                        sample_interval_s=sample_interval_s,
                        cogging_order=config.cogging_order,
                        min_tone_db=config.cogging_min_tone_db,
                        min_rms_reduction_pct=config.cogging_min_rms_reduction_pct,
                        clock=clock,
                    )
                    cog_runs.append({"speed_rad_s": float(spd), **ev})
                stages["cogging"] = {
                    "passed": all(bool(r["passed"]) for r in cog_runs),
                    "runs": cog_runs,
                }
            except Exception as exc:
                stages["cogging"] = {"passed": False, "runs": cog_runs, "error": str(exc)}
                errors.append(f"齿槽对比异常: {exc}")

        # Stage 4B: OTG / MIT / 4 kHz DOB 与碰撞闭环验收
        if config.run_motion and not errors:
            try:
                mot_res = run_motion_verification(
                    client,
                    otg_step_rad=config.otg_step_rad,
                    mit_amp_rad=config.mit_amp_rad,
                    mit_freq_hz=config.mit_freq_hz,
                    dob_bw_hz=config.dob_bw_hz,
                    dob_comp_gain=config.dob_comp_gain,
                    dt_s=0.005,
                    clock=clock,
                    sleep_fn=sleep_fn,
                )
                stages["motion"] = mot_res
            except Exception as exc:
                stages["motion"] = {"passed": False, "error": str(exc)}
                errors.append(f"运动验收异常: {exc}")
    finally:
        try:
            client.stop()
        except Exception:
            pass
        _restore_ram_params(client, saved_params)

    # Stage 5: 终态安全审计、最新 DWT 峰值与故障黑匣子核查
    final_state = client.get_state()
    final_diag = client.get_diagnostics(reset_peaks=False)
    freeze_frame = client.read_freeze_frame()
    # 若已执行 motion 碰撞自测，黑匣子允许出现预期的 0x00010000 碰撞冻结帧；否则要求零冻结帧
    ff_unexpected = freeze_frame is not None and not (
        config.run_motion and freeze_frame.get("first_fault_bit") == "0x00010000"
    )
    bb_ok = (
        final_state.fault_bits == 0
        and final_state.state == 5
        and final_diag["dwt"]["outer_overrun_count"] == 0
        and not ff_unexpected
    )
    stages["blackbox"] = {
        "passed": bb_ok,
        "final_state": STATE_NAMES.get(final_state.state, f"STATE_{final_state.state}"),
        "final_fault_bits": f"0x{final_state.fault_bits:08X}",
        "final_outer_overrun_count": final_diag["dwt"]["outer_overrun_count"],
        "freeze_frame": freeze_frame,
        "unexpected_freeze_frame": ff_unexpected,
    }
    # 用全程跑完后的 DWT 覆盖诊断摘要，保证峰值涵盖所有动态阶段
    stages["diagnostics"]["dwt"] = final_diag["dwt"]
    stages["diagnostics"]["passed"] = (
        final_diag["dwt"]["outer_overrun_count"] == 0
        and final_diag["dwt"]["fast_avg_us"] <= config.max_fast_avg_us
        and final_diag["dwt"]["fast_max_us"] <= config.max_fast_peak_us
        and final_diag["dwt"]["outer_max_us"] <= config.max_outer_peak_us
    )

    metrics_summary = _extract_metrics_summary(stages)
    report: dict[str, Any] = {
        "schema_version": 1,
        "mode": "hil-bench",
        "timestamp_utc": started_utc,
        "profile": config.profile_name,
        "identity": {k: v for k, v in info_active.items() if k != "uid_bytes"},
        "capabilities": caps,
        "metrics_summary": metrics_summary,
        "stages": stages,
        "errors": errors,
    }

    diff_res: dict[str, Any] | None = None
    if baseline_report is not None:
        diff_res = compare_hil_baseline(report, baseline_report, config.diff_thresholds)
        report["baseline_diff"] = diff_res

    all_stages_ok = all(bool(st.get("passed", False)) for st in stages.values())
    diff_ok = True if diff_res is None else bool(diff_res["passed"])
    report["passed"] = bool(all_stages_ok and diff_ok and not errors)
    return report


def render_hil_html(
    report: dict[str, Any],
    out_html: Path,
    *,
    title: str = "5D HIL Bench Regression Report",
) -> None:
    """将 HIL 回归 JSON 报告渲染为纯离线单页 HTML 体检单（零第三方依赖）。"""
    safe_title = html.escape(title)
    payload_json = json.dumps(report, ensure_ascii=False).replace("</", "<\\/")
    html_doc = f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>{safe_title}</title>
<style>
body{{margin:0;background:#0b1120;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;padding:22px}}
.wrap{{max-width:1180px;margin:0 auto}}
.card{{background:#111c33;border:1px solid #243452;border-radius:14px;padding:16px 18px;margin-bottom:16px}}
h1{{margin:0 0 8px;font-size:21px}} h2{{margin:0 0 10px;font-size:15px;color:#93c5fd}}
.kpis{{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:12px}}
.kpi{{background:#0f172a;border:1px solid #334155;border-radius:10px;padding:10px 12px}}
.kpi .k{{font-size:12px;color:#94a3b8}} .kpi .v{{font-size:19px;font-weight:700;margin-top:4px}}
.pass{{color:#34d399}} .fail{{color:#fb7185}} .warn{{color:#fbbf24}} .muted{{color:#94a3b8}}
table{{width:100%;border-collapse:collapse;font-size:13px}}
th,td{{padding:7px 10px;border-bottom:1px solid #1e2d48;text-align:left}}
th{{color:#93c5fd}}
svg{{width:100%;height:220px;background:#091020;border-radius:10px;display:block}}
</style></head><body><div class="wrap">
<div class="card"><h1>{safe_title}</h1><div id="hdr" class="muted"></div></div>
<div class="card"><h2>关键性能指标 (Metrics Summary)</h2><div class="kpis" id="kpis"></div></div>
<div class="card"><h2>阶段验收清单 (Stages)</h2><table id="stageTbl"></table></div>
<div class="card"><h2>多速齿槽 OFF vs ON 对比 (rad/s RMS)</h2><svg id="cogSvg" viewBox="0 0 1000 220"></svg></div>
<div class="card" id="diffCard" style="display:none"><h2>相对基线退化审计 (Baseline Diff)</h2><table id="diffTbl"></table></div>
</div><script>
const R = {payload_json};
const M = R.metrics_summary || {{}};
const ID = R.identity || {{}};
document.getElementById("hdr").innerHTML =
  `<b class="${{R.passed ? "pass" : "fail"}}">${{R.passed ? "PASS" : "FAIL"}}</b> · ` +
  `Profile=${{R.profile}} · Node=${{ID.node ?? "-"}} · Ver=${{ID.app_version ?? "-"}} · ` +
  `CRC32=${{ID.image_crc32 ?? "-"}} · Time=${{R.timestamp_utc ?? "-"}}`;
const kpiList = [
  ["fast_avg_us", "20 kHz 快环均值", "us"],
  ["fast_max_us", "20 kHz 快环峰值", "us"],
  ["outer_overrun_count", "外环 Overrun", ""],
  ["current_bw_3db_hz", "电流环 -3 dB", "Hz"],
  ["cogging_mean_rms_reduction_pct", "齿槽平均降幅", "%"],
  ["cogging_mean_tone_db", "主阶次平均抑制", "dB"],
];
document.getElementById("kpis").innerHTML = kpiList.map(([k, lbl, u]) => {{
  const v = M[k];
  return `<div class="kpi"><div class="k">${{lbl}} (${{k}})</div><div class="v">${{v === null || v === undefined ? "-" : v + (u ? " " + u : "")}}</div></div>`;
}}).join("");
const stEntries = Object.entries(R.stages || {{}});
document.getElementById("stageTbl").innerHTML =
  "<thead><tr><th>阶段</th><th>结论</th><th>摘要</th></tr></thead><tbody>" +
  stEntries.map(([name, st]) => {{
    const ok = !!st.passed;
    const summary = st.error ? st.error : (name === "diagnostics" ? `fast=${{st.dwt.fast_avg_us}}/${{st.dwt.fast_max_us}} us, overrun=${{st.dwt.outer_overrun_count}}` : (name === "current_bode" ? `bw=${{st.bode && st.bode.bandwidth_3db_hz}} Hz` : (name === "cogging" ? `${{(st.runs || []).length}} speed(s)` : (name === "blackbox" ? `state=${{st.final_state}}, fault=${{st.final_fault_bits}}` : "OK"))));
    return `<tr><td>${{name}}</td><td class="${{ok ? "pass" : "fail"}}">${{ok ? "PASS" : "FAIL"}}</td><td>${{summary}}</td></tr>`;
  }}).join("") + "</tbody>";
(function plotCog() {{
  const runs = (R.stages && R.stages.cogging && R.stages.cogging.runs) || [];
  const svg = document.getElementById("cogSvg");
  if (!runs.length) {{ svg.innerHTML = `<text x="24" y="110" fill="#94a3b8" font-size="14">未执行齿槽对比阶段</text>`; return; }}
  const W = 1000, H = 220, P = {{l: 60, r: 20, t: 20, b: 36}};
  const ymax = Math.max(1e-4, ...runs.flatMap(r => [(r.off && r.off.vel_rms_rad_s) || 0, (r.on && r.on.vel_rms_rad_s) || 0])) * 1.2;
  const gw = (W - P.l - P.r) / runs.length;
  const bw = Math.min(48, gw * 0.28);
  const ty = v => H - P.b - (v / ymax) * (H - P.t - P.b);
  let out = "";
  runs.forEach((r, idx) => {{
    const cx = P.l + (idx + 0.5) * gw;
    const yOff = ty((r.off && r.off.vel_rms_rad_s) || 0), yOn = ty((r.on && r.on.vel_rms_rad_s) || 0);
    out += `<rect x="${{cx - bw - 4}}" y="${{yOff}}" width="${{bw}}" height="${{H - P.b - yOff}}" fill="#fb7185" rx="4"/>`;
    out += `<rect x="${{cx + 4}}" y="${{yOn}}" width="${{bw}}" height="${{H - P.b - yOn}}" fill="#34d399" rx="4"/>`;
    out += `<text x="${{cx}}" y="${{H - 12}}" fill="#cbd5e1" font-size="12" text-anchor="middle">${{r.speed_rad_s}} rad/s (-${{r.rms_reduction_pct}}%)</text>`;
  }});
  svg.innerHTML = out;
}})();
if (R.baseline_diff) {{
  document.getElementById("diffCard").style.display = "block";
  const rows = R.baseline_diff.items || [];
  document.getElementById("diffTbl").innerHTML =
    "<thead><tr><th>指标</th><th>基线</th><th>当前</th><th>变化</th><th>判定</th></tr></thead><tbody>" +
    rows.map(it => {{
      const cls = it.verdict === "REGRESSED" ? "fail" : (it.verdict === "IMPROVED" ? "pass" : "muted");
      const deltaTxt = it.delta === null ? "-" : `${{it.delta >= 0 ? "+" : ""}}${{it.delta}} (${{it.delta_pct >= 0 ? "+" : ""}}${{it.delta_pct}}%)`;
      return `<tr><td>${{it.label}}</td><td>${{it.baseline ?? "-"}}</td><td>${{it.current ?? "-"}}</td><td>${{deltaTxt}}</td><td class="${{cls}}">${{it.verdict}}</td></tr>`;
    }}).join("") + "</tbody>";
}}
</script></body></html>
"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")
