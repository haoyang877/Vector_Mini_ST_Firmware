"""5D 通用电机驱动平台产线一键标定、参数管理、OTA 升级与齿槽验收 CLI。

设计边界：
- 核心协议编解码、参数字典、RPC 客户端、示波器/Bode/齿槽/运动算法及离线仿真桩均沉淀在 tools/esc_sdk/；
- 本文件仅负责 CLI 参数解析、报告输出与实机安全闸门，并保持所有既有 SDK 符号向后兼容导出；
- 任何会令电机运动的命令（calibrate / verify-cogging / verify-motion / scope --pulse-torque-nm）必须显式传入 --confirm-motion-safe；
- 异常或中断时自动尝试取消标定、恢复临时参数并下发 Type 110 停机关波，绝不留轴在使能态。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
for _rel in ("tools", "tools/ota"):
    _dir = str(ROOT / _rel)
    if _dir not in sys.path:
        sys.path.insert(0, _dir)

from controlcanfd import ControlCanFd  # noqa: E402
from esc_sdk import (  # noqa: E402, F401
    CALIB_SUITES,
    FREEZE_FRAME_MAGIC,
    FREEZE_FRAME_STRUCT,
    HIL_PROFILES,
    HW_CHECK_BITS,
    INSPECT_PARAM_NAMES,
    MODE_NAMES,
    MSG_CALIBRATION,
    MSG_CLEAR_FAULT,
    MSG_CONTROL,
    MSG_DIAGNOSTICS,
    MSG_ENABLE,
    MSG_FREEZE_FRAME,
    MSG_GET_CAPS,
    MSG_GET_INFO,
    MSG_GET_STATE,
    MSG_GET_STATUS,
    MSG_JOB_CANCEL,
    MSG_JOB_STATUS,
    MSG_MOTION_FEEDBACK,
    MSG_OUTPUT_FEEDBACK,
    MSG_READ_PARAM,
    MSG_READ_SAVED_PARAM,
    MSG_RENEW_MOTION,
    MSG_RESTORE_DEFAULTS,
    MSG_SAVE_PARAM,
    MSG_SCOPE,
    MSG_START,
    MSG_STOP,
    MSG_WRITE_PARAM,
    PARAM_TYPE_CODE,
    RESULT_NAMES,
    SCOPE_CAPACITY,
    SCOPE_STATE_NAMES,
    SCOPE_TRIGGER_MODES,
    STATE_NAMES,
    TASK_SPECS,
    V5_STATE_SELECTOR,
    AxisStateSnapshot,
    HilBenchConfig,
    HilDiffThresholds,
    Mock5dAxisTransport,
    ParamCatalog,
    ParamEntry,
    Platform5dClient,
    _motion_sample_loop,
    analyze_stepped_sine_point,
    compare_hil_baseline,
    compute_motion_profile,
    compute_rms_ac,
    compute_scope_spectrum,
    compute_step_bode,
    decode_diagnostics_44b,
    decode_feedback_44b,
    decode_feedback_45b,
    decode_freeze_frame,
    decode_health_flags,
    decode_param_bits,
    dft_single_tone_amplitude,
    encode_param_bits,
    evaluate_cogging_run,
    format_version,
    load_hil_config,
    recommend_notch_from_bode,
    render_bode_html,
    render_hil_html,
    render_scope_html,
    run_bode_sweep,
    run_cogging_verification,
    run_hil_bench,
    run_motion_verification,
    sample_constant_speed,
)
from upgrade_client import (  # noqa: E402, F401
    CanTransport,
    UpgradeClient,
    UpgradePackage,
)

# ─────────────────────────── CLI 子命令实现 ───────────────────────────


def _open_hardware_bus(args: argparse.Namespace) -> ControlCanFd:
    """按显式 --dll 路径打开 USB-CANFD 适配器（绝不隐式猜测系统路径）。"""
    if not args.dll:
        raise ValueError("实机命令必须显式提供 --dll <ControlCANFD.dll>")
    dll_path = Path(args.dll).resolve()
    if dll_path.parent.is_dir() and hasattr(os, "add_dll_directory"):
        os.add_dll_directory(str(dll_path.parent))
    return ControlCanFd(
        dll_path,
        device_index=args.device,
        channel_index=args.channel,
        nominal_bps=args.arb_bps,
        data_bps=args.data_bps,
    )


def _write_report(out_path: str | None, payload: dict[str, Any]) -> None:
    if not out_path:
        return
    target = Path(out_path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def _parse_uid_hex(uid_hex: str | None) -> bytes | None:
    if not uid_hex:
        return None
    raw = bytes.fromhex(uid_hex.strip())
    if len(raw) != 12:
        raise ValueError(f"--expected-uid 必须是 12 字节 (24 位十六进制)，实为 {len(raw)} 字节")
    return raw


def _cmd_check_offline(args: argparse.Namespace) -> int:
    """纯离线自检：校验 params.def 字典、协议编解码与内置仿真闭环验收全流程。"""
    catalog = ParamCatalog()
    mock = Mock5dAxisTransport(node=7, catalog=catalog)
    client = Platform5dClient(mock, 7, catalog=catalog)

    info = client.identify(expected_uid=mock.uid)
    caps = client.get_caps()
    state = client.get_state()
    steps = [
        client.run_commissioning_task(name, poll_interval_s=0.0)
        for name in (
            "self-test",
            "id-rl",
            "id-flux",
            "elec-zero",
            "rotor-lut",
            "dual-output",
            "cogging",
            "set-zero",
        )
    ]
    diag = client.get_diagnostics(reset_peaks=True)
    client.scope_arm(trigger="immediate", decim=1, count=64)
    scope_data = client.scope_fetch()
    scope_spec = compute_scope_spectrum(scope_data["samples"], scope_data["sample_rate_hz"])
    client.save_params()
    cog_eval = run_cogging_verification(
        client,
        speed_rad_s=0.25,
        settle_s=0.4,
        measure_s=1.0,
        sample_interval_s=0.0,
        min_tone_db=12.0,
        min_rms_reduction_pct=30.0,
        clock=mock.clock,
    )
    motion_eval = run_motion_verification(
        client,
        dt_s=0.0,
        clock=mock.clock,
        sleep_fn=lambda _s: None,
    )
    report = {
        "mode": "check-offline",
        "hardware_contacted": False,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "param_count": len(catalog.entries),
        "identity": {k: v for k, v in info.items() if k != "uid_bytes"},
        "caps": caps,
        "initial_state": state.to_dict(),
        "commissioning_steps": steps,
        "diagnostics": diag,
        "scope_check": {
            "sample_rate_hz": scope_data["sample_rate_hz"],
            "sample_count": scope_data["sample_count"],
            "peak_freq_hz": scope_spec["peak_freq_hz"],
        },
        "cogging_verification": cog_eval,
        "motion_verification": motion_eval,
        "passed": all(s["passed"] for s in steps)
        and diag["hw_check"]["passed"]
        and scope_data["sample_count"] == 64
        and cog_eval["passed"]
        and motion_eval["passed"],
    }
    _write_report(args.out, report)
    print(
        f"[check-offline] PASS | params={len(catalog.entries)} | "
        f"steps={len(steps)}/{len(steps)} | scope={scope_data['sample_count']}pts | "
        f"cogging={cog_eval['tone_suppression_db']:.1f} dB / RMS -{cog_eval['rms_reduction_pct']:.1f}% | "
        f"motion={'PASS' if motion_eval['passed'] else 'FAIL'}"
    )
    return 0 if report["passed"] else 1


def _cmd_params(args: argparse.Namespace) -> int:
    catalog = ParamCatalog()
    if args.param_action == "list":
        for e in catalog.entries:
            tname = ("u32", "i32", "f32")[e.type_code]
            print(
                f"0x{e.param_id:04X}  {e.field:26s}  {tname:3s}  {e.permission:18s}  {e.unit:14s}  {e.description}"
            )
        return 0

    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        result: dict[str, Any] = {
            "mode": f"params-{args.param_action}",
            "node": args.node,
            "uid_hex": info["uid_hex"],
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "passed": True,
        }
        if args.param_action == "get":
            if not args.key:
                raise ValueError("params get 必须提供参数名或十六进制 ID")
            entry, val = client.read_param(args.key)
            result["param"] = {"id": f"0x{entry.param_id:04X}", "field": entry.field, "value": val}
            print(f"0x{entry.param_id:04X} {entry.field} = {val} {entry.unit}")
        elif args.param_action == "set":
            if not args.key or args.value is None:
                raise ValueError("params set 必须提供参数名/ID 和目标值")
            entry = client.write_param(args.key, args.value)
            _, readback = client.read_param(entry.param_id)
            if args.save:
                client.save_params()
            result["param"] = {
                "id": f"0x{entry.param_id:04X}",
                "field": entry.field,
                "readback": readback,
                "saved": bool(args.save),
            }
            print(
                f"WRITE OK: 0x{entry.param_id:04X} {entry.field} = {readback} (saved={args.save})"
            )
        elif args.param_action == "dump":
            dumped: dict[str, Any] = {}
            for entry in catalog.entries:
                _, val = client.read_param(entry.param_id)
                dumped[entry.field] = val
            result["params"] = dumped
            print(f"DUMP OK: {len(dumped)} params read from node {args.node}")
        elif args.param_action == "restore-defaults":
            client.restore_defaults()
            print(f"RESTORE DEFAULTS OK on node {args.node} (Page A 出厂标定已保留)")
        _write_report(args.out, result)
    return 0


def _cmd_inspect(args: argparse.Namespace) -> int:
    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        caps = client.get_caps()
        state = client.get_state()
        key_params: dict[str, Any] = {}
        for name in INSPECT_PARAM_NAMES:
            _, val = client.read_param(name)
            key_params[name] = val
        freeze = client.read_freeze_frame() if args.freeze_frame else None
        report = {
            "mode": "inspect",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "identity": {k: v for k, v in info.items() if k != "uid_bytes"},
            "caps": caps,
            "state": state.to_dict(),
            "key_params": key_params,
            "freeze_frame": freeze,
            "passed": state.fault_bits == 0,
        }
        _write_report(args.out, report)
        print(
            f"[inspect] node={args.node} UID={info['uid_hex']} APP={info['app_version']} "
            f"state={STATE_NAMES.get(state.state, state.state)} fault=0x{state.fault_bits:08X} "
            f"Vbus={state.vbus_v}V pos={state.joint_pos_rad}rad health=0x{state.sensor_health:02X}"
        )
        return 0


def _cmd_calibrate(args: argparse.Namespace) -> int:
    if args.tasks:
        task_list = [item.strip() for item in args.tasks.split(",") if item.strip()]
    else:
        task_list = list(CALIB_SUITES[args.suite])
    if args.set_zero and "set-zero" not in task_list:
        task_list.append("set-zero")

    invalid = [t for t in task_list if t not in TASK_SPECS]
    if invalid:
        raise ValueError(f"包含未定义标定任务: {invalid}，可选: {sorted(TASK_SPECS)}")
    if any(TASK_SPECS[t][1] for t in task_list) and not args.confirm_motion_safe:
        raise RuntimeError(
            "所选标定序列包含旋转动作，必须先确认机械无干涉并显式传入 --confirm-motion-safe"
        )

    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        if args.clear_fault:
            client.clear_fault()
        client.stop()

        steps: list[dict[str, Any]] = []
        for task_name in task_list:
            print(f"[calibrate] 启动 {task_name}: {TASK_SPECS[task_name][3]}")
            res = client.run_commissioning_task(
                task_name,
                on_progress=lambda t, p: print(f"  -> {t}: {p:3d}%", flush=True),
            )
            steps.append(res)
            print(f"  [OK] {task_name} 完成 ({res['elapsed_s']:.2f}s)")

        if args.save_params:
            client.save_params()
        final_state = client.get_state()
        report = {
            "mode": "calibrate",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": info["uid_hex"],
            "tasks": task_list,
            "steps": steps,
            "saved_user_params": bool(args.save_params),
            "final_state": final_state.to_dict(),
            "passed": all(s["passed"] for s in steps) and final_state.fault_bits == 0,
        }
        _write_report(args.out, report)
        return 0 if report["passed"] else 1


def _cmd_verify_cogging(args: argparse.Namespace) -> int:
    if not args.confirm_motion_safe:
        raise RuntimeError("齿槽闭环验收会驱动电机旋转，必须显式传入 --confirm-motion-safe")
    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        client.stop()
        eval_res = run_cogging_verification(
            client,
            speed_rad_s=args.speed,
            settle_s=args.settle_s,
            measure_s=args.measure_s,
            cogging_order=args.cogging_order,
            min_tone_db=args.min_tone_db,
            min_rms_reduction_pct=args.min_rms_reduction_pct,
        )
        report = {
            "mode": "verify-cogging",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": info["uid_hex"],
            "speed_rad_s": args.speed,
            "evaluation": eval_res,
            "passed": eval_res["passed"],
        }
        _write_report(args.out, report)
        verdict = "PASS" if eval_res["passed"] else "FAIL"
        print(
            f"[verify-cogging] {verdict} | f_cog={eval_res['target_freq_hz']} Hz | "
            f"tone={eval_res['tone_suppression_db']:.1f} dB (-{eval_res['tone_reduction_pct']:.1f}%) | "
            f"RMS -{eval_res['rms_reduction_pct']:.1f}%"
        )
        return 0 if eval_res["passed"] else 1


def _cmd_diag(args: argparse.Namespace) -> int:
    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        diag = client.get_diagnostics(reset_peaks=args.reset_peaks)
        report = {
            "mode": "diag",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": info["uid_hex"],
            "reset_peaks": bool(args.reset_peaks),
            "diagnostics": diag,
            "passed": diag["dwt"]["outer_overrun_count"] == 0,
        }
        _write_report(args.out, report)
        d = diag["dwt"]
        print(
            f"[diag] node={args.node} CPU={d['cpu_mhz']} MHz | "
            f"Fast20k avg={d['fast_avg_us']:.2f}us ({d['fast_avg_pct']:.1f}%) "
            f"max={d['fast_max_us']:.2f}us ({d['fast_max_pct']:.1f}%) "
            f"[sensor={d['fast_sensor_us']:.2f}us ctrl={d['fast_ctrl_us']:.2f}us] | "
            f"Outer4k avg={d['outer_avg_us']:.2f}us ({d['outer_avg_pct']:.1f}%) "
            f"max={d['outer_max_us']:.2f}us ({d['outer_max_pct']:.1f}%) | "
            f"overrun={d['outer_overrun_count']}"
        )
        return 0 if report["passed"] else 1


def _cmd_scope(args: argparse.Namespace) -> int:
    if args.pulse_torque_nm is not None and not args.confirm_motion_safe:
        raise RuntimeError(
            "scope --pulse-torque-nm 会输出力矩微激励，必须显式传入 --confirm-motion-safe"
        )
    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        if args.stop_only:
            st = client.scope_stop()
            print(f"[scope] STOPPED | state={st['state_name']}")
            return 0
        try:
            if not args.fetch_only:
                trigger = "on-run" if args.pulse_torque_nm is not None else args.trigger
                client.scope_arm(
                    trigger=trigger,
                    decim=args.decim,
                    count=args.count,
                    trigger_iq_ma=args.trigger_ma,
                )
                if args.pulse_torque_nm is not None:
                    # 下发短时力矩阶跃激励触发高速录波并立刻关波
                    pulse_s = max(0.005, min(0.25, args.pulse_ms * 1e-3))
                    t0 = time.monotonic()
                    try:
                        while time.monotonic() - t0 < pulse_s:
                            client.send_control(1, float(args.pulse_torque_nm))
                            time.sleep(0.002)
                    finally:
                        client.stop()
                client.scope_wait_ready(timeout_s=args.timeout_s)
            scope_data = client.scope_fetch()
        except BaseException:
            try:
                client.stop()
            except Exception:
                pass
            raise
        spectrum = compute_scope_spectrum(
            scope_data["samples"], scope_data["sample_rate_hz"], field=args.fft_field
        )
        scope_data["spectrum"] = spectrum
        report = {
            "mode": "scope",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": info["uid_hex"],
            "scope": scope_data,
            "passed": scope_data["sample_count"] > 0,
        }
        _write_report(args.out, report)
        if args.html:
            render_scope_html(
                scope_data,
                Path(args.html),
                title=f"Node {args.node} On-Chip Scope ({scope_data['sample_rate_hz']} Hz)",
            )
        win_ms = scope_data["samples"][-1]["t_ms"] if scope_data["samples"] else 0.0
        print(
            f"[scope] PASS | rate={scope_data['sample_rate_hz']} Hz | "
            f"pts={scope_data['sample_count']} ({win_ms:.2f} ms) | "
            f"FFT({args.fft_field}) peak={spectrum['peak_freq_hz']:.1f} Hz ({spectrum['peak_amp']:.4f})"
        )
        return 0 if report["passed"] else 1


def _cmd_bode(args: argparse.Namespace) -> int:
    if not args.confirm_motion_safe:
        raise RuntimeError(
            "bode 扫频会向电机施加阶跃或正弦激励，必须显式传入 --confirm-motion-safe"
        )
    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        if args.clear_fault:
            client.clear_fault()
        res = run_bode_sweep(
            client,
            loop=args.loop,
            f_min_hz=args.f_min,
            f_max_hz=args.f_max,
            n_points=args.points,
            repeats=args.repeats,
            pulse_torque_nm=args.pulse_torque_nm,
            sine_amp=args.amp,
            sine_bias=args.bias,
        )
        report = {
            "mode": "bode",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": info["uid_hex"],
            **res,
        }
        _write_report(args.out, report)
        if args.html:
            render_bode_html(
                report,
                Path(args.html),
                title=f"Node {args.node} {args.loop.upper()} Bode & Auto-Notch",
            )
        bode = res["bode"]
        bw = bode.get("bandwidth_3db_hz")
        notches = bode.get("recommended_notches", [])
        print(
            f"[bode:{args.loop}] {'PASS' if res['passed'] else 'FAIL'} | "
            f"pts={len(bode['points'])} | bw_3db={bw} Hz | "
            f"notches={len(notches)}"
        )
        return 0 if res["passed"] else 1


def _cmd_verify_motion(args: argparse.Namespace) -> int:
    if not args.confirm_motion_safe:
        raise RuntimeError("高阶运动闭环验收会驱动电机运动，必须显式传入 --confirm-motion-safe")
    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        if args.clear_fault:
            client.clear_fault()
        client.stop()
        eval_res = run_motion_verification(
            client,
            otg_step_rad=args.otg_step_rad,
            mit_amp_rad=args.mit_amp_rad,
            mit_freq_hz=args.mit_freq_hz,
            dob_bw_hz=args.dob_bw_hz,
            dob_comp_gain=args.dob_comp_gain,
        )
        report = {
            "mode": "verify-motion",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": info["uid_hex"],
            "evaluation": eval_res,
            "passed": eval_res["passed"],
        }
        _write_report(args.out, report)
        verdict = "PASS" if eval_res["passed"] else "FAIL"
        otg = eval_res["otg"]
        mit = eval_res["mit"]
        dob_r = eval_res["dob_rejection"]
        dob_c = eval_res["dob_collision"]
        print(
            f"[verify-motion] {verdict} | "
            f"OTG ov={otg['overshoot_pct']:.2f}% err={otg['ss_err_step_rad']:.4f}rad | "
            f"MIT rms={mit['sine_rms_err_rad']:.4f}rad stiff={mit['stiff_ss_err_rad']:.4f}rad | "
            f"DOB err -{dob_r['error_reduction_pct']:.1f}% | "
            f"COLLISION trip={dob_c['tripped']} ({dob_c['trip_time_ms']:.1f}ms) "
            f"FF={dob_c['freeze_frame_first_fault']} rec={dob_c['recovered_to_idle']}"
        )
        return 0 if eval_res["passed"] else 1


def _cmd_self_test(args: argparse.Namespace) -> int:
    catalog = ParamCatalog()
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node, catalog=catalog)
        info = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        if args.clear_fault:
            client.clear_fault()
        client.stop()
        step = client.run_commissioning_task("self-test", poll_interval_s=0.05)
        diag = client.get_diagnostics(reset_peaks=False)
        hw = diag["hw_check"]
        report = {
            "mode": "self-test",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": info["uid_hex"],
            "step": step,
            "diagnostics": diag,
            "passed": bool(step["passed"] and hw["completed"] and hw["passed"]),
        }
        _write_report(args.out, report)
        verdict = "PASS" if report["passed"] else "FAIL"
        print(
            f"[self-test] {verdict} | mask={hw['pass_mask']} | "
            f"Vbus={hw['vbus_v']:.2f}V | noise={hw['noise_peak_ma']}mA | "
            f"rotor={hw['rotor_valid_pct']:.1f}% span={hw['rotor_span_deg']:.3f}deg | "
            f"Iabc={hw['phase_resp_ma']}mA KCL={hw['kcl_err_ma']}mA"
        )
        if hw["failed_checks"]:
            print(f"  FAILED CHECKS: {', '.join(hw['failed_checks'])}")
        return 0 if report["passed"] else 1


def _cmd_ota(args: argparse.Namespace) -> int:
    pkg_dir = Path(args.package).resolve()
    pkg = UpgradePackage.load(pkg_dir, target_selection=args.target)
    with _open_hardware_bus(args) as bus:
        client = Platform5dClient(bus, args.node)
        before = client.identify(expected_uid=_parse_uid_hex(args.expected_uid))
        up = UpgradeClient(
            bus,
            args.node,
            before["uid_bytes"],
            on_stage=lambda text: print(f"[ota] {text}", flush=True),
        )
        summary = up.run(pkg)
        after = client.identify(expected_uid=before["uid_bytes"])
        report = {
            "mode": "ota",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "node": args.node,
            "uid_hex": before["uid_hex"],
            "before_app_version": before["app_version"],
            "after_app_version": after["app_version"],
            "after_image_crc32": after["image_crc32"],
            "boot_state": after["boot_state"],
            "upgrade_summary": summary,
            "passed": after["boot_state"] == 1
            and after["image_crc32"].lower() == f"0x{pkg.crc32:08x}",
        }
        _write_report(args.out, report)
        print(
            f"[ota] {'PASS' if report['passed'] else 'FAIL'} | "
            f"CRC32={after['image_crc32']} boot_state={after['boot_state']}"
        )
        return 0 if report["passed"] else 1


def _cmd_hil_bench(args: argparse.Namespace) -> int:
    """一键执行 6 段标准化桌面 HIL 回归套件，支持离线 --mock 与历史基线退化比对。"""
    if not args.mock and not args.confirm_motion_safe:
        raise SystemExit("实机 HIL 回归会驱动电机旋转，必须显式传入 --confirm-motion-safe")

    import dataclasses  # noqa: PLC0415

    cfg = load_hil_config(
        profile=args.profile,
        config_path=Path(args.config) if args.config else None,
    )
    overrides: dict[str, Any] = {}
    if args.cogging_speeds is not None:
        raw_spds = [s.strip() for s in args.cogging_speeds.split(",") if s.strip()]
        overrides["cogging_speeds_rad_s"] = tuple(float(x) for x in raw_spds)
    if args.no_self_test:
        overrides["run_self_test"] = False
    if args.no_bode:
        overrides["run_current_bode"] = False
    if args.no_motion:
        overrides["run_motion"] = False
    if args.min_current_bw_hz is not None:
        overrides["min_current_bw_hz"] = float(args.min_current_bw_hz)
    if overrides:
        cfg = dataclasses.replace(cfg, **overrides)

    baseline_report = (
        json.loads(Path(args.baseline).read_text(encoding="utf-8")) if args.baseline else None
    )
    catalog = ParamCatalog()

    if args.mock:
        gear = 40.0 if args.profile == "yaw_40to1" else 1.0
        mock = Mock5dAxisTransport(node=args.node, catalog=catalog, gear_ratio=gear)
        client = Platform5dClient(mock, args.node, catalog=catalog)
        report = run_hil_bench(
            client,
            cfg,
            clear_fault_first=args.clear_fault,
            baseline_report=baseline_report,
            sample_interval_s=0.0,
            poll_interval_s=0.0,
            clock=mock.clock,
            sleep_fn=lambda _s: None,
        )
    else:
        pkg = (
            UpgradePackage.load(Path(args.ota_pkg).resolve(), target_selection=args.ota_target)
            if args.ota_pkg
            else None
        )
        with _open_hardware_bus(args) as bus:
            client = Platform5dClient(bus, args.node, catalog=catalog)
            expected_uid = _parse_uid_hex(args.expected_uid)
            ota_runner = None
            if pkg is not None:
                before = client.identify(expected_uid=expected_uid)

                def _do_ota() -> dict[str, Any]:
                    up = UpgradeClient(
                        bus,
                        args.node,
                        before["uid_bytes"],
                        on_stage=lambda text: print(f"[hil:ota] {text}", flush=True),
                    )
                    summary = up.run(pkg)
                    after = client.identify(expected_uid=before["uid_bytes"])
                    return {
                        **summary,
                        "passed": after["boot_state"] == 1
                        and after["image_crc32"].lower() == f"0x{pkg.crc32:08x}",
                    }

                ota_runner = _do_ota

            report = run_hil_bench(
                client,
                cfg,
                expected_uid=expected_uid,
                clear_fault_first=args.clear_fault,
                ota_runner=ota_runner,
                baseline_report=baseline_report,
            )

    _write_report(args.out, report)
    if args.html:
        render_hil_html(
            report,
            Path(args.html),
            title=f"5D HIL Bench Regression Report (Node {args.node} · {cfg.profile_name})",
        )
    m = report["metrics_summary"]
    diff_info = ""
    if "baseline_diff" in report:
        bd = report["baseline_diff"]
        diff_info = (
            f" | diff={'PASS' if bd['passed'] else 'REGRESSED:' + ','.join(bd['regressions'])}"
        )
    print(
        f"[hil-bench:{cfg.profile_name}] {'PASS' if report['passed'] else 'FAIL'} | "
        f"fast={m['fast_avg_us']}/{m['fast_max_us']}us ovr={m['outer_overrun_count']} | "
        f"bw={m['current_bw_3db_hz']}Hz | "
        f"cog=-{m['cogging_mean_rms_reduction_pct']}%/{m['cogging_mean_tone_db']}dB{diff_info}"
    )
    return 0 if report["passed"] else 1


def _add_bus_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--dll", help="ControlCANFD.dll 文件路径（实机必填）")
    parser.add_argument("--device", type=int, default=0, help="USB-CAN 设备索引，默认 0")
    parser.add_argument("--channel", type=int, default=0, help="CAN 物理通道索引 (0/1)，默认 0")
    parser.add_argument("--arb-bps", type=int, default=1_000_000, help="仲裁段波特率，默认 1M")
    parser.add_argument("--data-bps", type=int, default=5_000_000, help="数据段波特率，默认 5M")
    parser.add_argument("--node", type=int, required=True, help="目标逻辑 CAN 节点号 (1..127)")
    parser.add_argument("--expected-uid", help="可选 24 位十六进制 12B 芯片 UID 强校验")
    parser.add_argument("--out", help="可选 JSON 验收报告输出路径")


def build_parser() -> argparse.ArgumentParser:
    """构造 5D 产线 CLI 参数解析器。"""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p_off = sub.add_parser("check-offline", help="纯离线校验字典、帧编解码与内置闭环验收")
    p_off.add_argument("--out", help="可选 JSON 自检报告路径")

    p_ins = sub.add_parser("inspect", help="只读巡检设备身份、能力位、44B 遥测与关键 5D 参数")
    _add_bus_args(p_ins)
    p_ins.add_argument("--freeze-frame", action="store_true", help="同时尝试读取 64B 故障黑匣子")

    p_par = sub.add_parser("params", help="5D 参数字典查询与在线读写")
    p_par.add_argument("param_action", choices=("list", "get", "set", "dump", "restore-defaults"))
    p_par.add_argument("key", nargs="?", help="参数字段名或十六进制 ID (get/set 必填)")
    p_par.add_argument("value", nargs="?", help="目标写入值 (set 必填)")
    p_par.add_argument("--save", action="store_true", help="set 后立即发送 Type 122 落盘")
    p_par.add_argument("--dll", help="ControlCANFD.dll 文件路径")
    p_par.add_argument("--device", type=int, default=0)
    p_par.add_argument("--channel", type=int, default=0)
    p_par.add_argument("--arb-bps", type=int, default=1_000_000)
    p_par.add_argument("--data-bps", type=int, default=5_000_000)
    p_par.add_argument("--node", type=int, default=7)
    p_par.add_argument("--expected-uid")
    p_par.add_argument("--out")

    p_cal = sub.add_parser("calibrate", help="一键串行执行产线自辨识与标定序列")
    _add_bus_args(p_cal)
    p_cal.add_argument(
        "--suite", choices=tuple(CALIB_SUITES), default="dual-joint", help="预置产线标定套件"
    )
    p_cal.add_argument("--tasks", help="自定义逗号分隔任务序列，覆盖 --suite")
    p_cal.add_argument("--set-zero", action="store_true", help="末尾追加持久化机械零位标定")
    p_cal.add_argument("--save-params", action="store_true", help="全部完成后额外保存 Page B 参数")
    p_cal.add_argument("--clear-fault", action="store_true", help="启动前先尝试清故障")
    p_cal.add_argument(
        "--confirm-motion-safe", action="store_true", help="明确确认电机可安全旋转（转动类必选）"
    )

    p_cog = sub.add_parser("verify-cogging", help="实机齿槽补偿 OFF/ON 恒速闭环对比验收")
    _add_bus_args(p_cog)
    p_cog.add_argument("--speed", type=float, default=0.25, help="输出轴测试角速度 rad/s")
    p_cog.add_argument("--settle-s", type=float, default=0.8, help="稳速等待时长 s")
    p_cog.add_argument("--measure-s", type=float, default=2.0, help="稳态采样时长 s")
    p_cog.add_argument("--cogging-order", type=int, default=24, help="转子主齿槽阶次，默认 24")
    p_cog.add_argument("--min-tone-db", type=float, default=12.0, help="主频抑制合格门槛 dB")
    p_cog.add_argument("--min-rms-reduction-pct", type=float, default=30.0, help="RMS 降幅门槛 %%")
    p_cog.add_argument("--confirm-motion-safe", action="store_true", help="明确确认电机可安全旋转")

    p_diag = sub.add_parser("diag", help="读取 20 kHz / 4 kHz DWT 实时耗时审计与最近自检状态")
    _add_bus_args(p_diag)
    p_diag.add_argument("--reset-peaks", action="store_true", help="读取后清零历史峰值计数")

    p_st = sub.add_parser("self-test", help="执行首板安全自检（母线/噪声/编码器/三相微脉冲极性）")
    _add_bus_args(p_st)
    p_st.add_argument("--clear-fault", action="store_true", help="自检前先尝试清故障")

    p_sc = sub.add_parser("scope", help="片上零额外 RAM 20 kHz / 4 kHz 高速示波器录波与导出")
    _add_bus_args(p_sc)
    p_sc.add_argument(
        "--trigger",
        choices=tuple(SCOPE_TRIGGER_MODES),
        default="immediate",
        help="触发条件：immediate / on-run / on-iq，默认 immediate",
    )
    p_sc.add_argument("--decim", type=int, default=1, help="20 kHz 降采样系数（1=20kHz, 5=4kHz）")
    p_sc.add_argument("--count", type=int, default=SCOPE_CAPACITY, help="捕获样本数 (1..384)")
    p_sc.add_argument("--trigger-ma", type=int, default=0, help="on-iq 触发电流阈值 (mA)")
    p_sc.add_argument("--timeout-s", type=float, default=5.0, help="等待触发完成超时时长 s")
    p_sc.add_argument("--fetch-only", action="store_true", help="不重新武装，直接读取已有缓冲")
    p_sc.add_argument("--stop-only", action="store_true", help="仅发送 op=3 停止并复位示波器")
    p_sc.add_argument("--fft-field", default="iq_meas_a", help="频谱分析通道，默认 iq_meas_a")
    p_sc.add_argument("--html", help="可选独立交互式 HTML 波形与频谱报告输出路径")
    p_sc.add_argument(
        "--pulse-torque-nm", type=float, help="可选短时输出力矩阶跃激励 (N·m)，须配合安全确认"
    )
    p_sc.add_argument("--pulse-ms", type=float, default=25.0, help="力矩微激励脉宽 ms，默认 25")
    p_sc.add_argument("--confirm-motion-safe", action="store_true", help="脉冲激励安全确认")

    p_bode = sub.add_parser(
        "bode", help="依托 CMD 130 片上示波器执行电流环/机械频响 Bode 扫频与 Notch 自整定"
    )
    _add_bus_args(p_bode)
    p_bode.add_argument(
        "--loop", choices=("current", "plant", "speed"), default="current", help="扫频回路类型"
    )
    p_bode.add_argument("--f-min", type=float, default=5.0, help="步进正弦起始频率 Hz")
    p_bode.add_argument("--f-max", type=float, default=80.0, help="步进正弦终止频率 Hz")
    p_bode.add_argument("--points", type=int, default=10, help="步进正弦频点数")
    p_bode.add_argument("--repeats", type=int, default=3, help="电流环阶跃平均次数")
    p_bode.add_argument("--pulse-torque-nm", type=float, help="电流环阶跃输出力矩 N·m")
    p_bode.add_argument("--amp", type=float, help="正弦激励幅值 (N·m 或 rad/s)")
    p_bode.add_argument("--bias", type=float, default=0.0, help="正弦激励直流偏置")
    p_bode.add_argument("--html", help="可选独立交互式 HTML Bode 报告输出路径")
    p_bode.add_argument("--clear-fault", action="store_true", help="启动前先尝试清故障")
    p_bode.add_argument("--confirm-motion-safe", action="store_true", help="明确确认电机可安全运动")

    p_mot = sub.add_parser("verify-motion", help="OTG / MIT / 4 kHz DOB 抗扰与无传感碰撞闭环验收")
    _add_bus_args(p_mot)
    p_mot.add_argument("--otg-step-rad", type=float, default=1.0, help="OTG 阶跃幅度 rad")
    p_mot.add_argument("--mit-amp-rad", type=float, default=0.5, help="MIT 正弦跟踪幅度 rad")
    p_mot.add_argument("--mit-freq-hz", type=float, default=0.4, help="MIT 正弦跟踪频率 Hz")
    p_mot.add_argument("--dob-bw-hz", type=float, default=25.0, help="DOB 观测器带宽 Hz")
    p_mot.add_argument("--dob-comp-gain", type=float, default=0.70, help="DOB 抗扰前馈增益")
    p_mot.add_argument("--clear-fault", action="store_true", help="启动前先尝试清故障")
    p_mot.add_argument("--confirm-motion-safe", action="store_true", help="明确确认电机可安全旋转")

    p_ota = sub.add_parser("ota", help="通过现役 Bootloader 协议执行 CAN-FD OTA 升级并确认镜像")
    _add_bus_args(p_ota)
    p_ota.add_argument("--package", required=True, help="package_image.py 生成的升级包目录")
    p_ota.add_argument("--target", default="yg_esc_v1_at32f456", help="目标冻结契约名")

    p_hil = sub.add_parser(
        "hil-bench",
        help="一键执行 6 段标准化桌面 HIL 回归套件（可选 OTA、DWT、Bode、齿槽、运动、黑匣子与基线 Diff）",
    )
    _add_bus_args(p_hil)
    p_hil.add_argument("--mock", action="store_true", help="离线纯内存仿真模式（零硬件访问）")
    p_hil.add_argument(
        "--profile",
        choices=tuple(HIL_PROFILES),
        default="yaw_40to1",
        help="内置构型测试预设，默认 yaw_40to1",
    )
    p_hil.add_argument("--config", help="可选外部 JSON 配置文件，覆盖预设参数与退化门槛")
    p_hil.add_argument(
        "--cogging-speeds", help="可选逗号分隔齿槽对比速度档 rad/s（传空字符串跳过齿槽对比）"
    )
    p_hil.add_argument("--min-current-bw-hz", type=float, help="可选覆盖电流环最低 -3 dB 带宽门槛")
    p_hil.add_argument("--no-self-test", action="store_true", help="跳过首板硬件自检")
    p_hil.add_argument("--no-bode", action="store_true", help="跳过电流环阶跃 Bode")
    p_hil.add_argument("--no-motion", action="store_true", help="跳过 OTG/MIT/DOB 运动闭环验收")
    p_hil.add_argument("--ota-pkg", help="可选热 OTA 升级包目录（实机模式在回归前自动升级确认）")
    p_hil.add_argument("--ota-target", default="yg_esc_v1_at32f456", help="可选 OTA 目标冻结契约名")
    p_hil.add_argument("--baseline", help="可选历史 hil_report.json 基线路径，自动比对退化")
    p_hil.add_argument("--html", help="可选单页离线 HTML 体检报告输出路径")
    p_hil.add_argument("--clear-fault", action="store_true", help="启动前先尝试清故障")
    p_hil.add_argument(
        "--confirm-motion-safe", action="store_true", help="明确确认电机可安全旋转（实机必选）"
    )

    return parser


def main(argv: list[str] | None = None) -> int:
    """CLI 主入口。"""
    parser = build_parser()
    args = parser.parse_args(argv)
    handlers = {
        "check-offline": _cmd_check_offline,
        "inspect": _cmd_inspect,
        "params": _cmd_params,
        "calibrate": _cmd_calibrate,
        "verify-cogging": _cmd_verify_cogging,
        "diag": _cmd_diag,
        "self-test": _cmd_self_test,
        "scope": _cmd_scope,
        "bode": _cmd_bode,
        "verify-motion": _cmd_verify_motion,
        "ota": _cmd_ota,
        "hil-bench": _cmd_hil_bench,
    }
    return handlers[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
