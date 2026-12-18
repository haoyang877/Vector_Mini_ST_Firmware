"""5D 通用电机驱动平台 OTG 位置、MIT 阻抗、DOB 碰撞与负载自辨识验收引擎。"""

from __future__ import annotations

import math
import time
from typing import Any, Callable

from .client import Platform5dClient
from .protocol import AxisStateSnapshot


def _motion_sample_loop(
    client: Platform5dClient,
    duration_s: float,
    send_fn: Callable[[float], tuple[dict[str, float], AxisStateSnapshot]],
    *,
    dt_s: float = 0.005,
    stop_on_fault: bool = False,
    clock: Callable[[], float] = time.monotonic,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    t0 = clock()
    while True:
        t = clock() - t0
        if t >= duration_s:
            break
        ref_info, snap = send_fn(t)
        row: dict[str, Any] = {
            "t": round(t, 4),
            "pos": snap.joint_pos_rad,
            "vel": snap.joint_vel_rad_s,
            "iq": snap.iq_a,
            "trq": snap.torque_est_nm,
            "dist": snap.dist_effort_est,
            "state": snap.state,
            "fault": snap.fault_bits,
        }
        row.update(ref_info)
        rows.append(row)
        if stop_on_fault and (snap.state == 8 or snap.fault_bits != 0):
            break
        if dt_s > 0.0:
            rem = dt_s - ((clock() - t0) - t)
            if rem > 0.0005:
                sleep_fn(rem)
    return rows


def compute_motion_profile(
    trans_ratio: float,
    inertia_eq: float,
    coulomb_friction: float,
    viscous_damping: float,
) -> dict[str, Any]:
    """按广义传动比与负载动力学自动适配减速关节与直驱电机的闭环验收参数。"""
    if trans_ratio >= 5.0:
        return {
            "profile_kind": "geared_joint",
            "otg_pos_kp": 8.0,
            "otg_pos_kd": 0.1,
            "otg_max_speed": 1.5,
            "otg_max_accel": 3.0,
            "otg_max_jerk": 15.0,
            "mit_sine_kp": 25.0,
            "mit_sine_kd": 1.0,
            "mit_stiff_kp": 45.0,
            "mit_stiff_kd": 1.5,
            "dob_step_rad": 0.40,
            "dob_mit_kp": 8.0,
            "dob_mit_kd": 0.6,
            "coll_safe_coulomb": max(0.20, coulomb_friction),
            "coll_safe_viscous": max(0.25, viscous_damping),
            "coll_safe_thr": 0.80,
            "coll_safe_vel": 0.50,
            "coll_trip_thr": 0.25,
            "coll_trip_vel": 0.60,
        }
    fc = max(0.020, coulomb_friction)
    j_scale = max(0.5, min(4.0, inertia_eq / 0.0005)) if inertia_eq > 1e-6 else 1.0
    dob_kp = round(max(0.35, min(4.0, fc / 0.06)), 3)
    dob_kd = round(max(0.03, min(0.30, 0.08 * dob_kp)), 3)
    return {
        "profile_kind": "direct_drive",
        "otg_pos_kp": 10.0,
        "otg_pos_kd": 0.3,
        "otg_max_speed": 4.0,
        "otg_max_accel": 12.0,
        "otg_max_jerk": 60.0,
        "mit_sine_kp": round(3.5 * j_scale, 2),
        "mit_sine_kd": round(0.08 * j_scale, 3),
        "mit_stiff_kp": round(6.0 * j_scale, 2),
        "mit_stiff_kd": round(0.12 * j_scale, 3),
        "dob_step_rad": 0.80,
        "dob_mit_kp": dob_kp,
        "dob_mit_kd": dob_kd,
        "coll_safe_coulomb": coulomb_friction,
        "coll_safe_viscous": viscous_damping,
        "coll_safe_thr": round(max(0.15, 4.0 * fc), 3),
        "coll_safe_vel": 4.0,
        "coll_trip_thr": round(max(0.015, 0.55 * fc), 4),
        "coll_trip_vel": 4.0,
    }


def run_motion_verification(
    client: Platform5dClient,
    *,
    otg_step_rad: float = 1.0,
    mit_amp_rad: float = 0.5,
    mit_freq_hz: float = 0.4,
    dob_bw_hz: float = 25.0,
    dob_comp_gain: float = 0.70,
    dt_s: float = 0.005,
    clock: Callable[[], float] = time.monotonic,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """执行 OTG 位置伺服 + MIT 阻抗 + DOB 抗扰 + DOB 无传感碰撞/黑匣子/恢复全套闭环验收。"""
    restore_keys = (
        "cogging_comp_gain",
        "pos_kp",
        "pos_kd",
        "max_speed",
        "max_accel",
        "max_jerk",
        "load_viscous_damping",
        "load_coulomb_friction",
        "load_dob_bandwidth_hz",
        "load_dob_comp_gain",
        "load_collision_effort_thr",
        "load_collision_hold_ms",
    )
    saved_vals: dict[str, int | float] = {}
    for key in restore_keys:
        _, val = client.read_param(key)
        saved_vals[key] = val
    _, trans_ratio_raw = client.read_param("load_trans_ratio")
    _, inertia_eq_raw = client.read_param("load_inertia_eq")
    prof = compute_motion_profile(
        float(trans_ratio_raw),
        float(inertia_eq_raw),
        float(saved_vals["load_coulomb_friction"]),
        float(saved_vals["load_viscous_damping"]),
    )

    dwt_by_mode: dict[str, Any] = {}
    try:
        client.stop()
        st0 = client.get_state()
        if st0.fault_bits != 0:
            client.clear_fault()

        # 1. OTG 无冲击位置伺服阶跃闭环
        client.write_param("cogging_comp_gain", 1.0)
        client.write_param("pos_kp", prof["otg_pos_kp"])
        client.write_param("pos_kd", prof["otg_pos_kd"])
        client.write_param("max_speed", prof["otg_max_speed"])
        client.write_param("max_accel", prof["otg_max_accel"])
        client.write_param("max_jerk", prof["otg_max_jerk"])
        client.write_param("load_dob_comp_gain", 0.0)
        client.write_param("load_collision_effort_thr", 0.0)
        p0_otg = client.get_state().joint_pos_rad or 0.0
        client.get_diagnostics(reset_peaks=True)
        rows_otg = _motion_sample_loop(
            client,
            3.4,
            lambda t: (
                {"pref": round(p0_otg + (otg_step_rad if t < 1.7 else 0.0), 4)},
                client.send_control(3, p0_otg + (otg_step_rad if t < 1.7 else 0.0)),
            ),
            dt_s=dt_s,
            clock=clock,
            sleep_fn=sleep_fn,
        )
        # 在保持 RUN 态期间立即抓取在线 DWT，避免停机后 EWMA 衰减至 IDLE
        dwt_otg = client.get_diagnostics(reset_peaks=False)["dwt"]
        client.stop()
        dwt_by_mode["POSITION_OTG"] = dwt_otg
        seg1 = [r for r in rows_otg if r["t"] < 1.7 and r["pos"] is not None]
        seg1_tail = [r for r in seg1 if r["t"] >= 1.4] or seg1[-5:]
        seg2_tail = [r for r in rows_otg if r["t"] >= 3.1 and r["pos"] is not None] or rows_otg[-5:]
        overshoot_rad = max(0.0, max(float(r["pos"]) for r in seg1) - (p0_otg + otg_step_rad))
        overshoot_pct = (overshoot_rad / max(abs(otg_step_rad), 1e-6)) * 100.0
        ss_err_step = abs(
            sum(float(r["pos"]) for r in seg1_tail) / len(seg1_tail) - (p0_otg + otg_step_rad)
        )
        ss_err_ret = abs(sum(float(r["pos"]) for r in seg2_tail) / len(seg2_tail) - p0_otg)
        otg_passed = (
            overshoot_pct <= 5.0
            and ss_err_step <= 0.03
            and ss_err_ret <= 0.03
            and dwt_otg["outer_overrun_count"] == 0
            and not any(r["fault"] != 0 for r in rows_otg)
        )

        # 2. MIT 阻抗正弦跟踪 + 高刚度回位锁定
        p0_mit = client.get_state().joint_pos_rad or 0.0
        client.get_diagnostics(reset_peaks=True)

        def mit_fn(t: float) -> tuple[dict[str, float], AxisStateSnapshot]:
            if t < 2.5:
                w = 2.0 * math.pi * mit_freq_hz
                pref = p0_mit + mit_amp_rad * math.sin(w * t)
                vref = mit_amp_rad * w * math.cos(w * t)
                kp, kd = prof["mit_sine_kp"], prof["mit_sine_kd"]
            else:
                pref, vref = p0_mit, 0.0
                kp, kd = prof["mit_stiff_kp"], prof["mit_stiff_kd"]
            snap = client.send_control(4, pref, mit_vel=vref, mit_kp=kp, mit_kd=kd, mit_tff=0.0)
            return {"pref": round(pref, 4), "vref": round(vref, 4)}, snap

        rows_mit = _motion_sample_loop(
            client, 3.6, mit_fn, dt_s=dt_s, clock=clock, sleep_fn=sleep_fn
        )
        dwt_mit = client.get_diagnostics(reset_peaks=False)["dwt"]
        client.stop()
        dwt_by_mode["MIT_IMPEDANCE"] = dwt_mit
        sine_rows = [r for r in rows_mit if 0.25 <= r["t"] <= 2.45 and r["pos"] is not None]
        sine_rms_err = math.sqrt(
            sum((float(r["pos"]) - float(r["pref"])) ** 2 for r in sine_rows)
            / max(1, len(sine_rows))
        )
        stiff_tail = [r for r in rows_mit if r["t"] >= 3.25 and r["pos"] is not None] or rows_mit[
            -5:
        ]
        stiff_ss_err = abs(sum(float(r["pos"]) for r in stiff_tail) / len(stiff_tail) - p0_mit)
        mit_passed = (
            sine_rms_err <= 0.08
            and stiff_ss_err <= 0.05
            and dwt_mit["outer_overrun_count"] == 0
            and not any(r["fault"] != 0 for r in rows_mit)
        )

        # 3. 4 kHz DOB 抗扰前馈对比（清零摩擦前馈制造未知阻尼）
        client.write_param("load_coulomb_friction", 0.0)
        client.write_param("load_viscous_damping", 0.0)
        client.write_param("load_dob_bandwidth_hz", dob_bw_hz)
        dob_errs: dict[str, float] = {}
        dob_hats: dict[str, float] = {}
        for label, gain in (("off", 0.0), ("on", dob_comp_gain)):
            client.write_param("load_dob_comp_gain", gain)
            p_start = client.get_state().joint_pos_rad or 0.0
            target_d = p_start + prof["dob_step_rad"]
            rows_d = _motion_sample_loop(
                client,
                1.4,
                lambda _t, td=target_d: (
                    {"pref": round(td, 4)},
                    client.send_control(
                        4,
                        td,
                        mit_vel=0.0,
                        mit_kp=prof["dob_mit_kp"],
                        mit_kd=prof["dob_mit_kd"],
                        mit_tff=0.0,
                    ),
                ),
                dt_s=dt_s,
                clock=clock,
                sleep_fn=sleep_fn,
            )
            client.stop()
            tail = [r for r in rows_d if r["t"] >= 1.05 and r["pos"] is not None] or rows_d[-5:]
            dob_errs[label] = abs(target_d - sum(float(r["pos"]) for r in tail) / len(tail))
            dob_hats[label] = sum(float(r["dist"] or 0.0) for r in tail) / len(tail)
        dob_reduction_pct = (
            (dob_errs["off"] - dob_errs["on"]) / dob_errs["off"] * 100.0
            if dob_errs["off"] > 1e-6
            else 0.0
        )
        dob_rej_passed = dob_reduction_pct >= 40.0 and dob_errs["on"] < dob_errs["off"]

        # 4. 4 kHz DOB 无传感碰撞保护（防误触 + 触发急停 + 64B 黑匣子 + 清错恢复）
        client.write_param("load_coulomb_friction", prof["coll_safe_coulomb"])
        client.write_param("load_viscous_damping", prof["coll_safe_viscous"])
        client.write_param("load_dob_comp_gain", 0.0)
        client.write_param("load_collision_effort_thr", prof["coll_safe_thr"])
        client.write_param("load_collision_hold_ms", 25)
        rows_safe = _motion_sample_loop(
            client,
            0.9,
            lambda _t: (
                {"vref": prof["coll_safe_vel"]},
                client.send_control(2, prof["coll_safe_vel"]),
            ),
            dt_s=dt_s,
            stop_on_fault=True,
            clock=clock,
            sleep_fn=sleep_fn,
        )
        client.stop()
        no_false_trip = not any(r["fault"] != 0 or r["state"] == 8 for r in rows_safe)
        if not no_false_trip:
            client.write_param("load_collision_effort_thr", 0.0)
            client.clear_fault()

        client.write_param("load_coulomb_friction", 0.0)
        client.write_param("load_viscous_damping", 0.0)
        client.write_param("load_collision_effort_thr", prof["coll_trip_thr"])
        client.write_param("load_collision_hold_ms", 20)
        rows_trip = _motion_sample_loop(
            client,
            1.4,
            lambda _t: (
                {"vref": prof["coll_trip_vel"]},
                client.send_control(2, prof["coll_trip_vel"]),
            ),
            dt_s=dt_s,
            stop_on_fault=True,
            clock=clock,
            sleep_fn=sleep_fn,
        )
        trip_ms = round((rows_trip[-1]["t"] if rows_trip else 0.0) * 1000.0, 1)
        st_trip = client.get_state()
        freeze = client.read_freeze_frame()
        client.write_param("load_collision_effort_thr", 0.0)
        client.stop()
        client.clear_fault()
        st_rec = client.get_state()
        collision_passed = (
            no_false_trip
            and st_trip.state == 8
            and freeze is not None
            and freeze["first_fault_bit"] != "0x00000000"
            and st_rec.state == 5
            and st_rec.fault_bits == 0
        )

        return {
            "profile": prof,
            "otg": {
                "step_rad": otg_step_rad,
                "overshoot_pct": round(overshoot_pct, 2),
                "ss_err_step_rad": round(ss_err_step, 4),
                "ss_err_return_rad": round(ss_err_ret, 4),
                "passed": otg_passed,
            },
            "mit": {
                "sine_rms_err_rad": round(sine_rms_err, 4),
                "stiff_ss_err_rad": round(stiff_ss_err, 4),
                "passed": mit_passed,
            },
            "dob_rejection": {
                "ss_err_off_rad": round(dob_errs["off"], 4),
                "ss_err_on_rad": round(dob_errs["on"], 4),
                "dob_est_off_nm": round(dob_hats["off"], 4),
                "dob_est_on_nm": round(dob_hats["on"], 4),
                "error_reduction_pct": round(dob_reduction_pct, 1),
                "passed": dob_rej_passed,
            },
            "dob_collision": {
                "no_false_trip": no_false_trip,
                "tripped": st_trip.state == 8,
                "trip_time_ms": trip_ms,
                "freeze_frame_first_fault": freeze["first_fault_bit"] if freeze else None,
                "freeze_frame": freeze,
                "recovered_to_idle": st_rec.state == 5 and st_rec.fault_bits == 0,
                "passed": collision_passed,
            },
            "dwt_by_mode": dwt_by_mode,
            "passed": otg_passed and mit_passed and dob_rej_passed and collision_passed,
        }
    finally:
        try:
            client.stop()
        except Exception:
            pass
        try:
            if client.get_state().fault_bits != 0:
                client.clear_fault()
        except Exception:
            pass
        for key, orig_val in saved_vals.items():
            try:
                client.write_param(key, orig_val)
            except Exception:
                pass
