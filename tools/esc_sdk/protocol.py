"""5D 通用电机驱动平台协议常量、状态快照与二进制反馈/诊断解码器。"""

from __future__ import annotations

import dataclasses
import struct
from typing import Any

MSG_GET_INFO = 1
MSG_GET_CAPS = 2
MSG_GET_STATUS = 3
MSG_ENABLE = 101
MSG_CLEAR_FAULT = 107
MSG_GET_STATE = 108
MSG_STOP = 110
MSG_CONTROL = 116
MSG_START = 117
MSG_RENEW_MOTION = 118
MSG_READ_PARAM = 120
MSG_WRITE_PARAM = 121
MSG_SAVE_PARAM = 122
MSG_READ_SAVED_PARAM = 123
MSG_MOTION_FEEDBACK = 124
MSG_RESTORE_DEFAULTS = 125
MSG_OUTPUT_FEEDBACK = 126
MSG_FREEZE_FRAME = 128
MSG_DIAGNOSTICS = 129
MSG_SCOPE = 130
MSG_CALIBRATION = 160
MSG_JOB_STATUS = 161
MSG_JOB_CANCEL = 162
V5_STATE_SELECTOR = b"\x80"

SCOPE_CAPACITY = 384
SCOPE_STATE_NAMES: dict[int, str] = {
    0: "IDLE",
    1: "ARMED",
    2: "CAPTURING",
    3: "READY",
}
SCOPE_TRIGGER_MODES: dict[str, int] = {
    "immediate": 0,
    "on-run": 1,
    "on-iq": 2,
    "on-fault": 3,
}

RESULT_NAMES: dict[int, str] = {
    0: "OK",
    1: "ACCEPTED",
    2: "UNSUPPORTED",
    3: "BAD_LENGTH",
    4: "BAD_FIELD",
    5: "DENIED",
    6: "BUSY",
    7: "FORBIDDEN",
    8: "FAILED",
    11: "OUT_OF_RANGE",
    17: "FAULT",
}

STATE_NAMES: dict[int, str] = {
    3: "INIT",
    4: "CALIBRATE",
    5: "IDLE",
    6: "RUN",
    8: "FAULT",
}

MODE_NAMES: dict[int, str] = {
    0: "NONE",
    1: "TORQUE",
    2: "SPEED",
    3: "POSITION_OTG",
    4: "MIT",
}


TASK_SPECS: dict[str, tuple[int, bool, float, str]] = {
    "id-rl": (1, False, 15.0, "电阻/电感离线辨识 (Rs/Ld/Lq)"),
    "id-flux": (2, True, 25.0, "极对数与永磁磁链辨识"),
    "id-load": (3, True, 30.0, "负载等效惯量/阻尼/摩擦辨识"),
    "rotor-lut": (4, True, 45.0, "1024 点转子编码器线性化 LUT 标定"),
    "elec-zero": (5, True, 15.0, "d 轴对齐电角度零位标定"),
    "dual-output": (6, True, 60.0, "输出轴双编联合标定与 1024 点 LUT"),
    "set-zero": (7, False, 5.0, "置当前关节角为持久化机械零位"),
    "self-test": (8, False, 5.0, "首板安全自检（母线/噪声/编码器/三相微脉冲极性）"),
    "cogging": (9, True, 35.0, "正反双圈 512 点齿槽转矩前馈表标定"),
}

HW_CHECK_BITS: tuple[tuple[int, str], ...] = (
    (1 << 0, "VBUS_WINDOW"),
    (1 << 1, "CURRENT_NOISE"),
    (1 << 2, "ROTOR_VALID"),
    (1 << 3, "ROTOR_STABLE"),
    (1 << 4, "PHASE_A_PULSE"),
    (1 << 5, "PHASE_B_PULSE"),
    (1 << 6, "PHASE_C_PULSE"),
    (1 << 7, "KCL_BALANCE"),
)

CALIB_SUITES: dict[str, tuple[str, ...]] = {
    "quick-angle": ("elec-zero", "rotor-lut"),
    "dual-joint": ("id-rl", "elec-zero", "rotor-lut", "dual-output", "cogging"),
    "direct-drive": ("id-rl", "id-flux", "elec-zero", "rotor-lut", "cogging", "id-load"),
    "cogging-only": ("cogging",),
    "full": ("id-rl", "id-flux", "elec-zero", "rotor-lut", "dual-output", "cogging", "id-load"),
}

INSPECT_PARAM_NAMES: tuple[str, ...] = (
    "can_node_id",
    "motor_preset_id",
    "motor_pole_pairs",
    "motor_rs_ohm",
    "motor_ld_h",
    "motor_lq_h",
    "motor_flux_wb",
    "cogging_comp_gain",
    "sensor_fusion_mode",
    "joint_zero_offset_rad",
    "current_bandwidth_hz",
    "current_limit_a",
    "load_trans_ratio",
    "load_inertia_eq",
    "load_viscous_damping",
    "load_coulomb_friction",
)

FREEZE_FRAME_MAGIC = 0x46463031  # "FF01"
FREEZE_FRAME_STRUCT = struct.Struct("<4I3H9h4H2fhHI")


def format_version(raw: int) -> str:
    """将大端/压缩版本 u32 (major<<16 | minor<<8 | patch) 转为文本。"""
    return f"{(raw >> 16) & 0xFFFF}.{(raw >> 8) & 0xFF}.{raw & 0xFF}"


def decode_health_flags(flags: int) -> list[str]:
    """将 sensor_health 8-bit 位图展开为可读标签。"""
    mapping = (
        (1 << 0, "ROTOR_ONLINE"),
        (1 << 1, "OUTPUT_ONLINE"),
        (1 << 2, "MULTITURN_READY"),
        (1 << 3, "ZERO_SET"),
        (1 << 4, "FALLBACK_ACTIVE"),
        (1 << 5, "DUAL_MISMATCH"),
    )
    return [label for bit, label in mapping if flags & bit]


@dataclasses.dataclass
class AxisStateSnapshot:
    """Type 108 / Type 116 返回的 44 B 5D 状态遥测快照。"""

    result_code: int
    sequence: int
    fault_bits: int
    valid_bits: int
    joint_pos_rad: float | None
    joint_vel_rad_s: float | None
    vbus_v: float | None
    iq_a: float | None
    motor_temp_c: float | None
    torque_est_nm: float | None
    dist_effort_est: float | None
    node: int
    state: int
    mode: int
    sensor_health: int

    def to_dict(self) -> dict[str, Any]:
        """导出可序列化字典供 JSON 报告落盘。"""
        return {
            "result_code": self.result_code,
            "result_name": RESULT_NAMES.get(self.result_code, f"ERR_{self.result_code}"),
            "fault_bits": f"0x{self.fault_bits:08X}",
            "valid_bits": f"0x{self.valid_bits:04X}",
            "joint_pos_rad": self.joint_pos_rad,
            "joint_vel_rad_s": self.joint_vel_rad_s,
            "vbus_v": self.vbus_v,
            "iq_a": self.iq_a,
            "motor_temp_c": self.motor_temp_c,
            "torque_est_nm": self.torque_est_nm,
            "dist_effort_est": self.dist_effort_est,
            "node": self.node,
            "state": self.state,
            "state_name": STATE_NAMES.get(self.state, f"STATE_{self.state}"),
            "mode": self.mode,
            "mode_name": MODE_NAMES.get(self.mode, f"MODE_{self.mode}"),
            "sensor_health": f"0x{self.sensor_health:02X}",
            "sensor_health_flags": decode_health_flags(self.sensor_health),
        }


def decode_feedback_45b(payload: bytes) -> dict[str, Any]:
    """解码现役 5 号机标准 45 字节状态/124 运动反馈载荷。"""
    if len(payload) != 45:
        raise ValueError(f"期望 45 字节现役反馈载荷，实收 {len(payload)} 字节")
    code, corr_seq, faults = struct.unpack_from("<HHI", payload, 0)
    ref_pos, pos_mrad, ref_vel, vel_mrads = struct.unpack_from("<4i", payload, 8)
    valid = struct.unpack_from("<H", payload, 24)[0]
    vbus_cv, ibus_ma, iq_ref_ma, iq_ma, mcu_tc, mot_tc, vq_mv, vd_mv = struct.unpack_from(
        "<8h", payload, 26
    )
    node, state, mode = struct.unpack_from("<3B", payload, 42)

    def opt(bit: int, raw: int, scale: float) -> float | None:
        return round(raw * scale, 6) if (valid & (1 << bit)) else None

    return {
        "result_code": code,
        "result_name": RESULT_NAMES.get(code, f"ERR_{code}"),
        "correlated_seq": corr_seq,
        "fault_bits": faults,
        "valid_bits": valid,
        "ref_pos_rad": opt(0, ref_pos, 1e-3),
        "actual_pos_rad": opt(1, pos_mrad, 1e-3),
        "ref_vel_rad_s": opt(2, ref_vel, 1e-3),
        "actual_vel_rad_s": opt(3, vel_mrads, 1e-3),
        "vbus_v": opt(4, vbus_cv, 1e-2),
        "ibus_a": opt(5, ibus_ma, 1e-3),
        "iq_ref_a": opt(6, iq_ref_ma, 1e-3),
        "iq_a": opt(7, iq_ma, 1e-3),
        "mcu_temp_c": opt(8, mcu_tc, 1e-2),
        "motor_temp_c": opt(9, mot_tc, 1e-2),
        "vq_v": opt(10, vq_mv, 1e-3),
        "vd_v": opt(11, vd_mv, 1e-3),
        "node": node,
        "state": state,
        "state_name": STATE_NAMES.get(state, f"STATE_{state}"),
        "mode": mode,
        "mode_name": MODE_NAMES.get(mode, f"MODE_{mode}"),
    }


def decode_feedback_44b(payload: bytes) -> AxisStateSnapshot:
    """解码 proto_yg_ext.c 的 44 字节扩展反馈（并自动兼容现役 45 字节反馈）。"""
    if len(payload) == 45:
        fb = decode_feedback_45b(payload)
        return AxisStateSnapshot(
            result_code=int(fb["result_code"]),
            sequence=int(fb["correlated_seq"]),
            fault_bits=int(fb["fault_bits"]),
            valid_bits=int(fb["valid_bits"]),
            joint_pos_rad=fb["actual_pos_rad"],
            joint_vel_rad_s=fb["actual_vel_rad_s"],
            vbus_v=fb["vbus_v"],
            iq_a=fb["iq_a"],
            motor_temp_c=fb["motor_temp_c"],
            torque_est_nm=None,
            dist_effort_est=None,
            node=int(fb["node"]),
            state=int(fb["state"]),
            mode=int(fb["mode"]),
            sensor_health=0,
        )
    if len(payload) != 44:
        raise ValueError(f"期望 44 或 45 字节反馈载荷，实收 {len(payload)} 字节")
    code, seq, faults = struct.unpack_from("<HHI", payload, 0)
    _, pos_mrad, _, vel_mrads = struct.unpack_from("<4i", payload, 8)
    valid = struct.unpack_from("<H", payload, 24)[0]
    vbus_10mv, _, _, iq_ma, temp_10mc, trq_mnm, dist_mnm = struct.unpack_from("<7h", payload, 26)
    node, state, mode, health = struct.unpack_from("<4B", payload, 40)

    def opt(bit: int, raw: int, scale: float) -> float | None:
        return round(raw * scale, 6) if (valid & (1 << bit)) else None

    return AxisStateSnapshot(
        result_code=code,
        sequence=seq,
        fault_bits=faults,
        valid_bits=valid,
        joint_pos_rad=opt(1, pos_mrad, 1e-3),
        joint_vel_rad_s=opt(3, vel_mrads, 1e-3),
        vbus_v=opt(4, vbus_10mv, 1e-2),
        iq_a=opt(7, iq_ma, 1e-3),
        motor_temp_c=opt(9, temp_10mc, 1e-2),
        torque_est_nm=opt(10, trq_mnm, 1e-3),
        dist_effort_est=opt(11, dist_mnm, 1e-3),
        node=node,
        state=state,
        mode=mode,
        sensor_health=health,
    )


def decode_diagnostics_44b(payload: bytes) -> dict[str, Any]:
    """解码 Type 129 返回的 44 字节 DWT 耗时审计与首板安全自检报告。"""
    if len(payload) != 44:
        raise ValueError(f"期望 44 字节诊断载荷，实收 {len(payload)} 字节")
    (
        code,
        cpu_mhz,
        fast_last,
        fast_avg,
        fast_max,
        outer_last,
        outer_avg,
        outer_max,
        fast_ticks,
        outer_overrun,
        pass_mask,
        rotor_valid_pm,
        rotor_span_q15,
        vbus_10mv,
        noise_peak_ma,
        ia_ma,
        ib_ma,
        ic_ma,
        kcl_err_ma,
        completed,
        passed,
        fast_sensor_cycles,
    ) = struct.unpack("<8HI6H3hHBBH", payload)
    if code != 0:
        raise RuntimeError(f"读取诊断失败: {RESULT_NAMES.get(code, code)}")
    mhz = float(cpu_mhz) if cpu_mhz > 0 else 1.0
    fast_last_us = fast_last / mhz
    fast_avg_us = fast_avg / mhz
    fast_max_us = fast_max / mhz
    fast_sensor_us = fast_sensor_cycles / mhz
    fast_ctrl_us = max(0.0, fast_last_us - fast_sensor_us)
    outer_avg_us = outer_avg / mhz
    outer_max_us = outer_max / mhz
    passed_checks = [name for bit, name in HW_CHECK_BITS if (pass_mask & bit) != 0]
    failed_checks = [name for bit, name in HW_CHECK_BITS if (pass_mask & bit) == 0]
    return {
        "dwt": {
            "cpu_mhz": cpu_mhz,
            "fast_tick_count": fast_ticks,
            "fast_last_cycles": fast_last,
            "fast_avg_cycles": fast_avg,
            "fast_max_cycles": fast_max,
            "fast_sensor_cycles": fast_sensor_cycles,
            "fast_last_us": round(fast_last_us, 3),
            "fast_sensor_us": round(fast_sensor_us, 3),
            "fast_ctrl_us": round(fast_ctrl_us, 3),
            "fast_avg_us": round(fast_avg_us, 3),
            "fast_max_us": round(fast_max_us, 3),
            "fast_avg_pct": round(fast_avg_us / 50.0 * 100.0, 2),
            "fast_max_pct": round(fast_max_us / 50.0 * 100.0, 2),
            "outer_last_cycles": outer_last,
            "outer_avg_cycles": outer_avg,
            "outer_max_cycles": outer_max,
            "outer_avg_us": round(outer_avg_us, 3),
            "outer_max_us": round(outer_max_us, 3),
            "outer_avg_pct": round(outer_avg_us / 250.0 * 100.0, 2),
            "outer_max_pct": round(outer_max_us / 250.0 * 100.0, 2),
            "outer_overrun_count": outer_overrun,
        },
        "hw_check": {
            "completed": bool(completed),
            "passed": bool(passed),
            "pass_mask": f"0x{pass_mask:04X}",
            "passed_checks": passed_checks,
            "failed_checks": failed_checks if completed else [],
            "vbus_v": round(vbus_10mv * 0.01, 2),
            "noise_peak_ma": noise_peak_ma,
            "rotor_valid_pct": round(rotor_valid_pm * 0.1, 1),
            "rotor_span_q15": rotor_span_q15,
            "rotor_span_deg": round(rotor_span_q15 * 360.0 / 65536.0, 4),
            "phase_resp_ma": [ia_ma, ib_ma, ic_ma],
            "kcl_err_ma": kcl_err_ma,
        },
    }


def decode_freeze_frame(raw: bytes) -> dict[str, Any]:
    """解码 Type 128 返回的精确 64 字节故障首因黑匣子帧。"""
    if len(raw) != 64:
        raise ValueError(f"期望 64 字节冻结帧，实收 {len(raw)} 字节")
    fields = FREEZE_FRAME_STRUCT.unpack(raw)
    magic = fields[0]
    if magic != FREEZE_FRAME_MAGIC:
        raise ValueError(f"冻结帧魔数不匹配: 0x{magic:08X}")
    state_and_mode = fields[4]
    return {
        "magic": f"0x{magic:08X}",
        "fault_mask": f"0x{fields[1]:08X}",
        "first_fault_bit": f"0x{fields[2]:08X}",
        "timestamp_ms": fields[3],
        "state": (state_and_mode >> 8) & 0xFF,
        "mode": state_and_mode & 0xFF,
        "elec_angle_deg": round(fields[5] * (360.0 / 65536.0), 3),
        "vbus_v": round(fields[6] * 0.01, 2),
        "ia_a": round(fields[7] * 0.01, 2),
        "ib_a": round(fields[8] * 0.01, 2),
        "ic_a": round(fields[9] * 0.01, 2),
        "id_a": round(fields[10] * 0.01, 2),
        "iq_a": round(fields[11] * 0.01, 2),
        "vd_v": round(fields[12] * 0.01, 2),
        "vq_v": round(fields[13] * 0.01, 2),
        "mosfet_temp_c": round(fields[14] * 0.1, 1),
        "motor_temp_c": round(fields[15] * 0.1, 1),
        "sensor_health": f"0x{fields[19]:04X}",
        "joint_pos_rad": round(fields[20], 6),
        "joint_vel_rad_s": round(fields[21], 6),
        "ibus_a": round(fields[22] * 0.01, 2),
        "hw_fault_detail": f"0x{fields[23]:04X}",
        "crc32": f"0x{fields[24]:08X}",
    }
