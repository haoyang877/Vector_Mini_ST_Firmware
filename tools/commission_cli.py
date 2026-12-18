"""5D 通用电机驱动平台产线一键标定、参数管理、OTA 升级与齿槽验收 CLI。

设计边界：
- 导入及离线自检（check-offline / params list）绝不触碰任何硬件；
- 实机命令显式要求提供 USB-CANFD 动态库路径（--dll）与节点号（--node）；
- 任何会令电机运动的命令（calibrate / verify-cogging / verify-motion / scope --pulse-torque-nm）必须显式传入 --confirm-motion-safe；
- 异常或中断时自动尝试取消标定、恢复临时参数并下发 Type 110 停机关波，绝不留轴在使能态。
"""

from __future__ import annotations

import argparse
import cmath
import dataclasses
import json
import math
import os
import struct
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable

ROOT = Path(__file__).resolve().parents[1]
for _rel in ("tools", "tools/ota"):
    _dir = str(ROOT / _rel)
    if _dir not in sys.path:
        sys.path.insert(0, _dir)

import gen_product  # noqa: E402
from controlcanfd import ControlCanFd  # noqa: E402
from upgrade_client import (  # noqa: E402
    CanTransport,
    UpgradeClient,
    UpgradePackage,
    crc8,
    crc16,
    decode_reply,
    encode_frames,
)

# ─────────────────────────── 协议常量与枚举映射 ───────────────────────────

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

PARAM_TYPE_CODE: dict[str, int] = {
    "PARAM_TYPE_U32": 0,
    "PARAM_TYPE_I32": 1,
    "PARAM_TYPE_F32": 2,
}

# 与 platform/commissioning/commissioning_port.h 中 CommissioningTaskId 严格一致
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
assert FREEZE_FRAME_STRUCT.size == 64


# ─────────────────────────── 参数字典与类型换算 ───────────────────────────


@dataclasses.dataclass(frozen=True)
class ParamEntry:
    """单一数据源 params.def 解析后的参数描述符。"""

    param_id: int
    field: str
    type_code: int
    permission: str
    unit: str
    description: str


class ParamCatalog:
    """从 platform/runtime/params.def 动态加载全部 5D 参数元数据。"""

    def __init__(self, def_path: Path | None = None) -> None:
        path = def_path or (ROOT / "platform/runtime/params.def")
        raw_entries = gen_product.parse_params_def(path)
        self.entries: list[ParamEntry] = []
        self.by_id: dict[int, ParamEntry] = {}
        self.by_name: dict[str, ParamEntry] = {}
        for item in raw_entries:
            entry = ParamEntry(
                param_id=int(item["id"]),
                field=str(item["field"]),
                type_code=PARAM_TYPE_CODE[str(item["param_type"])],
                permission=str(item["permission"]),
                unit=str(item["unit"]),
                description=str(item["description"]),
            )
            self.entries.append(entry)
            self.by_id[entry.param_id] = entry
            self.by_name[entry.field] = entry

    def resolve(self, key: str | int) -> ParamEntry:
        """支持十六进制/十进制 ID 或参数字段名查找。"""
        if isinstance(key, int):
            if key not in self.by_id:
                raise KeyError(f"未知参数 ID: 0x{key:04X}")
            return self.by_id[key]
        text = key.strip()
        if text in self.by_name:
            return self.by_name[text]
        try:
            pid = int(text, 0)
        except ValueError as exc:
            raise KeyError(f"未知参数名或 ID: {key}") from exc
        if pid not in self.by_id:
            raise KeyError(f"未知参数 ID: 0x{pid:04X}")
        return self.by_id[pid]


def encode_param_bits(type_code: int, value: float | int | str) -> int:
    """将 Python 数值按 5D 参数类型编码为 32-bit 原始位模式。"""
    if type_code == 0:
        iv = int(value, 0) if isinstance(value, str) else int(value)
        if not 0 <= iv <= 0xFFFFFFFF:
            raise ValueError(f"u32 参数越界: {iv}")
        return iv
    if type_code == 1:
        iv = int(value, 0) if isinstance(value, str) else int(value)
        if not -0x80000000 <= iv <= 0x7FFFFFFF:
            raise ValueError(f"i32 参数越界: {iv}")
        return struct.unpack("<I", struct.pack("<i", iv))[0]
    if type_code == 2:
        fv = float(value)
        if not math.isfinite(fv):
            raise ValueError(f"f32 参数必须为有限浮点数: {value}")
        return struct.unpack("<I", struct.pack("<f", fv))[0]
    raise ValueError(f"不支持的参数类型码: {type_code}")


def decode_param_bits(type_code: int, raw_bits: int) -> int | float:
    """将 32-bit 原始位模式按 5D 参数类型还原为 Python 数值。"""
    packed = struct.pack("<I", raw_bits & 0xFFFFFFFF)
    if type_code == 0:
        return struct.unpack("<I", packed)[0]
    if type_code == 1:
        return struct.unpack("<i", packed)[0]
    if type_code == 2:
        return struct.unpack("<f", packed)[0]
    raise ValueError(f"不支持的参数类型码: {type_code}")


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


# ─────────────────────────── 协议解码数据模型 ───────────────────────────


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


# ─────────────────────────── 5D CAN-FD 业务客户端 ───────────────────────────


class Platform5dClient:
    """面向 proto_yg_ext.c 的有界重试 5D CAN-FD 客户端，与底层传输完全解耦。"""

    def __init__(
        self,
        transport: CanTransport,
        node: int,
        *,
        catalog: ParamCatalog | None = None,
        retries: int = 3,
        default_timeout_s: float = 0.25,
    ) -> None:
        if not 1 <= node <= 127:
            raise ValueError(f"逻辑节点号须在 1..127 之间，实为 {node}")
        self.transport = transport
        self.node = node
        self.catalog = catalog or ParamCatalog()
        self.retries = max(1, retries)
        self.default_timeout_s = default_timeout_s
        self.sequence = 0

    def _next_seq(self) -> int:
        self.sequence = (self.sequence + 1) & 0xFFFF
        return self.sequence

    def request(
        self,
        msg_type: int,
        payload: bytes = b"",
        *,
        timeout_s: float | None = None,
        retries: int | None = None,
    ) -> bytes:
        """发送标准 0xA55A 请求并严格校验回复源节点、命令号、序号与双 CRC。"""
        seq = self._next_seq()
        frames = encode_frames(self.node, msg_type, payload, seq)
        if len(frames) != 1:
            raise ValueError(f"5D 应用命令仅支持单帧请求: Type {msg_type}")
        can_id, wire_data = frames[0]
        wait_s = self.default_timeout_s if timeout_s is None else timeout_s
        attempts = self.retries if retries is None else max(1, retries)

        for _ in range(attempts):
            self.transport.send(can_id, wire_data)
            deadline = time.monotonic() + wait_s
            while time.monotonic() < deadline:
                frame = self.transport.receive(max(0.0, deadline - time.monotonic()))
                if frame is None:
                    break
                try:
                    return decode_reply(frame[0], frame[1], self.node, msg_type, seq)
                except ValueError:
                    continue
        raise TimeoutError(f"节点 {self.node} Type {msg_type} 应答超时")

    def identify(self, expected_uid: bytes | None = None) -> dict[str, Any]:
        """读取 GET_INFO 三页（Page 0/1/2）并核对节点与可选 UID。"""
        pages = [
            self.request(MSG_GET_INFO, struct.pack("<IIHH", 0, page, page, 0)) for page in range(3)
        ]
        if any(len(p) != 32 for p in pages):
            raise ValueError("GET_INFO 页面长度非 32 字节")
        p0, p1, p2 = pages
        uid = p0[:12]
        if expected_uid is not None and uid != expected_uid:
            raise ValueError(f"设备 UID 不匹配: 实测 {uid.hex()} != 预期 {expected_uid.hex()}")
        if p1[21] != self.node:
            raise ValueError(f"回包节点号 {p1[21]} 与目标 {self.node} 不符")
        product_id, hw_rev, boot_api, app_ver, boot_ver, p0_crc = struct.unpack_from(
            "<IHHIII", p0, 12
        )
        sn_raw = p1[:16].rstrip(b"\x00").decode("ascii", errors="replace") if p1[20] else ""
        motor_type = struct.unpack_from("<I", p1, 16)[0]
        image_crc32, profile_magic = struct.unpack_from("<II", p1, 24)
        layout = struct.unpack("<8I", p2)
        return {
            "uid_hex": uid.hex(),
            "uid_bytes": uid,
            "product_id": f"0x{product_id:08X}",
            "hardware_revision": hw_rev,
            "boot_api": boot_api,
            "app_version": format_version(app_ver),
            "app_version_raw": app_ver,
            "boot_version": format_version(boot_ver),
            "sn_valid": bool(p1[20]),
            "sn": sn_raw,
            "motor_type": motor_type,
            "node": p1[21],
            "role": p1[22],
            "boot_state": p1[23],
            "image_crc32": f"0x{image_crc32:08X}",
            "page0_crc32": f"0x{p0_crc:08X}",
            "profile_magic": f"0x{profile_magic:08X}",
            "target_layout": {
                "mcu": f"0x{layout[0]:08X}",
                "layout": layout[1],
                "param_abi": f"0x{layout[2]:08X}",
                "schema": layout[3],
                "app_base": f"0x{layout[4]:08X}",
                "app_bytes": layout[5],
                "loader_bytes": layout[6],
                "identity_base": f"0x{layout[7]:08X}",
            },
        }

    def get_caps(self) -> dict[str, Any]:
        """查询 Type 2 GET_CAPS 16 字节能力表。"""
        rep = self.request(MSG_GET_CAPS, struct.pack("<IIHH", 0, 0, 0, 0))
        if len(rep) != 16:
            raise ValueError(f"GET_CAPS 载荷长度异常: {len(rep)}")
        feats, modes, max_frame, max_blk, align, def_wdg, max_wdg = struct.unpack("<I6H", rep)
        return {
            "features": f"0x{feats:08X}",
            "supported_modes_mask": f"0x{modes:04X}",
            "max_full_frame": max_frame,
            "max_block_data": max_blk,
            "write_alignment": align,
            "default_watchdog_ms": def_wdg,
            "max_watchdog_ms": max_wdg,
        }

    def get_state(self) -> AxisStateSnapshot:
        """读取 Type 108 44 字节 v5 扩展遥测状态（带 0x80 选择子，兼容路线 A 现役固件）。"""
        return decode_feedback_44b(self.request(MSG_GET_STATE, V5_STATE_SELECTOR))

    def get_state_legacy(self, selector: int | None = None) -> dict[str, Any]:
        """按 5 号机现役协议读取 Type 108 45 字节标准状态反馈。"""
        payload = b"" if selector is None else bytes([selector & 0xFF])
        return decode_feedback_45b(self.request(MSG_GET_STATE, payload))

    def start_mode_legacy(self, mode: int, start_flags: int = 0) -> tuple[int, int]:
        """按 5 号机现役协议发送 Type 117 显式启相命令，返回 (result, detail)。"""
        rep = self.request(MSG_START, struct.pack("<BBBB", mode, start_flags, 0, 0))
        return struct.unpack_from("<HH", rep, 0)

    def renew_motion_legacy(self, counter: int) -> tuple[int, int]:
        """按 5 号机现役协议发送 Type 118 运动租约续期，返回 (result, detail)。"""
        rep = self.request(MSG_RENEW_MOTION, struct.pack("<I", counter))
        return struct.unpack_from("<HH", rep, 0)

    def read_output_feedback(self) -> dict[str, Any]:
        """按 5 号机现役协议读取 Type 126 32 字节输出轴双编反馈。"""
        rep = self.request(MSG_OUTPUT_FEEDBACK)
        code, detail = struct.unpack_from("<HH", rep, 0)
        if code != 0 or len(rep) != 32:
            raise RuntimeError(f"Type 126 读取失败: code={code} detail={detail}")
        ver, flags, age_ms, hall_m, trk_m, zero_m, gear_m, cnt = struct.unpack_from(
            "<HHI4iI", rep, 4
        )
        return {
            "version": ver,
            "flags": flags,
            "age_ms": age_ms,
            "hall_rad": round(hall_m * 1e-3, 6) if (flags & 1) else None,
            "tracked_rad": round(trk_m * 1e-3, 6) if (flags & 2) else None,
            "zero_rad": round(zero_m * 1e-3, 6),
            "gear_ratio": round(gear_m * 1e-3, 6),
            "sample_counter": cnt,
        }

    def stop(self) -> int:
        """发送 Type 110 停机关波命令并返回状态码。"""
        rep = self.request(MSG_STOP)
        return struct.unpack_from("<H", rep, 0)[0]

    def clear_fault(self) -> int:
        """发送 Type 107 清除锁存故障并返回状态码。"""
        rep = self.request(MSG_CLEAR_FAULT)
        return struct.unpack_from("<H", rep, 0)[0]

    def send_control(
        self,
        mode: int,
        target: float = 0.0,
        *,
        mit_vel: float = 0.0,
        mit_kp: float = 0.0,
        mit_kd: float = 0.0,
        mit_tff: float = 0.0,
    ) -> AxisStateSnapshot:
        """发送 Type 116 16 字节 5D 控制帧（1=力矩 2=速度 3=位置 4=MIT）。"""
        f0 = int(round(target * 1000.0))
        if mode == 4:
            payload = struct.pack(
                "<B3xihHHh",
                mode,
                f0,
                int(round(mit_vel * 100.0)),
                max(0, min(0xFFFF, int(round(mit_kp * 100.0)))),
                max(0, min(0xFFFF, int(round(mit_kd * 1000.0)))),
                int(round(mit_tff * 1000.0)),
            )
        elif mode in (1, 2, 3):
            payload = struct.pack("<B3xi8x", mode, f0)
        else:
            raise ValueError(f"不支持的控制模式编号: {mode}")
        return decode_feedback_44b(self.request(MSG_CONTROL, payload))

    def read_param(self, key: str | int) -> tuple[ParamEntry, int | float]:
        """通过 Type 120 2 字节原生 ID 读取单个 5D 参数。"""
        entry = self.catalog.resolve(key)
        rep = self.request(MSG_READ_PARAM, struct.pack("<H", entry.param_id))
        code = struct.unpack_from("<H", rep, 0)[0]
        if code != 0 or len(rep) != 11:
            raise RuntimeError(
                f"读取参数 {entry.field} (0x{entry.param_id:04X}) 失败: "
                f"{RESULT_NAMES.get(code, code)}"
            )
        pid, ptype, raw_bits = struct.unpack_from("<HBI", rep, 4)
        if pid != entry.param_id:
            raise RuntimeError(f"参数回包 ID 不匹配: 0x{pid:04X} != 0x{entry.param_id:04X}")
        return entry, decode_param_bits(ptype, raw_bits)

    def write_param(self, key: str | int, value: float | int | str) -> ParamEntry:
        """通过 Type 121 7 字节原生 ID 载荷写入单个 5D 参数。"""
        entry = self.catalog.resolve(key)
        raw_bits = encode_param_bits(entry.type_code, value)
        payload = struct.pack("<HBI", entry.param_id, entry.type_code, raw_bits)
        rep = self.request(MSG_WRITE_PARAM, payload)
        code = struct.unpack_from("<H", rep, 0)[0]
        if code != 0:
            raise RuntimeError(
                f"写入参数 {entry.field} (0x{entry.param_id:04X}) 失败: "
                f"{RESULT_NAMES.get(code, code)}"
            )
        return entry

    def save_params(self) -> None:
        """通过 Type 122 将 RAM 参数以 8B-TLV A/B 页落盘。"""
        rep = self.request(MSG_SAVE_PARAM, timeout_s=1.0)
        code = struct.unpack_from("<H", rep, 0)[0]
        if code != 0:
            raise RuntimeError(f"保存用户参数失败: {RESULT_NAMES.get(code, code)}")

    def restore_defaults(self) -> None:
        """通过 Type 125 恢复用户参数默认值（不触碰 Page A 出厂标定）。"""
        rep = self.request(MSG_RESTORE_DEFAULTS, timeout_s=1.0)
        code = struct.unpack_from("<H", rep, 0)[0]
        if code != 0:
            raise RuntimeError(f"恢复默认参数失败: {RESULT_NAMES.get(code, code)}")

    def read_freeze_frame(self, timeout_s: float = 0.25) -> dict[str, Any] | None:
        """查询 Type 128 故障首因 64 字节黑匣子；无冻结帧时返回 None。"""
        seq = self._next_seq()
        can_id, wire_data = encode_frames(self.node, MSG_FREEZE_FRAME, b"", seq)[0]
        expected_rx_id = (3 << 26) | (0xEF << 16) | (2 << 8) | self.node
        self.transport.send(can_id, wire_data)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            frame = self.transport.receive(max(0.0, deadline - time.monotonic()))
            if frame is None:
                break
            rx_id, rx_data = frame
            if rx_id == expected_rx_id and len(rx_data) == 64:
                magic = struct.unpack_from("<I", rx_data, 0)[0]
                if magic == FREEZE_FRAME_MAGIC:
                    return decode_freeze_frame(rx_data)
            try:
                rep = decode_reply(rx_id, rx_data, self.node, MSG_FREEZE_FRAME, seq)
                if len(rep) >= 2 and struct.unpack_from("<H", rep, 0)[0] != 0:
                    return None
            except ValueError:
                continue
        raise TimeoutError(f"节点 {self.node} Type 128 冻结帧查询超时")

    def get_diagnostics(self, *, reset_peaks: bool = False) -> dict[str, Any]:
        """读取 Type 129 44 字节 DWT 实时耗时审计与最近一次首板自检报告。"""
        payload = b"\x01" if reset_peaks else b""
        rep = self.request(MSG_DIAGNOSTICS, payload)
        return decode_diagnostics_44b(rep)

    def get_dual_metrology(self) -> dict[str, Any]:
        """读取 Type 129 (op=2) 32 字节双编高精度浮点计量快照（用于减速机背隙与传动误差测试）。"""
        rep = self.request(MSG_DIAGNOSTICS, b"\x02")
        if len(rep) != 32:
            raise ValueError(f"期望 32 字节双编计量载荷，实收 {len(rep)} 字节")
        code, health, r_pos, j_pos, out_abs, diff, iq_a, h_sin, h_cos, r_q15, out_ok = (
            struct.unpack("<HH5f4H", rep)
        )
        if code != 0:
            raise RuntimeError(f"读取双编计量失败: {RESULT_NAMES.get(code, code)}")
        return {
            "sensor_health": f"0x{health:04X}",
            "rotor_pos_rad": round(r_pos, 6),
            "joint_pos_rad": round(j_pos, 6),
            "output_abs_rad": round(out_abs, 6),
            "dual_diff_rad": round(diff, 6),
            "dual_diff_mrad": round(diff * 1000.0, 4),
            "dual_diff_arcmin": round(diff * (180.0 / math.pi) * 60.0, 3),
            "iq_a": round(iq_a, 4),
            "hall_sin_raw": h_sin,
            "hall_cos_raw": h_cos,
            "rotor_mech_q15": r_q15,
            "output_valid": bool(out_ok),
        }

    @staticmethod
    def _decode_scope_status(rep: bytes) -> dict[str, Any]:
        if len(rep) < 2:
            raise ValueError(f"Type 130 回复长度不足: {len(rep)}")
        code = struct.unpack_from("<H", rep, 0)[0]
        if code != 0:
            raise RuntimeError(f"片上示波器操作失败: {RESULT_NAMES.get(code, code)}")
        if len(rep) != 12:
            raise ValueError(f"期望 12 字节示波器状态，实收 {len(rep)} 字节")
        _, state, trig_mode, decim, captured, capacity, rate_hz = struct.unpack("<HBBHHHH", rep)
        return {
            "state": state,
            "state_name": SCOPE_STATE_NAMES.get(state, f"STATE_{state}"),
            "trigger_mode": trig_mode,
            "decim": decim,
            "captured_count": captured,
            "capacity": capacity,
            "sample_rate_hz": rate_hz,
        }

    def scope_status(self) -> dict[str, Any]:
        """查询 Type 130 (op=0) 片上高速录波状态与点数。"""
        return self._decode_scope_status(self.request(MSG_SCOPE, b"\x00"))

    def scope_arm(
        self,
        *,
        trigger: str | int = "immediate",
        decim: int = 1,
        count: int = SCOPE_CAPACITY,
        trigger_iq_ma: int = 0,
    ) -> dict[str, Any]:
        """发送 Type 130 (op=1) 武装 20 kHz 复用高速录波缓冲（与标定互斥）。"""
        if isinstance(trigger, str):
            if trigger not in SCOPE_TRIGGER_MODES:
                raise ValueError(f"未知录波触发模式: {trigger}")
            trig_id = SCOPE_TRIGGER_MODES[trigger]
        else:
            trig_id = int(trigger)
        if not 1 <= decim <= 1000:
            raise ValueError(f"降采样系数 decim 须在 1..1000 之间，实为 {decim}")
        if not 1 <= count <= SCOPE_CAPACITY:
            raise ValueError(f"录波点数 count 须在 1..{SCOPE_CAPACITY} 之间，实为 {count}")
        if not -32768 <= trigger_iq_ma <= 32767:
            raise ValueError(f"触发电流阈值越界: {trigger_iq_ma} mA")
        payload = struct.pack("<BBHHh", 1, trig_id, decim, count, trigger_iq_ma)
        return self._decode_scope_status(self.request(MSG_SCOPE, payload))

    def scope_stop(self) -> dict[str, Any]:
        """发送 Type 130 (op=3) 停止并复位片上示波器。"""
        return self._decode_scope_status(self.request(MSG_SCOPE, b"\x03"))

    def scope_read_chunk(
        self, start_idx: int, max_count: int = 2
    ) -> tuple[list[dict[str, Any]], int]:
        """发送 Type 130 (op=2) 批量读取最多 2 个 16B 高速录波样本。"""
        req_cnt = max(1, min(2, int(max_count)))
        rep = self.request(MSG_SCOPE, struct.pack("<BHB", 2, start_idx, req_cnt))
        if len(rep) < 6:
            raise ValueError(f"Type 130 op=2 回复长度不足: {len(rep)}")
        code, resp_start, got, state = struct.unpack_from("<HHBB", rep, 0)
        if code != 0:
            raise RuntimeError(f"读取示波器样本失败: {RESULT_NAMES.get(code, code)}")
        expected_len = 6 + got * 16
        if len(rep) != expected_len:
            raise ValueError(f"Type 130 op=2 载荷长度异常: 实收 {len(rep)} != 期望 {expected_len}")
        items: list[dict[str, Any]] = []
        for i in range(got):
            iq_ref, iq_m, id_m, iq_cog, vel, pos, trq, dist = struct.unpack_from(
                "<8h", rep, 6 + i * 16
            )
            items.append(
                {
                    "idx": resp_start + i,
                    "iq_ref_a": round(iq_ref * 1e-3, 4),
                    "iq_meas_a": round(iq_m * 1e-3, 4),
                    "id_meas_a": round(id_m * 1e-3, 4),
                    "iq_cog_a": round(iq_cog * 1e-3, 4),
                    "vel_rad_s": round(vel * 1e-3, 4),
                    "pos_rad": round(pos * 1e-3, 4),
                    "trq_nm": round(trq * 1e-3, 4),
                    "dist_nm": round(dist * 1e-3, 4),
                }
            )
        return items, state

    def scope_fetch(self, max_samples: int | None = None) -> dict[str, Any]:
        """读取当前片上示波器已捕获的全部样本并附加时间轴（ms）。"""
        st = self.scope_status()
        total = st["captured_count"]
        if max_samples is not None:
            total = min(total, max_samples)
        rate_hz = max(1, int(st["sample_rate_hz"]))
        dt_ms = 1000.0 / rate_hz
        samples: list[dict[str, Any]] = []
        idx = 0
        while idx < total:
            batch, _ = self.scope_read_chunk(idx, min(2, total - idx))
            if not batch:
                break
            for row in batch:
                row["t_ms"] = round(row["idx"] * dt_ms, 4)
                samples.append(row)
            idx += len(batch)
        return {
            "status": st,
            "sample_rate_hz": rate_hz,
            "dt_ms": round(dt_ms, 4),
            "sample_count": len(samples),
            "samples": samples,
        }

    def scope_wait_ready(
        self,
        *,
        timeout_s: float = 5.0,
        poll_interval_s: float = 0.02,
    ) -> dict[str, Any]:
        """轮询 Type 130 状态直至 READY (3) 或超时。"""
        deadline = time.monotonic() + timeout_s
        while True:
            st = self.scope_status()
            if st["state"] == 3:
                return st
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"片上录波等待触发/完成超时 ({timeout_s:.1f}s)，当前状态={st['state_name']} "
                    f"({st['captured_count']}/{st['capacity']})"
                )
            if poll_interval_s > 0.0:
                time.sleep(poll_interval_s)

    def calibration_rpc(self, op: int, task_id: int) -> tuple[int, int, int]:
        """调用 Type 160 标定控制/进度查询，返回 (result_code, active_task, progress_pct)。"""
        rep = self.request(MSG_CALIBRATION, struct.pack("<BB", op, task_id))
        if len(rep) < 6:
            raise ValueError(f"Type 160 回复长度不足: {len(rep)}")
        code = struct.unpack_from("<H", rep, 0)[0]
        return code, rep[4], rep[5]

    def run_commissioning_task(
        self,
        task_name: str,
        *,
        timeout_s: float | None = None,
        poll_interval_s: float = 0.2,
        on_progress: Callable[[str, int], None] | None = None,
    ) -> dict[str, Any]:
        """执行单项标定/自辨识任务并轮询至落盘完成；任何异常自动取消并关波。"""
        if task_name not in TASK_SPECS:
            raise ValueError(f"未知标定任务: {task_name}")
        task_id, _, default_timeout, desc = TASK_SPECS[task_name]
        limit_s = default_timeout if timeout_s is None else timeout_s

        before = self.get_state()
        if before.state != 5 or before.fault_bits != 0:
            raise RuntimeError(
                f"任务 {task_name} 启动前轴必须处于无故障 IDLE 态，"
                f"当前 state={before.state} fault=0x{before.fault_bits:08X}"
            )

        started = time.monotonic()
        last_pct = -1
        seen_active = False
        try:
            code, active_task, pct = self.calibration_rpc(1, task_id)
            if code != 0:
                raise RuntimeError(f"启动 {task_name} 被拒绝: {RESULT_NAMES.get(code, code)}")
            seen_active = active_task == task_id
            while True:
                elapsed = time.monotonic() - started
                if elapsed > limit_s:
                    raise TimeoutError(f"标定任务 {task_name} 超时 ({limit_s:.1f}s)")
                _, active_task, pct = self.calibration_rpc(0, task_id)
                st = self.get_state()
                if active_task == task_id or st.state == 4:
                    seen_active = True
                if pct != last_pct:
                    last_pct = pct
                    if on_progress is not None:
                        on_progress(task_name, pct)
                if st.state == 8 or st.fault_bits != 0:
                    raise RuntimeError(
                        f"标定任务 {task_name} 触发故障: fault=0x{st.fault_bits:08X}"
                    )
                # SET_JOINT_ZERO 瞬时完成，其余任务在进入活跃态或等待 1 拍后回到 IDLE 即完成
                if st.state == 5 and active_task == 0 and (seen_active or task_name == "set-zero"):
                    return {
                        "task": task_name,
                        "task_id": task_id,
                        "description": desc,
                        "elapsed_s": round(time.monotonic() - started, 3),
                        "passed": True,
                        "final_state": st.to_dict(),
                    }
                time.sleep(poll_interval_s)
        except BaseException:
            # 异常或人为 Ctrl+C 中断时必须保证取消任务并关波
            try:
                self.calibration_rpc(2, task_id)
            except Exception:
                pass
            try:
                self.stop()
            except Exception:
                pass
            raise


# ─────────────────────────── 齿槽补偿频谱评估与闭环验收 ───────────────────────────


def dft_single_tone_amplitude(times_s: list[float], values: list[float], freq_hz: float) -> float:
    """使用非均匀时间戳去均值 DFT 精确估计目标频率单边幅值（零栅栏泄漏误差）。"""
    n = len(values)
    if n < 8 or freq_hz <= 0.0:
        return 0.0
    mean_v = sum(values) / n
    two_pi_f = 2.0 * math.pi * freq_hz
    re_sum = 0.0
    im_sum = 0.0
    for t, v in zip(times_s, values, strict=True):
        dv = v - mean_v
        ang = two_pi_f * t
        re_sum += dv * math.cos(ang)
        im_sum -= dv * math.sin(ang)
    return (2.0 / n) * math.hypot(re_sum, im_sum)


def compute_rms_ac(values: list[float]) -> float:
    """计算去均值交流有效值 (RMS)。"""
    n = len(values)
    if n < 2:
        return 0.0
    mean_v = sum(values) / n
    return math.sqrt(sum((v - mean_v) ** 2 for v in values) / n)


def evaluate_cogging_run(
    off_samples: tuple[list[float], list[float]],
    on_samples: tuple[list[float], list[float]],
    *,
    gear_ratio: float,
    cogging_order: int = 24,
    min_tone_db: float = 12.0,
    min_rms_reduction_pct: float = 30.0,
) -> dict[str, Any]:
    """根据 OFF/ON 两组恒速采样序列量化评估齿槽补偿效果并判定 PASS/FAIL。"""
    t_off, v_off = off_samples
    t_on, v_on = on_samples
    if len(v_off) < 16 or len(v_on) < 16:
        raise ValueError("采样点数不足，至少需要 16 个有效稳态速度样本")

    mean_off = sum(v_off) / len(v_off)
    mean_on = sum(v_on) / len(v_on)
    rms_off = compute_rms_ac(v_off)
    rms_on = compute_rms_ac(v_on)

    # 齿槽主频 f_cog = cogging_order * gear_ratio * |omega_out| / (2*pi)
    target_freq_hz = cogging_order * gear_ratio * abs(mean_off) / (2.0 * math.pi)
    amp_off = dft_single_tone_amplitude(t_off, v_off, target_freq_hz)
    amp_on = dft_single_tone_amplitude(t_on, v_on, target_freq_hz)

    tone_reduction_pct = (1.0 - amp_on / amp_off) * 100.0 if amp_off > 1e-9 else 0.0
    tone_suppression_db = 20.0 * math.log10(amp_off / max(amp_on, 1e-9)) if amp_off > 1e-9 else 0.0
    rms_reduction_pct = (1.0 - rms_on / rms_off) * 100.0 if rms_off > 1e-9 else 0.0

    passed = tone_suppression_db >= min_tone_db and rms_reduction_pct >= min_rms_reduction_pct
    return {
        "cogging_order": cogging_order,
        "gear_ratio": round(gear_ratio, 4),
        "target_freq_hz": round(target_freq_hz, 3),
        "off": {
            "samples": len(v_off),
            "vel_mean_rad_s": round(mean_off, 5),
            "vel_rms_rad_s": round(rms_off, 5),
            "tone_amp_rad_s": round(amp_off, 6),
        },
        "on": {
            "samples": len(v_on),
            "vel_mean_rad_s": round(mean_on, 5),
            "vel_rms_rad_s": round(rms_on, 5),
            "tone_amp_rad_s": round(amp_on, 6),
        },
        "tone_reduction_pct": round(tone_reduction_pct, 2),
        "tone_suppression_db": round(tone_suppression_db, 2),
        "rms_reduction_pct": round(rms_reduction_pct, 2),
        "thresholds": {
            "min_tone_db": min_tone_db,
            "min_rms_reduction_pct": min_rms_reduction_pct,
        },
        "passed": passed,
    }


def sample_constant_speed(
    client: Platform5dClient,
    speed_rad_s: float,
    *,
    settle_s: float = 0.8,
    measure_s: float = 2.0,
    sample_interval_s: float = 0.005,
    clock: Callable[[], float] = time.monotonic,
) -> tuple[list[float], list[float]]:
    """闭环恒速采样一段稳态输出速度；异常时确保立即关波。"""
    times_s: list[float] = []
    vels: list[float] = []
    t0 = clock()
    try:
        while True:
            elapsed = clock() - t0
            if elapsed >= settle_s + measure_s:
                break
            snap = client.send_control(2, speed_rad_s)
            if snap.fault_bits != 0 or snap.state == 8:
                raise RuntimeError(f"恒速采样期间触发故障: 0x{snap.fault_bits:08X}")
            sample_t = clock() - t0
            if sample_t >= settle_s and snap.joint_vel_rad_s is not None:
                times_s.append(sample_t - settle_s)
                vels.append(snap.joint_vel_rad_s)
            if sample_interval_s > 0.0:
                time.sleep(sample_interval_s)
    finally:
        try:
            client.stop()
        except Exception:
            pass
    return times_s, vels


def run_cogging_verification(
    client: Platform5dClient,
    *,
    speed_rad_s: float = 0.25,
    settle_s: float = 0.8,
    measure_s: float = 2.0,
    sample_interval_s: float = 0.005,
    cogging_order: int = 24,
    min_tone_db: float = 12.0,
    min_rms_reduction_pct: float = 30.0,
    clock: Callable[[], float] = time.monotonic,
) -> dict[str, Any]:
    """执行 OFF vs ON 齿槽补偿实机对比验收，并在结束或异常后恢复原补偿增益与关波。"""
    _, orig_gain = client.read_param("cogging_comp_gain")
    _, gear_ratio = client.read_param("load_trans_ratio")
    try:
        client.write_param("cogging_comp_gain", 0.0)
        off_data = sample_constant_speed(
            client,
            speed_rad_s,
            settle_s=settle_s,
            measure_s=measure_s,
            sample_interval_s=sample_interval_s,
            clock=clock,
        )
        if sample_interval_s > 0.0:
            time.sleep(0.15)
        client.write_param("cogging_comp_gain", 1.0)
        on_data = sample_constant_speed(
            client,
            speed_rad_s,
            settle_s=settle_s,
            measure_s=measure_s,
            sample_interval_s=sample_interval_s,
            clock=clock,
        )
    finally:
        try:
            client.stop()
        except Exception:
            pass
        try:
            client.write_param("cogging_comp_gain", orig_gain)
        except Exception:
            pass

    return evaluate_cogging_run(
        off_data,
        on_data,
        gear_ratio=float(gear_ratio),
        cogging_order=cogging_order,
        min_tone_db=min_tone_db,
        min_rms_reduction_pct=min_rms_reduction_pct,
    )


# ─────────────────────────── 片上示波器频谱与独立 HTML 导出 ───────────────────────────


def compute_scope_spectrum(
    samples: list[dict[str, Any]],
    sample_rate_hz: int,
    *,
    field: str = "iq_meas_a",
) -> dict[str, Any]:
    """对片上示波器等间隔采样序列做 Hann 加窗单边 DFT 频谱分析。"""
    n = len(samples)
    if n < 8 or sample_rate_hz <= 0:
        return {"field": field, "bins": [], "peak_freq_hz": 0.0, "peak_amp": 0.0}
    vals = [float(s.get(field, 0.0)) for s in samples]
    mean_v = sum(vals) / n
    win = [0.5 * (1.0 - math.cos(2.0 * math.pi * i / (n - 1))) for i in range(n)]
    win_sum = sum(win) or 1.0
    windowed = [(v - mean_v) * w for v, w in zip(vals, win, strict=True)]

    half = n // 2
    df = float(sample_rate_hz) / n
    bins: list[dict[str, float]] = []
    peak_freq = 0.0
    peak_amp = 0.0
    for k in range(1, half + 1):
        re_s = 0.0
        im_s = 0.0
        step = 2.0 * math.pi * k / n
        for idx, x in enumerate(windowed):
            ang = step * idx
            re_s += x * math.cos(ang)
            im_s -= x * math.sin(ang)
        amp = (2.0 / win_sum) * math.hypot(re_s, im_s)
        freq = k * df
        bins.append({"freq_hz": round(freq, 2), "amp": round(amp, 5)})
        if amp > peak_amp:
            peak_amp = amp
            peak_freq = freq
    return {
        "field": field,
        "df_hz": round(df, 2),
        "peak_freq_hz": round(peak_freq, 2),
        "peak_amp": round(peak_amp, 5),
        "bins": bins,
    }


def render_scope_html(
    scope_data: dict[str, Any],
    out_html: Path,
    *,
    title: str = "5D On-Chip High-Speed Scope",
) -> None:
    """将 Type 130 片上录波导出为纯离线自包含交互式 HTML 波形与频谱浏览器。"""
    samples = scope_data.get("samples", [])
    rate_hz = int(scope_data.get("sample_rate_hz", 20000))
    spectrum = scope_data.get("spectrum") or compute_scope_spectrum(samples, rate_hz)
    payload_json = json.dumps(
        {
            "title": title,
            "sample_rate_hz": rate_hz,
            "status": scope_data.get("status", {}),
            "samples": samples,
            "spectrum": spectrum,
        },
        ensure_ascii=False,
    )
    html_doc = f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>{title}</title>
<style>
body{{margin:0;background:#0f172a;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;padding:20px}}
.wrap{{max-width:1180px;margin:0 auto}}
.card{{background:#1e293b;border:1px solid #334155;border-radius:12px;padding:16px;margin-bottom:16px}}
h1{{margin:0 0 8px;font-size:20px}} h2{{margin:0 0 10px;font-size:15px;color:#93c5fd}}
.meta{{display:flex;gap:16px;flex-wrap:wrap;font-size:13px;color:#cbd5e1}}
.badge{{background:#0f172a;border:1px solid #475569;border-radius:8px;padding:4px 10px}}
svg{{width:100%;height:260px;background:#0b1220;border-radius:8px;display:block}}
.leg{{display:flex;gap:14px;font-size:12px;margin-bottom:8px;flex-wrap:wrap}}
.dot{{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:4px}}
</style></head><body><div class="wrap">
<div class="card"><h1>{title}</h1><div class="meta" id="meta"></div></div>
<div class="card"><h2>dq 电流与齿槽前馈 (A)</h2><div class="leg" id="leg1"></div><svg id="svg1" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>输出转速 (rad/s) / 力矩与 DOB 扰动 (N·m)</h2><div class="leg" id="leg2"></div><svg id="svg2" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>iq_meas 单边幅值频谱 (Hann DFT)</h2><svg id="svg3" viewBox="0 0 1000 240"></svg></div>
</div><script>
const D = {payload_json};
const S = D.samples || [];
const st = D.status || {{}};
document.getElementById("meta").innerHTML = [
  `采样率: ${{D.sample_rate_hz}} Hz`,
  `点数: ${{S.length}} / ${{st.capacity || 384}}`,
  `降采样: decim=${{st.decim || 1}}`,
  `窗口时长: ${{S.length ? S[S.length-1].t_ms.toFixed(2) : 0}} ms`,
  `频谱峰值: ${{D.spectrum.peak_freq_hz || 0}} Hz (${{D.spectrum.peak_amp || 0}} A)`
].map(x => `<span class="badge">${{x}}</span>`).join("");
function plotSeries(svgId, legId, series, xKey, xUnit) {{
  const svg = document.getElementById(svgId);
  if (!S.length) return;
  const W=1000, H=260, P={{l:58,r:18,t:14,b:30}};
  let xmin=S[0][xKey], xmax=S[S.length-1][xKey]; if (xmax<=xmin) xmax=xmin+1;
  let ymin=1e9, ymax=-1e9;
  for (const s of series) for (const r of S) {{ const v=r[s.k]; if (v<ymin) ymin=v; if (v>ymax) ymax=v; }}
  if (Math.abs(ymax-ymin)<1e-4) {{ ymin-=0.5; ymax+=0.5; }}
  const pad=(ymax-ymin)*0.1; ymin-=pad; ymax+=pad;
  const tx=x=>P.l+(x-xmin)/(xmax-xmin)*(W-P.l-P.r);
  const ty=y=>H-P.b-(y-ymin)/(ymax-ymin)*(H-P.t-P.b);
  let out = "";
  for (let i=0;i<=4;i++) {{
    const yv = ymin+(ymax-ymin)*i/4, yp = ty(yv);
    out += `<line x1="${{P.l}}" y1="${{yp}}" x2="${{W-P.r}}" y2="${{yp}}" stroke="#1e293b"/>`;
    out += `<text x="6" y="${{yp+4}}" fill="#94a3b8" font-size="11">${{yv.toFixed(2)}}</text>`;
  }}
  if (ymin<0 && ymax>0) out += `<line x1="${{P.l}}" y1="${{ty(0)}}" x2="${{W-P.r}}" y2="${{ty(0)}}" stroke="#475569" stroke-dasharray="4 4"/>`;
  for (const s of series) {{
    const pts = S.map(r=>`${{tx(r[xKey]).toFixed(1)}},${{ty(r[s.k]).toFixed(1)}}`).join(" ");
    out += `<polyline fill="none" stroke="${{s.c}}" stroke-width="2" points="${{pts}}"/>`;
  }}
  out += `<text x="${{W-70}}" y="${{H-8}}" fill="#94a3b8" font-size="11">${{xUnit}}</text>`;
  svg.innerHTML = out;
  if (legId) document.getElementById(legId).innerHTML = series.map(s=>`<span><i class="dot" style="background:${{s.c}}"></i>${{s.n}}</span>`).join("");
}}
plotSeries("svg1","leg1",[
  {{k:"iq_ref_a",n:"iq_ref (A)",c:"#38bdf8"}},
  {{k:"iq_meas_a",n:"iq_meas (A)",c:"#34d399"}},
  {{k:"id_meas_a",n:"id_meas (A)",c:"#f472b6"}},
  {{k:"iq_cog_a",n:"iq_cog (A)",c:"#fbbf24"}}
],"t_ms","ms");
plotSeries("svg2","leg2",[
  {{k:"vel_rad_s",n:"vel (rad/s)",c:"#60a5fa"}},
  {{k:"trq_nm",n:"trq_est (N·m)",c:"#a78bfa"}},
  {{k:"dist_nm",n:"dob_dist (N·m)",c:"#fb7185"}}
],"t_ms","ms");
(function plotSpec(){{
  const bins = (D.spectrum && D.spectrum.bins) || [];
  const svg = document.getElementById("svg3");
  if (!bins.length) return;
  const W=1000, H=240, P={{l:58,r:18,t:16,b:30}};
  const fmax = bins[bins.length-1].freq_hz || 1;
  const amax = Math.max(1e-4, ...bins.map(b=>b.amp))*1.15;
  const tx=f=>P.l+f/fmax*(W-P.l-P.r);
  const ty=a=>H-P.b-a/amax*(H-P.t-P.b);
  let out = "";
  for (let i=0;i<=4;i++) {{
    const av = amax*i/4, yp = ty(av);
    out += `<line x1="${{P.l}}" y1="${{yp}}" x2="${{W-P.r}}" y2="${{yp}}" stroke="#1e293b"/>`;
    out += `<text x="6" y="${{yp+4}}" fill="#94a3b8" font-size="11">${{av.toFixed(3)}}</text>`;
  }}
  const pts = bins.map(b=>`${{tx(b.freq_hz).toFixed(1)}},${{ty(b.amp).toFixed(1)}}`).join(" ");
  out += `<polyline fill="none" stroke="#38bdf8" stroke-width="2" points="${{pts}}"/>`;
  out += `<text x="${{W-90}}" y="${{H-8}}" fill="#94a3b8" font-size="11">0..${{fmax.toFixed(0)}} Hz</text>`;
  svg.innerHTML = out;
}})();
</script></body></html>
"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")


# ─────────────────────────── 基于 CMD 130 的 Bode 扫频与 Notch 自整定 ───────────────────────────


def compute_step_bode(
    captures: list[list[dict[str, Any]]],
    sample_rate_hz: int,
    *,
    freqs_hz: list[float] | None = None,
    in_field: str = "iq_ref_a",
    out_field: str = "iq_meas_a",
) -> dict[str, Any]:
    """由多组 20 kHz 片上阶跃录波做相干差分脉冲响应 DFT，直接求取宽带闭环 Bode 曲线。"""
    valid_caps = [c for c in captures if len(c) >= 16]
    if not valid_caps or sample_rate_hz <= 0:
        return {
            "points": [],
            "bandwidth_3db_hz": None,
            "peaking_db": 0.0,
            "peaking_freq_hz": 0.0,
            "phase_at_bw_deg": None,
        }
    n = min(len(c) for c in valid_caps)
    if freqs_hz is None:
        f_lo = max(50.0, float(sample_rate_hz) / float(n))
        f_hi = min(2500.0, 0.20 * float(sample_rate_hz))
        n_pts = 24
        freqs_hz = [round(f_lo * ((f_hi / f_lo) ** (i / (n_pts - 1))), 1) for i in range(n_pts)]

    # 对齐步进沿并求各次差分脉冲响应平均，降低 ADC 白噪声
    du_avg = [0.0] * n
    dy_avg = [0.0] * n
    for cap in valid_caps:
        u = [0.0] + [float(cap[i].get(in_field, 0.0)) for i in range(n)]
        y = [0.0] + [float(cap[i].get(out_field, 0.0)) for i in range(n)]
        for i in range(n):
            du_avg[i] += (u[i + 1] - u[i]) / len(valid_caps)
            dy_avg[i] += (y[i + 1] - y[i]) / len(valid_caps)

    points: list[dict[str, float]] = []
    prev_ph = 0.0
    for idx_f, freq in enumerate(freqs_hz):
        w = -2.0 * math.pi * freq / float(sample_rate_hz)
        u_c = sum(du_avg[k] * cmath.exp(1j * w * k) for k in range(n))
        y_c = sum(dy_avg[k] * cmath.exp(1j * w * k) for k in range(n))
        if abs(u_c) < 1e-6:
            continue
        h_c = y_c / u_c
        mag_db = 20.0 * math.log10(max(abs(h_c), 1e-6))
        ph_deg = math.degrees(cmath.phase(h_c))
        if idx_f > 0:
            while ph_deg - prev_ph > 180.0:
                ph_deg -= 360.0
            while ph_deg - prev_ph < -180.0:
                ph_deg += 360.0
        prev_ph = ph_deg
        points.append(
            {
                "freq_hz": round(float(freq), 2),
                "mag_db": round(mag_db, 2),
                "phase_deg": round(ph_deg, 1),
            }
        )

    bw_hz: float | None = None
    phase_at_bw: float | None = None
    for i in range(1, len(points)):
        m0 = points[i - 1]["mag_db"]
        m1 = points[i]["mag_db"]
        if m0 >= -3.0 and m1 <= -3.0 and (m0 - m1) > 1e-6:
            frac = (m0 - (-3.0)) / (m0 - m1)
            f0 = points[i - 1]["freq_hz"]
            f1 = points[i]["freq_hz"]
            bw_hz = round(f0 * ((f1 / f0) ** frac), 1)
            phase_at_bw = round(
                points[i - 1]["phase_deg"]
                + frac * (points[i]["phase_deg"] - points[i - 1]["phase_deg"]),
                1,
            )
            break

    peak_pt = max(points, key=lambda p: p["mag_db"], default={"mag_db": 0.0, "freq_hz": 0.0})
    return {
        "captures": len(valid_caps),
        "sample_rate_hz": sample_rate_hz,
        "points": points,
        "bandwidth_3db_hz": bw_hz,
        "phase_at_bw_deg": phase_at_bw,
        "peaking_db": round(max(0.0, float(peak_pt["mag_db"])), 2),
        "peaking_freq_hz": round(float(peak_pt["freq_hz"]), 1),
    }


def analyze_stepped_sine_point(
    samples: list[dict[str, Any]],
    sample_rate_hz: int,
    freq_hz: float,
    *,
    in_field: str = "iq_meas_a",
    out_field: str = "vel_rad_s",
) -> dict[str, float]:
    """对单频步进正弦片上录波截取整周期并做相干正交解调，求取幅频、相频与信噪比。"""
    n_raw = len(samples)
    if n_raw < 8 or sample_rate_hz <= 0 or freq_hz <= 0.0:
        return {
            "freq_hz": round(freq_hz, 2),
            "in_amp": 0.0,
            "out_amp": 0.0,
            "mag_linear": 0.0,
            "mag_db": -60.0,
            "phase_deg": 0.0,
            "snr_db": 0.0,
        }
    samples_per_cyc = float(sample_rate_hz) / freq_hz
    n_cyc = max(1, int(n_raw / samples_per_cyc))
    n = min(n_raw, max(8, int(round(n_cyc * samples_per_cyc))))

    u = [float(samples[i].get(in_field, 0.0)) for i in range(n)]
    y = [float(samples[i].get(out_field, 0.0)) for i in range(n)]
    u_mean = sum(u) / n
    y_mean = sum(y) / n
    u_ac = [v - u_mean for v in u]
    y_ac = [v - y_mean for v in y]

    w = -2.0 * math.pi * freq_hz / float(sample_rate_hz)
    u_c = (2.0 / n) * sum(u_ac[k] * cmath.exp(1j * w * k) for k in range(n))
    y_c = (2.0 / n) * sum(y_ac[k] * cmath.exp(1j * w * k) for k in range(n))
    in_amp = abs(u_c)
    out_amp = abs(y_c)
    h_c = y_c / u_c if in_amp > 1e-6 else 0j
    mag_lin = abs(h_c)
    mag_db = 20.0 * math.log10(max(mag_lin, 1e-6))
    ph_deg = math.degrees(cmath.phase(h_c))

    # 估计输出端在目标频点的单频信噪比
    sig_pow = 0.5 * (out_amp * out_amp)
    tot_pow = sum(v * v for v in y_ac) / n
    noise_pow = max(tot_pow - sig_pow, 1e-9)
    snr_db = 10.0 * math.log10(max(sig_pow / noise_pow, 1e-6))
    return {
        "freq_hz": round(freq_hz, 2),
        "in_amp": round(in_amp, 5),
        "out_amp": round(out_amp, 5),
        "mag_linear": round(mag_lin, 5),
        "mag_db": round(mag_db, 2),
        "phase_deg": round(ph_deg, 1),
        "snr_db": round(snr_db, 1),
    }


def recommend_notch_from_bode(
    points: list[dict[str, Any]],
    *,
    min_freq_hz: float = 15.0,
    prominence_db: float = 4.0,
    max_notches: int = 2,
) -> list[dict[str, Any]]:
    """基于机械/闭环 Bode 幅频曲线自动检测谐振峰并推荐 Biquad Notch (freq_hz, Q)。"""
    if len(points) < 3:
        return []
    ordered = sorted(points, key=lambda p: float(p["freq_hz"]))
    candidates: list[dict[str, float]] = []
    for i in range(1, len(ordered) - 1):
        f_c = float(ordered[i]["freq_hz"])
        if f_c < min_freq_hz:
            continue
        m_l = float(ordered[i - 1]["mag_db"])
        m_c = float(ordered[i]["mag_db"])
        m_r = float(ordered[i + 1]["mag_db"])
        if m_c > m_l and m_c >= m_r:
            # 用左右两侧各 1..2 点的对数频线性基线估算突出度
            idx_lo = max(0, i - 2)
            idx_hi = min(len(ordered) - 1, i + 2)
            f_lo = math.log10(max(float(ordered[idx_lo]["freq_hz"]), 1e-3))
            f_hi = math.log10(max(float(ordered[idx_hi]["freq_hz"]), 1e-3))
            t = (math.log10(f_c) - f_lo) / max(f_hi - f_lo, 1e-6)
            base_db = float(ordered[idx_lo]["mag_db"]) + t * (
                float(ordered[idx_hi]["mag_db"]) - float(ordered[idx_lo]["mag_db"])
            )
            prom = m_c - base_db
            if prom >= prominence_db:
                f_span = max(
                    float(ordered[i + 1]["freq_hz"]) - float(ordered[i - 1]["freq_hz"]),
                    f_c / 10.0,
                )
                q_est = max(1.5, min(12.0, f_c / (0.65 * f_span)))
                candidates.append(
                    {
                        "freq_hz": round(f_c, 2),
                        "q": round(q_est, 2),
                        "prominence_db": round(prom, 2),
                        "peak_db": round(m_c, 2),
                    }
                )
    candidates.sort(key=lambda c: c["prominence_db"], reverse=True)
    out: list[dict[str, Any]] = []
    for slot, item in enumerate(candidates[:max_notches]):
        out.append({"slot": int(slot), **item})
    return out


def render_bode_html(
    bode_report: dict[str, Any],
    out_html: Path,
    *,
    title: str = "5D Servo Bode & Auto-Notch Report",
) -> None:
    """将电流环/机械频响 Bode 扫频结果导出为自包含交互式 HTML Bode 报告。"""
    payload_json = json.dumps(bode_report, ensure_ascii=False)
    html_doc = f"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>{title}</title>
<style>
body{{margin:0;background:#0b1120;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;padding:22px}}
.wrap{{max-width:1180px;margin:0 auto}}
.card{{background:#111c33;border:1px solid #243452;border-radius:14px;padding:16px 18px;margin-bottom:16px}}
h1{{margin:0 0 8px;font-size:21px}} h2{{margin:0 0 10px;font-size:15px;color:#93c5fd}}
.meta{{display:flex;gap:12px;flex-wrap:wrap;font-size:13px;color:#cbd5e1}}
.badge{{background:#0f172a;border:1px solid #334155;border-radius:8px;padding:4px 10px}}
svg{{width:100%;height:260px;background:#091020;border-radius:10px;display:block}}
table{{width:100%;border-collapse:collapse;font-size:13px}}
th,td{{padding:7px 10px;border-bottom:1px solid #1e2d48;text-align:left}}
th{{color:#93c5fd}}
</style></head><body><div class="wrap">
<div class="card"><h1>{title}</h1><div class="meta" id="meta"></div></div>
<div class="card"><h2>幅频特性 Magnitude (dB vs log10 Hz)</h2><svg id="svgMag" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>相频特性 Phase (deg vs log10 Hz)</h2><svg id="svgPh" viewBox="0 0 1000 260"></svg></div>
<div class="card"><h2>自动 Notch 推荐与扫频明细</h2><div id="notches"></div><table id="tbl"></table></div>
</div><script>
const R = {payload_json};
const B = R.bode || R;
const P = B.points || [];
const N = B.recommended_notches || [];
const metaItems = [
  `回路: ${{R.loop || "current"}}`,
  `频点数: ${{P.length}}`,
  B.bandwidth_3db_hz ? `-3 dB 带宽: ${{B.bandwidth_3db_hz}} Hz` : null,
  B.phase_at_bw_deg !== null && B.phase_at_bw_deg !== undefined ? `带宽处相位: ${{B.phase_at_bw_deg}}°` : null,
  B.peaking_db !== undefined ? `谐振峰值: +${{B.peaking_db}} dB @ ${{B.peaking_freq_hz}} Hz` : null,
  `推荐 Notch: ${{N.length}} 个`
].filter(Boolean);
document.getElementById("meta").innerHTML = metaItems.map(x=>`<span class="badge">${{x}}</span>`).join("");
function plotBode(svgId, key, color, refY, refLabel) {{
  const svg = document.getElementById(svgId);
  if (!P.length) return;
  const W=1000, H=260, m={{l:60,r:20,t:16,b:32}};
  const fmin = Math.log10(Math.max(P[0].freq_hz, 0.1));
  const fmax = Math.log10(Math.max(P[P.length-1].freq_hz, P[0].freq_hz*1.2));
  let ymin = Math.min(...P.map(p=>p[key])), ymax = Math.max(...P.map(p=>p[key]));
  if (refY !== null) {{ ymin = Math.min(ymin, refY); ymax = Math.max(ymax, refY); }}
  const pad = Math.max((ymax-ymin)*0.15, 2.0); ymin -= pad; ymax += pad;
  const tx = f => m.l + (Math.log10(f)-fmin)/Math.max(fmax-fmin,1e-6)*(W-m.l-m.r);
  const ty = y => H-m.b - (y-ymin)/Math.max(ymax-ymin,1e-6)*(H-m.t-m.b);
  let out = "";
  for (let i=0;i<=4;i++) {{
    const yv = ymin+(ymax-ymin)*i/4, yp = ty(yv);
    out += `<line x1="${{m.l}}" y1="${{yp}}" x2="${{W-m.r}}" y2="${{yp}}" stroke="#1e293b"/>`;
    out += `<text x="6" y="${{yp+4}}" fill="#94a3b8" font-size="11">${{yv.toFixed(1)}}</text>`;
  }}
  if (refY !== null) {{
    const yr = ty(refY);
    out += `<line x1="${{m.l}}" y1="${{yr}}" x2="${{W-m.r}}" y2="${{yr}}" stroke="#fb7185" stroke-dasharray="5 4"/>`;
    out += `<text x="${{W-m.r-4}}" y="${{yr-5}}" fill="#fb7185" font-size="11" text-anchor="end">${{refLabel}}</text>`;
  }}
  for (const nt of N) {{
    const xn = tx(nt.freq_hz);
    out += `<line x1="${{xn}}" y1="${{m.t}}" x2="${{xn}}" y2="${{H-m.b}}" stroke="#fbbf24" stroke-dasharray="4 4"/>`;
    out += `<text x="${{xn+4}}" y="${{m.t+14}}" fill="#fbbf24" font-size="11">Notch ${{nt.freq_hz}} Hz (Q=${{nt.q}})</text>`;
  }}
  const pts = P.map(p=>`${{tx(p.freq_hz).toFixed(1)}},${{ty(p[key]).toFixed(1)}}`).join(" ");
  out += `<polyline fill="none" stroke="${{color}}" stroke-width="2.4" points="${{pts}}"/>`;
  for (const p of P) out += `<circle cx="${{tx(p.freq_hz).toFixed(1)}}" cy="${{ty(p[key]).toFixed(1)}}" r="3" fill="${{color}}"/>`;
  for (const fv of [1,2,5,10,20,50,100,200,500,1000,2000]) {{
    if (fv >= P[0].freq_hz*0.95 && fv <= P[P.length-1].freq_hz*1.05) {{
      const xf = tx(fv);
      out += `<text x="${{xf}}" y="${{H-10}}" fill="#94a3b8" font-size="11" text-anchor="middle">${{fv}}Hz</text>`;
    }}
  }}
  svg.innerHTML = out;
}}
plotBode("svgMag", "mag_db", "#38bdf8", -3.0, "-3 dB");
plotBode("svgPh", "phase_deg", "#34d399", -90.0, "-90°");
document.getElementById("notches").innerHTML = N.length
  ? N.map(n=>`<p>推荐槽位 ${{n.slot}}: <code>load_notch${{n.slot}}_freq_hz = ${{n.freq_hz}}</code>, <code>load_notch${{n.slot}}_q = ${{n.q}}</code> (突出 +${{n.prominence_db}} dB)</p>`).join("")
  : `<p style="color:#94a3b8">未检测到超过 +4 dB 的显著结构谐振峰（当前回路刚性良好）。</p>`;
document.getElementById("tbl").innerHTML = "<thead><tr><th>频率 (Hz)</th><th>幅值 (dB)</th><th>相位 (deg)</th></tr></thead><tbody>" +
  P.map(p=>`<tr><td>${{p.freq_hz}}</td><td>${{p.mag_db}}</td><td>${{p.phase_deg}}</td></tr>`).join("") + "</tbody>";
</script></body></html>
"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(html_doc, encoding="utf-8")


def run_bode_sweep(
    client: Platform5dClient,
    *,
    loop: str = "current",
    f_min_hz: float = 5.0,
    f_max_hz: float = 80.0,
    n_points: int = 10,
    repeats: int = 3,
    pulse_torque_nm: float | None = None,
    sine_amp: float | None = None,
    sine_bias: float = 0.0,
) -> dict[str, Any]:
    """依托 Type 130 片上高速示波器执行电流环宽带阶跃 Bode 或机械/速度环步进正弦 Bode 扫频。"""
    _, pp_v = client.read_param("motor_pole_pairs")
    _, flux_v = client.read_param("motor_flux_wb")
    _, gear_v = client.read_param("load_trans_ratio")
    pp = int(pp_v)
    flux = float(flux_v)
    gear = float(gear_v)
    kt_out = max(1.5 * pp * flux * gear, 0.05)

    try:
        if loop == "current":
            # 阶跃瞬间临时屏蔽齿槽与库仑摩擦前馈，防止刚起步时 iq_ref 二次跳变干扰频响
            _, orig_cog = client.read_param("cogging_comp_gain")
            _, orig_fc = client.read_param("load_coulomb_friction")
            client.write_param("cogging_comp_gain", 0.0)
            client.write_param("load_coulomb_friction", 0.0)
            tau_step = (
                float(pulse_torque_nm) if pulse_torque_nm is not None else round(1.0 * kt_out, 3)
            )
            captures: list[list[dict[str, Any]]] = []
            rate_hz = 20000
            try:
                for _ in range(max(1, repeats)):
                    client.stop()
                    time.sleep(0.08)
                    client.scope_arm(trigger="on-run", decim=1, count=SCOPE_CAPACITY)
                    t0 = time.monotonic()
                    while time.monotonic() - t0 < 0.025:
                        client.send_control(1, tau_step)
                        time.sleep(0.002)
                    client.stop()
                    client.scope_wait_ready(timeout_s=2.0)
                    sc = client.scope_fetch()
                    rate_hz = int(sc["sample_rate_hz"])
                    captures.append(sc["samples"])
            finally:
                try:
                    client.write_param("cogging_comp_gain", float(orig_cog))
                    client.write_param("load_coulomb_friction", float(orig_fc))
                except Exception:
                    pass
            bode = compute_step_bode(captures, rate_hz)
            bode["recommended_notches"] = recommend_notch_from_bode(
                bode["points"], min_freq_hz=80.0, prominence_db=4.5
            )
            return {
                "loop": "current",
                "pulse_torque_nm": tau_step,
                "bode": bode,
                "passed": len(bode["points"]) >= 5,
            }

        # plant (vel / iq) 或 speed 步进正弦 + 片上 CMD 130 同步采集
        pts_count = max(4, min(24, n_points))
        freqs = [
            round(f_min_hz * ((f_max_hz / f_min_hz) ** (i / (pts_count - 1))), 2)
            for i in range(pts_count)
        ]
        amp = (
            float(sine_amp) if sine_amp is not None else (0.35 * kt_out if loop == "plant" else 1.5)
        )
        ctrl_mode = 1 if loop == "plant" else 2
        in_field = "iq_meas_a" if loop == "plant" else "iq_ref_a"
        out_field = "vel_rad_s"
        bode_pts: list[dict[str, float]] = []
        for freq in freqs:
            # 自动选择降采样率，使 384 点覆盖约 4 个完整激励周期
            decim = max(1, min(100, int(round(20000.0 / (96.0 * freq)))))
            win_s = (SCOPE_CAPACITY * decim) / 20000.0
            settle_s = max(0.15, 2.5 / freq)
            t_start = time.monotonic()
            armed = False
            while True:
                elapsed = time.monotonic() - t_start
                ref_val = sine_bias + amp * math.sin(2.0 * math.pi * freq * elapsed)
                client.send_control(ctrl_mode, ref_val)
                if not armed and elapsed >= settle_s:
                    client.scope_arm(trigger="immediate", decim=decim, count=SCOPE_CAPACITY)
                    armed = True
                if armed and elapsed >= settle_s + win_s + 0.03:
                    break
                time.sleep(0.002)
            client.scope_wait_ready(timeout_s=2.0)
            sc = client.scope_fetch()
            pt = analyze_stepped_sine_point(
                sc["samples"],
                int(sc["sample_rate_hz"]),
                freq,
                in_field=in_field,
                out_field=out_field,
            )
            bode_pts.append(pt)
        notches = recommend_notch_from_bode(bode_pts, min_freq_hz=15.0, prominence_db=4.0)
        return {
            "loop": loop,
            "amp": amp,
            "bias": sine_bias,
            "bode": {"points": bode_pts, "recommended_notches": notches},
            "passed": len(bode_pts) == len(freqs),
        }
    finally:
        try:
            client.stop()
        except Exception:
            pass


# ─────────────────────────── 高阶闭环验收套件 (OTG / MIT / DOB) ───────────────────────────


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


# ─────────────────────────── 内置离线仿真传输（供 check-offline 与单测） ───────────────────────────


class Mock5dAxisTransport:
    """纯内存 5D CAN-FD 模拟节点，完整支持 0xA55A 协议帧与合成齿槽纹波物理响应。"""

    def __init__(
        self,
        node: int = 7,
        uid: bytes = b"\xd9\x39\x58\x10\x08\x40\x52\x45\x19\x03\x48\x16",
        *,
        catalog: ParamCatalog | None = None,
        gear_ratio: float = 40.0,
    ) -> None:
        self.node = node
        self.uid = uid
        self.catalog = catalog or ParamCatalog()
        self.rx_queue: list[tuple[int, bytes]] = []
        self.state = 5  # IDLE
        self.mode = 0
        self.fault_bits = 0
        self.sensor_health = 0x07
        self.pos_rad = 0.0
        self.vel_rad_s = 0.0
        self.active_task = 0
        self.task_polls = 0
        self.sim_time_s = 0.0
        self.saved_count = 0
        self.stop_count = 0
        self.cancel_count = 0
        self.freeze_frame: bytes | None = None
        self.fail_task_id: int | None = None
        self.fast_max_cycles = 2650
        self.fast_sensor_cycles = 1350
        self.outer_max_cycles = 4200
        self.hw_check_completed = False
        self.hw_check_mask = 0
        self.dob_dist_nm = 0.0
        self.collision_hold_s = 0.0
        self.scope_state = 0
        self.scope_trig = 0
        self.scope_decim = 1
        self.scope_target = 0
        self.scope_samples: list[tuple[int, int, int, int, int, int, int, int]] = []
        self.params_raw: dict[int, int] = {}
        self._init_default_params(gear_ratio)

    def _init_default_params(self, gear_ratio: float) -> None:
        defaults = {
            "can_node_id": self.node,
            "motor_preset_id": self.node,
            "motor_pole_pairs": 14,
            "motor_rs_ohm": 0.55,
            "motor_ld_h": 0.000142,
            "motor_lq_h": 0.000142,
            "motor_flux_wb": 0.003814,
            "cogging_comp_gain": 1.0,
            "sensor_fusion_mode": 1,
            "joint_zero_offset_rad": 0.0,
            "current_bandwidth_hz": 1000.0,
            "current_limit_a": 7.0,
            "load_trans_ratio": gear_ratio,
            "load_inertia_eq": 0.018,
            "load_viscous_damping": 0.30,
            "load_coulomb_friction": 0.25,
        }
        for entry in self.catalog.entries:
            val: int | float = defaults.get(entry.field, 0 if entry.type_code != 2 else 0.0)
            self.params_raw[entry.param_id] = encode_param_bits(entry.type_code, val)

    def _get_float(self, name: str) -> float:
        e = self.catalog.resolve(name)
        return float(decode_param_bits(e.type_code, self.params_raw[e.param_id]))

    def _reply(self, msg_type: int, seq: int, payload: bytes) -> None:
        header = struct.pack(
            "<HBBBBHHIB", 0xA55A, 1, 0x10, self.node, 2, msg_type, seq, len(payload), 0
        )
        body = header + bytes([crc8(header)]) + payload
        body += struct.pack("<H", crc16(body))
        padded = next(n for n in (20, 24, 32, 48, 64) if n >= len(body))
        can_id = (3 << 26) | (0xEF << 16) | (2 << 8) | self.node
        self.rx_queue.append((can_id, body.ljust(padded, b"\x00")))

    def _pack_feedback(self, code: int, seq: int) -> bytes:
        valid = (1 << 1) | (1 << 3) | (1 << 4) | (1 << 7) | (1 << 9) | (1 << 10) | (1 << 11)
        out = bytearray(44)
        struct.pack_into("<HHI", out, 0, code, seq, self.fault_bits)
        struct.pack_into(
            "<4i",
            out,
            8,
            -0x80000000,
            int(round(self.pos_rad * 1000.0)),
            -0x80000000,
            int(round(self.vel_rad_s * 1000.0)),
        )
        struct.pack_into("<H", out, 24, valid)
        struct.pack_into(
            "<7h",
            out,
            26,
            2800,
            -32768,
            -32768,
            120,
            2850,
            150,
            max(-32767, min(32767, int(round(self.dob_dist_nm * 1000.0)))),
        )
        struct.pack_into("<4B", out, 40, self.node, self.state, self.mode, self.sensor_health)
        return bytes(out)

    def send(self, identifier: int, data: bytes) -> None:
        """解码主站请求帧并按 5D 固件协议生成对应回复帧。"""
        _, _, _, _, dst, msg_type, seq, length, _ = struct.unpack_from("<HBBBBHHIB", data)
        if dst != self.node:
            return
        payload = data[16 : 16 + length]
        if msg_type == MSG_GET_INFO:
            page = struct.unpack_from("<H", payload, 8)[0] if len(payload) == 12 else 0
            self._handle_get_info(seq, page)
        elif msg_type == MSG_GET_CAPS:
            self._reply(
                msg_type, seq, struct.pack("<I6H", 0x20001800, 0x000E, 64, 46, 4, 500, 5000)
            )
        elif msg_type == MSG_GET_STATE:
            self._reply(msg_type, seq, self._pack_feedback(0, seq))
        elif msg_type == MSG_STOP:
            self.stop_count += 1
            self.state = 5
            self.mode = 0
            self.vel_rad_s = 0.0
            self._reply(msg_type, seq, struct.pack("<HH", 0, 0))
        elif msg_type == MSG_CLEAR_FAULT:
            self.fault_bits = 0
            self.state = 5
            self._reply(msg_type, seq, struct.pack("<HH", 0, 0))
        elif msg_type == MSG_CONTROL:
            self._handle_control(seq, payload)
        elif msg_type == MSG_READ_PARAM:
            pid = struct.unpack_from("<H", payload, 0)[0]
            if pid in self.params_raw:
                entry = self.catalog.by_id[pid]
                self._reply(
                    msg_type,
                    seq,
                    struct.pack("<HHHBI", 0, 0, pid, entry.type_code, self.params_raw[pid]),
                )
            else:
                self._reply(msg_type, seq, struct.pack("<HH", 4, 0))
        elif msg_type == MSG_WRITE_PARAM:
            pid, _, raw_bits = struct.unpack_from("<HBI", payload, 0)
            if pid not in self.params_raw:
                self._reply(msg_type, seq, struct.pack("<HH", 4, 0))
            else:
                self.params_raw[pid] = raw_bits
                self._reply(msg_type, seq, struct.pack("<HH", 0, 0))
        elif msg_type == MSG_SAVE_PARAM:
            self.saved_count += 1
            self._reply(msg_type, seq, struct.pack("<HH", 0, 0))
        elif msg_type == MSG_RESTORE_DEFAULTS:
            self._init_default_params(self._get_float("load_trans_ratio"))
            self._reply(msg_type, seq, struct.pack("<HH", 0, 0))
        elif msg_type == MSG_FREEZE_FRAME:
            if self.freeze_frame is not None:
                rx_id = (3 << 26) | (0xEF << 16) | (2 << 8) | self.node
                self.rx_queue.append((rx_id, self.freeze_frame))
            else:
                self._reply(msg_type, seq, struct.pack("<HH", 8, 0))
        elif msg_type == MSG_DIAGNOSTICS:
            if len(payload) == 1 and payload[0] == 2:
                gear = self._get_float("load_trans_ratio")
                out_abs = self.pos_rad % (2.0 * math.pi)
                rep = struct.pack(
                    "<HH5f4H",
                    0,
                    self.sensor_health,
                    self.pos_rad * gear,
                    self.pos_rad,
                    out_abs,
                    0.0,
                    0.12,
                    2048,
                    2048,
                    int((self.pos_rad * gear % (2.0 * math.pi)) * 65536.0 / (2.0 * math.pi))
                    & 0xFFFF,
                    1,
                )
                self._reply(msg_type, seq, rep)
                return
            reset_peaks = len(payload) == 1 and payload[0] == 1
            rep = struct.pack(
                "<8HI6H3hHBBH",
                0,
                180,
                2150,
                2200,
                self.fast_max_cycles,
                3100,
                3250,
                self.outer_max_cycles,
                120000,
                0,
                self.hw_check_mask,
                1000,
                12,
                2800,
                45,
                920,
                910,
                915,
                18,
                1 if self.hw_check_completed else 0,
                1 if (self.hw_check_completed and self.hw_check_mask == 0xFF) else 0,
                self.fast_sensor_cycles,
            )
            if reset_peaks:
                self.fast_max_cycles = 2150
                self.outer_max_cycles = 3100
            self._reply(msg_type, seq, rep)
        elif msg_type == MSG_SCOPE:
            self._handle_scope(seq, payload)
        elif msg_type == MSG_CALIBRATION:
            self._handle_calibration(seq, payload[0], payload[1])

    def _handle_get_info(self, seq: int, page: int) -> None:
        rep = bytearray(32)
        if page == 0:
            rep[:12] = self.uid
            struct.pack_into(
                "<IHHIII", rep, 12, 0x59473236, 2, 3, 0x00010C03, 0x00020304, 0x12345678
            )
        elif page == 1:
            rep[:11] = b"YG-SIM-0007"
            struct.pack_into("<I4BII", rep, 16, 2, 1, self.node, 1, 1, 0x12345678, 0x53593549)
        else:
            struct.pack_into(
                "<8I",
                rep,
                0,
                0x04560100,
                7,
                0x000E08F0,
                14,
                0x08004000,
                0x18000,
                0x4000,
                0x0801F800,
            )
        self._reply(MSG_GET_INFO, seq, bytes(rep))

    def _fill_mock_scope(self) -> None:
        self.scope_samples = []
        rate_hz = max(1, 20000 // max(1, self.scope_decim))
        for i in range(self.scope_target):
            t = i / rate_hz
            iq_ref = 1000
            iq_meas = int(
                round(
                    1000.0 * (1.0 - math.exp(-t / 0.0004))
                    + 40.0 * math.sin(2.0 * math.pi * 120.0 * t)
                )
            )
            iq_cog = int(round(25.0 * math.sin(2.0 * math.pi * 240.0 * t)))
            self.scope_samples.append((iq_ref, iq_meas, 5, iq_cog, 500, 100 + i, 300, 15))
        self.scope_state = 3

    def _handle_scope(self, seq: int, payload: bytes) -> None:
        op = payload[0] if payload else 255
        if op == 1 and len(payload) == 8:
            if self.state == 4:
                self._reply(
                    MSG_SCOPE, seq, struct.pack("<HBBHHHH", 6, 0, 0, 1, 0, SCOPE_CAPACITY, 20000)
                )
                return
            _, trig, decim, count, _ = struct.unpack("<BBHHh", payload)
            self.scope_trig = trig
            self.scope_decim = max(1, decim)
            self.scope_target = min(SCOPE_CAPACITY, max(1, count))
            if trig == 0 or (trig == 1 and self.state == 6):
                self._fill_mock_scope()
            else:
                self.scope_samples = []
                self.scope_state = 1
        elif op == 3:
            self.scope_state = 0
            self.scope_samples = []
        elif op == 2 and len(payload) == 4:
            start_idx = struct.unpack_from("<H", payload, 1)[0]
            max_cnt = min(2, payload[3])
            chunk = self.scope_samples[start_idx : start_idx + max_cnt]
            out = bytearray(struct.pack("<HHBB", 0, start_idx, len(chunk), self.scope_state))
            for sample in chunk:
                out.extend(struct.pack("<8h", *sample))
            self._reply(MSG_SCOPE, seq, bytes(out))
            return
        elif op != 0:
            self._reply(MSG_SCOPE, seq, struct.pack("<HH", 4, 0))
            return
        rate_hz = 20000 // max(1, self.scope_decim)
        self._reply(
            MSG_SCOPE,
            seq,
            struct.pack(
                "<HBBHHHH",
                0,
                self.scope_state,
                self.scope_trig,
                self.scope_decim,
                len(self.scope_samples),
                SCOPE_CAPACITY,
                rate_hz,
            ),
        )

    def _handle_control(self, seq: int, payload: bytes) -> None:
        mode = payload[0]
        target = struct.unpack_from("<i", payload, 4)[0] * 1e-3
        if self.state == 8:
            self.sim_time_s += 0.005
            self._reply(MSG_CONTROL, seq, self._pack_feedback(5, seq))
            return
        self.state = 6
        self.mode = mode
        if self.scope_state == 1 and self.scope_trig in (1, 2):
            self._fill_mock_scope()
        self.sim_time_s += 0.005
        if mode == 2:
            # 模拟 24 槽齿槽速度纹波 + DOB 未建模摩擦扰动碰撞检测
            gain = self._get_float("cogging_comp_gain")
            gear = self._get_float("load_trans_ratio")
            f_cog = 24.0 * gear * abs(target) / (2.0 * math.pi)
            ripple_amp = 0.030 * abs(1.0 - 0.95 * gain)
            self.vel_rad_s = target + ripple_amp * math.sin(2.0 * math.pi * f_cog * self.sim_time_s)
            self.pos_rad += self.vel_rad_s * 0.005
            true_drag = (
                (0.26 + 0.32 * abs(target)) if gear >= 5.0 else (0.031 + 0.0001 * abs(target))
            )
            model_drag = self._get_float("load_coulomb_friction") + self._get_float(
                "load_viscous_damping"
            ) * abs(target)
            self.dob_dist_nm = max(0.0, true_drag - model_drag)
            thr = self._get_float("load_collision_effort_thr")
            hold_s = max(0.01, self._get_float("load_collision_hold_ms") * 1e-3)
            if thr > 0.0 and abs(self.dob_dist_nm) > thr:
                self.collision_hold_s += 0.005
                if self.collision_hold_s >= hold_s:
                    self.fault_bits = 1 << 16
                    self.state = 8
                    self.freeze_frame = FREEZE_FRAME_STRUCT.pack(
                        FREEZE_FRAME_MAGIC,
                        self.fault_bits,
                        self.fault_bits,
                        int(self.sim_time_s * 1000.0),
                        (3 << 8) | 2,
                        8192,
                        2800,
                        80,
                        -40,
                        -40,
                        0,
                        95,
                        10,
                        180,
                        320,
                        310,
                        32768,
                        32768,
                        32768,
                        0x0007,
                        self.pos_rad,
                        self.vel_rad_s,
                        45,
                        0,
                        0x13572468,
                    )
            else:
                self.collision_hold_s = 0.0
        elif mode == 3:
            # 模拟一阶无超调 OTG 位置跟踪
            err = target - self.pos_rad
            step = max(-1.5 * 0.005, min(1.5 * 0.005, err * 0.12))
            self.vel_rad_s = step / 0.005
            self.pos_rad += step
            self.dob_dist_nm = 0.02
        elif mode == 4:
            # 模拟 MIT 阻抗跟踪与 DOB 静差抑制（存在 0.25 Nm 未知静摩擦）
            mit_vel = struct.unpack_from("<h", payload, 8)[0] * 1e-2
            mit_kp = struct.unpack_from("<H", payload, 10)[0] * 1e-2
            dob_gain = self._get_float("load_dob_comp_gain")
            base_fc = 0.25 if self._get_float("load_trans_ratio") >= 5.0 else 0.031
            unmodeled_f = max(0.0, base_fc - self._get_float("load_coulomb_friction"))
            residual_f = unmodeled_f * max(0.0, 1.0 - dob_gain)
            self.dob_dist_nm = unmodeled_f
            eq_pos = target - (residual_f / max(mit_kp, 1.0))
            self.pos_rad += (eq_pos - self.pos_rad) * 0.22 + mit_vel * 0.005 * 0.15
            self.vel_rad_s = mit_vel
        self._reply(MSG_CONTROL, seq, self._pack_feedback(0, seq))

    def _handle_calibration(self, seq: int, op: int, kind: int) -> None:
        if op == 1:
            if kind == 7:  # SET_JOINT_ZERO 瞬时完成
                self.pos_rad = 0.0
                self.sensor_health |= 1 << 3
                self.active_task = 0
                self.state = 5
                self._reply(MSG_CALIBRATION, seq, struct.pack("<HHBB", 0, 0, 0, 100))
                return
            self.active_task = kind
            self.task_polls = 0
            self.state = 4
            self._reply(MSG_CALIBRATION, seq, struct.pack("<HHBB", 0, 0, kind, 0))
            return
        if op == 2:
            self.cancel_count += 1
            self.active_task = 0
            self.state = 5
            self._reply(MSG_CALIBRATION, seq, struct.pack("<HHBB", 0, 0, 0, 0))
            return
        if self.active_task != 0:
            self.task_polls += 1
            if self.fail_task_id == self.active_task and self.task_polls >= 2:
                self.fault_bits = 1 << 13
                self.state = 8
                self.active_task = 0
                self._reply(MSG_CALIBRATION, seq, struct.pack("<HHBB", 0, 0, 0, 0))
                return
            pct = min(100, self.task_polls * 50)
            if self.task_polls >= 2:
                if self.active_task == 8:
                    self.hw_check_completed = True
                    self.hw_check_mask = 0xFF
                self.active_task = 0
                self.state = 5
            self._reply(MSG_CALIBRATION, seq, struct.pack("<HHBB", 0, 0, self.active_task, pct))
            return
        self._reply(MSG_CALIBRATION, seq, struct.pack("<HHBB", 0, 0, 0, 100))

    def clock(self) -> float:
        """返回与控制步长精确同步的虚拟仿真时钟（秒）。"""
        return self.sim_time_s

    def receive(self, timeout_s: float) -> tuple[int, bytes] | None:
        """弹出下一帧已排队的仿真回包。"""
        _ = timeout_s
        return self.rx_queue.pop(0) if self.rx_queue else None


# ─────────────────────────── CLI 子命令编排 ───────────────────────────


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
    }
    return handlers[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
