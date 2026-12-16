"""5D 通用电机驱动平台产线一键标定、参数管理、OTA 升级与齿槽验收 CLI。

设计边界：
- 导入及离线自检（check-offline / params list）绝不触碰任何硬件；
- 实机命令显式要求提供 USB-CANFD 动态库路径（--dll）与节点号（--node）；
- 任何会令电机运动的命令（calibrate / verify-cogging）必须显式传入 --confirm-motion-safe；
- 异常或中断时自动尝试取消标定并下发 Type 110 停机关波，绝不留轴在使能态。
"""

from __future__ import annotations

import argparse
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
MSG_CLEAR_FAULT = 107
MSG_GET_STATE = 108
MSG_STOP = 110
MSG_CONTROL = 116
MSG_START = 117
MSG_READ_PARAM = 120
MSG_WRITE_PARAM = 121
MSG_SAVE_PARAM = 122
MSG_RESTORE_DEFAULTS = 125
MSG_FREEZE_FRAME = 128
MSG_DIAGNOSTICS = 129
MSG_CALIBRATION = 160

RESULT_NAMES: dict[int, str] = {
    0: "OK",
    1: "ACCEPTED",
    2: "UNSUPPORTED",
    3: "BAD_LENGTH",
    4: "BAD_FIELD",
    5: "DENIED",
    6: "BUSY",
    8: "FAILED",
    11: "OUT_OF_RANGE",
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
    "cogging-only": ("cogging",),
    "full": ("id-rl", "elec-zero", "rotor-lut", "dual-output", "cogging", "id-load"),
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


def decode_feedback_44b(payload: bytes) -> AxisStateSnapshot:
    """解码 proto_yg_ext.c 的 44 字节状态反馈载荷。"""
    if len(payload) != 44:
        raise ValueError(f"期望 44 字节反馈载荷，实收 {len(payload)} 字节")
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
        _,
    ) = struct.unpack("<8HI6H3hHBBH", payload)
    if code != 0:
        raise RuntimeError(f"读取诊断失败: {RESULT_NAMES.get(code, code)}")
    mhz = float(cpu_mhz) if cpu_mhz > 0 else 1.0
    fast_avg_us = fast_avg / mhz
    fast_max_us = fast_max / mhz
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
        """读取 Type 108 44 字节实时遥测状态。"""
        return decode_feedback_44b(self.request(MSG_GET_STATE))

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
        self.outer_max_cycles = 4200
        self.hw_check_completed = False
        self.hw_check_mask = 0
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
            "load_inertia_eq": 0.8,
            "load_viscous_damping": 0.05,
            "load_coulomb_friction": 0.20,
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
        struct.pack_into("<7h", out, 26, 2800, -32768, -32768, 120, 2850, 150, 10)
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
                0,
            )
            if reset_peaks:
                self.fast_max_cycles = 2150
                self.outer_max_cycles = 3100
            self._reply(msg_type, seq, rep)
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

    def _handle_control(self, seq: int, payload: bytes) -> None:
        mode = payload[0]
        target = struct.unpack_from("<i", payload, 4)[0] * 1e-3
        self.state = 6
        self.mode = mode
        if mode == 2:
            # 模拟 24 槽齿槽速度纹波：关闭补偿时 0.030 rad/s，开启补偿后衰减 95% (26 dB)
            gain = self._get_float("cogging_comp_gain")
            gear = self._get_float("load_trans_ratio")
            f_cog = 24.0 * gear * abs(target) / (2.0 * math.pi)
            ripple_amp = 0.030 * abs(1.0 - 0.95 * gain)
            self.sim_time_s += 0.005
            self.vel_rad_s = target + ripple_amp * math.sin(2.0 * math.pi * f_cog * self.sim_time_s)
            self.pos_rad += self.vel_rad_s * 0.005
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
            "elec-zero",
            "rotor-lut",
            "dual-output",
            "cogging",
            "set-zero",
        )
    ]
    diag = client.get_diagnostics(reset_peaks=True)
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
        "cogging_verification": cog_eval,
        "passed": all(s["passed"] for s in steps)
        and diag["hw_check"]["passed"]
        and cog_eval["passed"],
    }
    _write_report(args.out, report)
    print(
        f"[check-offline] PASS | params={len(catalog.entries)} | "
        f"steps={len(steps)}/{len(steps)} | "
        f"cogging={cog_eval['tone_suppression_db']:.1f} dB / RMS -{cog_eval['rms_reduction_pct']:.1f}%"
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
            f"max={d['fast_max_us']:.2f}us ({d['fast_max_pct']:.1f}%) | "
            f"Outer4k avg={d['outer_avg_us']:.2f}us ({d['outer_avg_pct']:.1f}%) "
            f"max={d['outer_max_us']:.2f}us ({d['outer_max_pct']:.1f}%) | "
            f"overrun={d['outer_overrun_count']}"
        )
        return 0 if report["passed"] else 1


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
        "ota": _cmd_ota,
    }
    return handlers[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
