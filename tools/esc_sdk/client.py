"""5D 通用电机驱动平台 CAN-FD 高层 RPC 客户端（零硬件强绑定，依赖注入 CanTransport）。"""

from __future__ import annotations

import math
import struct
import sys
import time
from pathlib import Path
from typing import Any, Callable

ROOT = Path(__file__).resolve().parents[2]
for _rel in ("tools", "tools/ota"):
    _dir = str(ROOT / _rel)
    if _dir not in sys.path:
        sys.path.insert(0, _dir)

from upgrade_client import CanTransport, decode_reply, encode_frames  # noqa: E402

from .params import (  # noqa: E402
    ParamCatalog,
    ParamEntry,
    decode_param_bits,
    encode_param_bits,
)
from .protocol import (  # noqa: E402
    FREEZE_FRAME_MAGIC,
    MSG_CALIBRATION,
    MSG_CLEAR_FAULT,
    MSG_CONTROL,
    MSG_DIAGNOSTICS,
    MSG_FREEZE_FRAME,
    MSG_GET_CAPS,
    MSG_GET_INFO,
    MSG_GET_STATE,
    MSG_OUTPUT_FEEDBACK,
    MSG_READ_PARAM,
    MSG_RENEW_MOTION,
    MSG_RESTORE_DEFAULTS,
    MSG_SAVE_PARAM,
    MSG_SCOPE,
    MSG_START,
    MSG_STOP,
    MSG_WRITE_PARAM,
    RESULT_NAMES,
    SCOPE_CAPACITY,
    SCOPE_STATE_NAMES,
    SCOPE_TRIGGER_MODES,
    TASK_SPECS,
    V5_STATE_SELECTOR,
    AxisStateSnapshot,
    decode_diagnostics_44b,
    decode_feedback_44b,
    decode_feedback_45b,
    decode_freeze_frame,
    format_version,
)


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
