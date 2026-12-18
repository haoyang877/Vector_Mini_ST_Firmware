"""纯 Python 5D 轴离线物理仿真总线桩（零硬件支持完整 CLI / Servo Studio / 单元测试）。"""

from __future__ import annotations

import math
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _rel in ("tools", "tools/ota"):
    _dir = str(ROOT / _rel)
    if _dir not in sys.path:
        sys.path.insert(0, _dir)

from upgrade_client import crc8, crc16  # noqa: E402

from .params import (  # noqa: E402
    ParamCatalog,
    decode_param_bits,
    encode_param_bits,
)
from .protocol import (  # noqa: E402
    FREEZE_FRAME_MAGIC,
    FREEZE_FRAME_STRUCT,
    MSG_CALIBRATION,
    MSG_CLEAR_FAULT,
    MSG_CONTROL,
    MSG_DIAGNOSTICS,
    MSG_FREEZE_FRAME,
    MSG_GET_CAPS,
    MSG_GET_INFO,
    MSG_GET_STATE,
    MSG_READ_PARAM,
    MSG_RESTORE_DEFAULTS,
    MSG_SAVE_PARAM,
    MSG_SCOPE,
    MSG_STOP,
    MSG_WRITE_PARAM,
    SCOPE_CAPACITY,
)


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
