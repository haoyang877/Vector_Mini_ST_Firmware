"""5D 通用电机驱动平台本地可视化 Web 调试台（5D Servo Studio）。

设计边界：
- 零第三方依赖（纯 Python 标准库 ThreadingHTTPServer + 单页离线 HTML/Canvas/SVG UI）；
- 复用 tools/commission_cli.py 的全部 5D 协议、参数字典、标定、示波器、Bode 与 OTA 逻辑；
- 默认仅绑定 127.0.0.1，启动时保持未连接；任何运动激励均需显式安全确认；
- 顶部急停（Spacebar）与服务退出时自动中止任务并下发 Type 110 关波停机；
- 内置离线仿真模式（MockAxisClient），零硬件即可完整调试与单元测试全部功能。
"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import json
import math
import os
import signal
import sys
import threading
import time
import webbrowser
from datetime import datetime, timezone
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable
from urllib.parse import parse_qs, urlparse

ROOT = Path(__file__).resolve().parents[1]
for _rel in ("tools", "tools/ota"):
    _d = str(ROOT / _rel)
    if _d not in sys.path:
        sys.path.insert(0, _d)

import commission_cli as cli  # noqa: E402
from controlcanfd import ControlCanFd  # noqa: E402
from upgrade_client import UpgradeClient, UpgradePackage  # noqa: E402

UI_HTML_PATH = Path(__file__).resolve().with_name("studio_ui.html")

TYPE_NAMES: dict[int, str] = {0: "u32", 1: "i32", 2: "f32"}

PARAM_GROUPS: dict[str, str] = {
    "0x01": "系统与通信",
    "0x02": "电机电磁本体",
    "0x03": "传感与限位",
    "0x04": "控制环与高阶 FOC",
    "0x05": "保护与看门狗",
    "0x06": "负载、陷波与 DOB",
}

PARAM_ENUMS: dict[str, list[dict[str, Any]]] = {
    "sensor_fusion_mode": [
        {"value": 0, "label": "0 · 单转子编码器"},
        {"value": 1, "label": "1 · 双编多圈融合"},
        {"value": 2, "label": "2 · 纯无感 (I/F + Ortega)"},
        {"value": 3, "label": "3 · 混合热备 (断线切无感)"},
    ],
    "pos_limit_enabled": [
        {"value": 0, "label": "0 · 关闭软限位"},
        {"value": 1, "label": "1 · 启用广义软限位"},
    ],
    "comm_timeout_action": [
        {"value": 0, "label": "0 · 自由滑行关波 (Freewheel)"},
        {"value": 1, "label": "1 · 低侧高阻尼制动 (推荐)"},
        {"value": 2, "label": "2 · 软斜坡停机"},
    ],
    "load_motion_kind": [
        {"value": 0, "label": "0 · 旋转关节 / 直驱 (rad)"},
        {"value": 1, "label": "1 · 直线丝杠 / 推杆 (m)"},
    ],
    "load_output_direction": [
        {"value": 1, "label": "+1 · 正向"},
        {"value": -1, "label": "-1 · 反向"},
    ],
}


def discover_dll_candidates() -> list[str]:
    """按环境变量、本仓与同级仓库 outputs 自动探测 ControlCANFD.dll（不写死绝对路径）。"""
    found: list[str] = []
    seen: set[str] = set()

    def _add(p: Path) -> None:
        if p.is_file():
            key = str(p.resolve())
            if key not in seen:
                seen.add(key)
                found.append(key)

    env_dll = os.environ.get("CONTROLCANFD_DLL")
    if env_dll:
        _add(Path(env_dll))

    search_roots = [ROOT / "outputs"]
    sibling = ROOT.parent / "Vector_Mini_ST_Firmware" / "outputs"
    if sibling.is_dir():
        search_roots.append(sibling)

    for base in search_roots:
        if not base.is_dir():
            continue
        for cand in sorted(base.rglob("ControlCANFD.dll")):
            _add(cand)
            if len(found) >= 6:
                return found
    return found


def discover_ota_packages() -> list[dict[str, Any]]:
    """自动扫描 outputs 下由构建脚手架生成的官方 OTA 升级包目录。"""
    pkgs: list[dict[str, Any]] = []
    out_dir = ROOT / "outputs"
    if not out_dir.is_dir():
        return pkgs
    for meta_path in sorted(out_dir.rglob("ota_pkg/package.json")):
        pkg_dir = meta_path.parent
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
            continue
        raw_ver = meta.get("image_version")
        ver_str = (
            cli.format_version(int(raw_ver))
            if isinstance(raw_ver, int)
            else str(meta.get("version_hex") or meta.get("version", ""))
        )
        raw_crc = str(meta.get("image_crc32", ""))
        crc_str = (
            f"0x{raw_crc.upper()}" if raw_crc and not raw_crc.lower().startswith("0x") else raw_crc
        )
        pkgs.append(
            {
                "dir": str(pkg_dir.resolve()),
                "label": str(pkg_dir.relative_to(ROOT).as_posix()),
                "target": meta.get("target", ""),
                "version": ver_str,
                "image_bytes": meta.get("image_bytes", 0),
                "image_crc32": crc_str,
                "default_can_bps": meta.get("default_can_bps", []),
            }
        )
    return pkgs


def _normalize_control_args(body: dict[str, Any]) -> tuple[int, dict[str, Any]]:
    mode_map = {"torque": 1, "speed": 2, "position": 3, "otg": 3, "mit": 4}
    raw_mode = body.get("mode", 1)
    if isinstance(raw_mode, str):
        key = raw_mode.strip().lower()
        mode = mode_map[key] if key in mode_map else int(key)
    else:
        mode = int(raw_mode)
    if mode not in (1, 2, 3, 4):
        raise ValueError(f"Unsupported control mode: {raw_mode}")
    return mode, {
        "value": float(body.get("value", 0.0)),
        "aux": float(body.get("aux", 0.0)),
        "kp": float(body.get("kp", 0.0)),
        "kd": float(body.get("kd", 0.0)),
        "tff": float(body.get("tff", 0.0)),
    }


class StudioSession:
    """线程安全的 5D 伺服调试会话（同时支持真实 CAN-FD 硬件与离线 MockAxisClient）。"""

    def __init__(self) -> None:
        self.catalog = cli.ParamCatalog()
        self._lock = threading.RLock()
        self._poll_stop = threading.Event()
        self._poll_thread: threading.Thread | None = None
        self._job_cancel = threading.Event()
        self._job_thread: threading.Thread | None = None

        self._connected = False
        self._mode = "disconnected"  # "disconnected" | "mock" | "hardware"
        self._conn_cfg: dict[str, Any] = {}
        self._bus: Any = None
        self._mock: cli.Mock5dAxisTransport | None = None
        self._client: cli.Platform5dClient | None = None
        self._identity: dict[str, Any] | None = None
        self._caps: dict[str, Any] | None = None

        self._motion_armed = False
        self._active_ctrl: dict[str, Any] | None = None
        self._generator: dict[str, Any] | None = None
        self._last_state: dict[str, Any] | None = None
        self._last_diag: dict[str, Any] | None = None
        self._last_scope: dict[str, Any] | None = None
        self._last_bode: dict[str, Any] | None = None
        self._last_freeze: dict[str, Any] | None = None
        self._telemetry_ring: collections.deque[dict[str, Any]] = collections.deque(maxlen=1200)
        self._events: collections.deque[dict[str, Any]] = collections.deque(maxlen=200)
        self._t0 = time.monotonic()
        self._discovery_cache: dict[str, Any] = {
            "dlls": discover_dll_candidates(),
            "ota_packages": discover_ota_packages(),
        }
        self._event("info", "SYS", "5D Servo Studio 会话已就绪（默认未连接，安全锁已锁定）")

        self._job: dict[str, Any] = {
            "running": False,
            "kind": "",
            "stage": "",
            "progress_pct": 0,
            "logs": [],
            "result": None,
            "error": None,
            "started_at": None,
            "finished_at": None,
        }

    # ─────────────────────────── 连接管理 ───────────────────────────

    def connect(
        self,
        *,
        mode: str = "mock",
        dll: str = "",
        device: int = 0,
        channel: int = 1,
        arb_bps: int = 500_000,
        data_bps: int = 2_000_000,
        node: int = 1,
        gear_ratio: float = 1.0,
    ) -> dict[str, Any]:
        """建立实机 CAN-FD 或离线 Mock 会话并探测设备身份与初始遥测。"""
        self.disconnect()
        with self._lock:
            if mode == "mock":
                mock = cli.Mock5dAxisTransport(
                    node=int(node), catalog=self.catalog, gear_ratio=float(gear_ratio)
                )
                client = cli.Platform5dClient(mock, int(node), catalog=self.catalog)
                bus: Any = mock
            elif mode == "hardware":
                dll_path = Path(dll) if dll else None
                if dll_path is None or not dll_path.is_file():
                    cands = discover_dll_candidates()
                    if not cands:
                        raise FileNotFoundError(
                            "未找到 ControlCANFD.dll，请在连接栏填写路径或设置 CONTROLCANFD_DLL"
                        )
                    dll_path = Path(cands[0])
                if hasattr(os, "add_dll_directory"):
                    os.add_dll_directory(str(dll_path.parent))
                bus = ControlCanFd(
                    dll_path,
                    device_index=int(device),
                    channel_index=int(channel),
                    nominal_bps=int(arb_bps),
                    data_bps=int(data_bps),
                )
                bus.__enter__()
                mock = None
                client = cli.Platform5dClient(bus, int(node), catalog=self.catalog)
                dll = str(dll_path)
            else:
                raise ValueError(f"Unsupported mode: {mode}")

            try:
                info = client.identify()
                caps = client.get_caps()
                state = client.get_state()
                diag = client.get_diagnostics(reset_peaks=False)
            except Exception:
                if mode == "hardware" and hasattr(bus, "__exit__"):
                    try:
                        bus.__exit__(None, None, None)
                    except Exception:
                        pass
                raise

            self._bus = bus
            self._mock = mock
            self._client = client
            self._connected = True
            self._mode = mode
            self._conn_cfg = {
                "mode": mode,
                "dll": dll,
                "device": int(device),
                "channel": int(channel),
                "arb_bps": int(arb_bps),
                "data_bps": int(data_bps),
                "node": int(node),
                "gear_ratio": float(gear_ratio),
            }
            self._identity = {k: v for k, v in info.items() if k != "uid_bytes"}
            self._identity["_uid_bytes_hex"] = info["uid_bytes"].hex()
            self._caps = caps
            self._last_state = state.to_dict()
            self._last_diag = diag
            self._active_ctrl = None
            self._generator = None
            self._motion_armed = False
            self._telemetry_ring.clear()
            self._t0 = time.monotonic()
            self._record_telemetry(state)
            self._event(
                "ok",
                "CONN",
                f"已连接 {mode.upper()} Node {info['node']} | ver={info['app_version']} | "
                f"CRC32={info['image_crc32']} | Vbus={state.vbus_v}V",
            )

            self._poll_stop.clear()
            self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
            self._poll_thread.start()
            return self.get_status()

    def disconnect(self) -> dict[str, Any]:
        """安全关波停机并断开底层总线。"""
        self._job_cancel.set()
        self._poll_stop.set()
        if self._poll_thread is not None and self._poll_thread.is_alive():
            self._poll_thread.join(timeout=1.5)
        self._poll_thread = None

        with self._lock:
            was_connected = self._connected
            self._active_ctrl = None
            self._generator = None
            self._motion_armed = False
            if self._client is not None:
                try:
                    self._client.stop()
                except Exception:
                    pass
            if (
                self._mode == "hardware"
                and self._bus is not None
                and hasattr(self._bus, "__exit__")
            ):
                try:
                    self._bus.__exit__(None, None, None)
                except Exception:
                    pass
            self._bus = None
            self._mock = None
            self._client = None
            self._connected = False
            self._mode = "disconnected"
            self._identity = None
            self._caps = None
            self._last_state = None
            self._last_diag = None
            if was_connected:
                self._event("warn", "CONN", "已安全关波并断开总线连接")
        return self.get_status()

    def _event(self, level: str, tag: str, msg: str) -> None:
        self._events.append(
            {
                "ts": datetime.now().strftime("%H:%M:%S.%f")[:-3],
                "level": level,
                "tag": tag,
                "msg": msg,
            }
        )

    def scan_bus(
        self,
        *,
        mode: str = "hardware",
        dll: str = "",
        device: int = 0,
        channel: int = 0,
        arb_bps: int = 1_000_000,
        data_bps: int = 5_000_000,
        start_node: int = 1,
        end_node: int = 16,
    ) -> dict[str, Any]:
        """快速扫描 CAN-FD 总线在线 5D 节点（Mock 模式返回模拟双节点）。"""
        s_node = max(1, min(127, int(start_node)))
        e_node = max(s_node, min(127, int(end_node)))
        if mode == "mock":
            nodes = [
                {
                    "node": 1,
                    "app_version": "1.8.3",
                    "image_crc32": "0x67946EA1",
                    "sn": "G431-SIM-01",
                    "boot_state": 1,
                    "hint": "STM32G431 直驱预设",
                },
                {
                    "node": 7,
                    "app_version": "1.12.3",
                    "image_crc32": "0xB7E10061",
                    "sn": "YG-SIM-0007",
                    "boot_state": 1,
                    "hint": "AT32F456 Yaw 关节预设",
                },
            ]
            self._event("info", "SCAN", f"离线仿真扫描完成，发现 {len(nodes)} 个模拟节点")
            return {"mode": "mock", "scanned": [s_node, e_node], "nodes": nodes}

        found: list[dict[str, Any]] = []
        with self._lock:
            reuse = (
                self._connected
                and self._mode == "hardware"
                and self._bus is not None
                and self._conn_cfg.get("channel") == int(channel)
                and self._conn_cfg.get("arb_bps") == int(arb_bps)
                and self._conn_cfg.get("data_bps") == int(data_bps)
            )
            temp_bus: ControlCanFd | None = None
            bus = self._bus
            if not reuse:
                dll_path = Path(dll) if dll else None
                if dll_path is None or not dll_path.is_file():
                    cands = self._discovery_cache.get("dlls") or discover_dll_candidates()
                    if not cands:
                        raise FileNotFoundError("未找到 ControlCANFD.dll，无法扫描 CAN-FD 总线")
                    dll_path = Path(cands[0])
                if hasattr(os, "add_dll_directory"):
                    os.add_dll_directory(str(dll_path.parent))
                temp_bus = ControlCanFd(
                    dll_path,
                    device_index=int(device),
                    channel_index=int(channel),
                    nominal_bps=int(arb_bps),
                    data_bps=int(data_bps),
                )
                temp_bus.__enter__()
                bus = temp_bus

            try:
                for nid in range(s_node, e_node + 1):
                    probe = cli.Platform5dClient(
                        bus, nid, catalog=self.catalog, retries=1, default_timeout_s=0.045
                    )
                    try:
                        info = probe.identify()
                        found.append(
                            {
                                "node": info["node"],
                                "app_version": info["app_version"],
                                "image_crc32": info["image_crc32"],
                                "sn": info.get("sn", ""),
                                "uid_hex": info["uid_hex"],
                                "boot_state": info["boot_state"],
                            }
                        )
                    except Exception:
                        continue
            finally:
                if temp_bus is not None:
                    try:
                        temp_bus.__exit__(None, None, None)
                    except Exception:
                        pass

        self._event(
            "ok" if found else "warn",
            "SCAN",
            f"CAN-FD ch{channel} ({arb_bps // 1000}K/{data_bps // 1000000}M) 扫描 {s_node}..{e_node}：发现 {len(found)} 个节点",
        )
        return {"mode": "hardware", "scanned": [s_node, e_node], "nodes": found}

    def _require_client(self) -> cli.Platform5dClient:
        if not self._connected or self._client is None:
            raise RuntimeError("设备未连接，请先在顶部连接栏连接实机或启动离线仿真")
        return self._client

    def _record_telemetry(self, snap: cli.AxisStateSnapshot) -> None:
        ctrl = self._active_ctrl if self._motion_armed else None
        ref_pos: float | None = None
        ref_vel: float | None = None
        ref_trq: float | None = None
        if ctrl is not None:
            m = int(ctrl["mode"])
            if m == 1:
                ref_trq = round(float(ctrl["value"]), 4)
            elif m == 2:
                ref_vel = round(float(ctrl["value"]), 4)
            elif m == 3:
                ref_pos = round(float(ctrl["value"]), 4)
            elif m == 4:
                ref_pos = round(float(ctrl["value"]), 4)
                ref_vel = round(float(ctrl["aux"]), 4)
        self._telemetry_ring.append(
            {
                "t": round(time.monotonic() - self._t0, 3),
                "pos": snap.joint_pos_rad,
                "vel": snap.joint_vel_rad_s,
                "iq": snap.iq_a,
                "vbus": snap.vbus_v,
                "trq": snap.torque_est_nm,
                "dist": snap.dist_effort_est,
                "ref_pos": ref_pos,
                "ref_vel": ref_vel,
                "ref_trq": ref_trq,
                "state": snap.state,
                "state_name": cli.STATE_NAMES.get(snap.state, f"STATE_{snap.state}"),
                "fault_bits": snap.fault_bits,
            }
        )

    def _eval_generator(self) -> dict[str, Any] | None:
        g = self._generator
        if g is None:
            return None
        dt = time.monotonic() - float(g["t0"])
        phase = 2.0 * math.pi * float(g["freq_hz"]) * dt
        wave = str(g["wave"])
        amp = float(g["amp"])
        offset = float(g["offset"])
        if wave == "square":
            val = offset + (amp if math.sin(phase) >= 0.0 else -amp)
            aux = 0.0
        elif wave == "triangle":
            val = offset + (2.0 * amp / math.pi) * math.asin(math.sin(phase))
            aux = 0.0
        else:
            val = offset + amp * math.sin(phase)
            aux = (
                amp * 2.0 * math.pi * float(g["freq_hz"]) * math.cos(phase)
                if g["mode"] == 4
                else 0.0
            )
        return {
            "mode": int(g["mode"]),
            "value": round(val, 4),
            "aux": round(aux, 4),
            "kp": float(g["kp"]),
            "kd": float(g["kd"]),
            "tff": float(g["tff"]),
        }

    def _poll_loop(self) -> None:
        while not self._poll_stop.is_set():
            if not self._connected or self._job["running"]:
                time.sleep(0.05)
                continue
            try:
                with self._lock:
                    if not self._connected or self._client is None or self._job["running"]:
                        continue
                    if self._generator is not None and self._motion_armed:
                        self._active_ctrl = self._eval_generator()
                    ctrl = self._active_ctrl
                    if ctrl is not None and self._motion_armed:
                        snap = self._client.send_control(
                            ctrl["mode"],
                            ctrl["value"],
                            mit_vel=ctrl["aux"],
                            mit_kp=ctrl["kp"],
                            mit_kd=ctrl["kd"],
                            mit_tff=ctrl["tff"],
                        )
                        if snap.fault_bits != 0:
                            self._active_ctrl = None
                            self._generator = None
                            self._event(
                                "err",
                                "FAULT",
                                f"运行期触发故障 0x{snap.fault_bits:08X}，已中止下发",
                            )
                    else:
                        snap = self._client.get_state()
                    self._last_state = snap.to_dict()
                    self._record_telemetry(snap)
            except Exception:
                # 通信抖动不杀死后台轮询线程，等待下一周期重试
                pass
            time.sleep(0.05)

    # ─────────────────────────── 状态与急停控制 ───────────────────────────

    def set_motion_armed(self, armed: bool) -> dict[str, Any]:
        with self._lock:
            self._motion_armed = bool(armed)
            if not self._motion_armed:
                self._active_ctrl = None
                self._generator = None
                if self._client is not None and not self._job["running"]:
                    try:
                        self._client.stop()
                    except Exception:
                        pass
                self._event("info", "SAFE", "运动安全锁已上锁并关波")
            else:
                self._event("warn", "SAFE", "运动安全锁已解锁，允许下发控制指令")
        return self.get_status()

    def estop(self) -> dict[str, Any]:
        """最高优先级急停：取消在途任务、清除持续控制目标并立即下发 Type 110 关波。"""
        self._job_cancel.set()
        with self._lock:
            self._active_ctrl = None
            self._generator = None
            self._motion_armed = False
            if self._client is not None:
                try:
                    self._client.calibration_rpc(2, 0)
                except Exception:
                    pass
                try:
                    self._client.stop()
                    snap = self._client.get_state()
                    self._last_state = snap.to_dict()
                    self._record_telemetry(snap)
                except Exception:
                    pass
            self._event("err", "ESTOP", "急停已触发：已中止任务并下发 Type 110 关波")
        return self.get_status()

    def clear_fault(self) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("存在运行中的任务，请先等待结束或点击急停")
            client.clear_fault()
            snap = client.get_state()
            self._last_state = snap.to_dict()
            self._record_telemetry(snap)
            return self._last_state

    def set_control(self, body: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("当前有标定/扫频/OTA 任务运行中，禁止并发下发运动指令")
            if body.get("stop"):
                self._active_ctrl = None
                self._generator = None
                client.stop()
                snap = client.get_state()
                self._last_state = snap.to_dict()
                self._record_telemetry(snap)
                self._event("info", "CTRL", "停止输出，回退 IDLE")
                return {"active": False, "state": self._last_state}

            if not (self._motion_armed or bool(body.get("confirm_motion_safe"))):
                raise RuntimeError("运动安全锁未解锁：请先打开顶部「允许运动」开关")
            self._motion_armed = True
            self._generator = None
            mode, args = _normalize_control_args(body)
            self._active_ctrl = {"mode": mode, **args}
            snap = client.send_control(
                mode,
                args["value"],
                mit_vel=args["aux"],
                mit_kp=args["kp"],
                mit_kd=args["kd"],
                mit_tff=args["tff"],
            )
            self._last_state = snap.to_dict()
            self._record_telemetry(snap)
            if not body.get("silent"):
                self._event("info", "CTRL", f"下发控制 Mode {mode} = {args['value']}")
            return {"active": True, "control": self._active_ctrl, "state": self._last_state}

    def set_generator(self, body: dict[str, Any]) -> dict[str, Any]:
        """启停 20 Hz 周期波形激励发生器（方波阶跃 / 正弦 / 三角），便于实时调 PID。"""
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中禁止启动波形激励")
            if body.get("stop") or not body.get("enabled", True):
                self._generator = None
                self._active_ctrl = None
                client.stop()
                snap = client.get_state()
                self._last_state = snap.to_dict()
                self._record_telemetry(snap)
                self._event("info", "GEN", "波形激励器已停止并回 IDLE")
                return {"enabled": False, "generator": None}

            if not (self._motion_armed or bool(body.get("confirm_motion_safe"))):
                raise RuntimeError("运动安全锁未解锁：请先打开顶部「允许运动」开关")
            self._motion_armed = True
            mode, args = _normalize_control_args(body)
            wave = str(body.get("wave", "square")).strip().lower()
            if wave not in ("sine", "square", "triangle"):
                raise ValueError(f"不支持的激励波形: {wave}")
            freq_hz = max(0.05, min(5.0, float(body.get("freq_hz", 0.5))))
            amp = float(body.get("amp", 1.0))
            offset = float(body.get("offset", 0.0))
            self._generator = {
                "enabled": True,
                "mode": mode,
                "wave": wave,
                "offset": offset,
                "amp": amp,
                "freq_hz": freq_hz,
                "kp": args["kp"],
                "kd": args["kd"],
                "tff": args["tff"],
                "t0": time.monotonic(),
            }
            self._active_ctrl = self._eval_generator()
            assert self._active_ctrl is not None
            snap = client.send_control(
                self._active_ctrl["mode"],
                self._active_ctrl["value"],
                mit_vel=self._active_ctrl["aux"],
                mit_kp=self._active_ctrl["kp"],
                mit_kd=self._active_ctrl["kd"],
                mit_tff=self._active_ctrl["tff"],
            )
            self._last_state = snap.to_dict()
            self._record_telemetry(snap)
            self._event(
                "ok",
                "GEN",
                f"启动激励器：{wave.upper()} Mode {mode} | 偏置={offset} 幅值=±{amp} 频率={freq_hz}Hz",
            )
            return {
                "enabled": True,
                "generator": {k: v for k, v in self._generator.items() if k != "t0"},
            }

    def get_telemetry_full(self) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._telemetry_ring)

    def refresh_discovery(self) -> dict[str, Any]:
        with self._lock:
            self._discovery_cache = {
                "dlls": discover_dll_candidates(),
                "ota_packages": discover_ota_packages(),
            }
            return self._discovery_cache

    def get_status(self, *, light: bool = False) -> dict[str, Any]:
        with self._lock:
            identity_pub = (
                {k: v for k, v in self._identity.items() if not k.startswith("_")}
                if self._identity
                else None
            )
            base: dict[str, Any] = {
                "connected": self._connected,
                "mode": self._mode,
                "motion_armed": self._motion_armed,
                "active_control": dict(self._active_ctrl) if self._active_ctrl else None,
                "generator": (
                    {k: v for k, v in self._generator.items() if k != "t0"}
                    if self._generator
                    else None
                ),
                "identity": identity_pub,
                "state": self._last_state,
                "diag": self._last_diag,
                "job": {
                    **self._job,
                    "logs": list(self._job["logs"][-80:]),
                },
                "telemetry_tail": list(self._telemetry_ring)[-240:],
                "events": list(self._events)[-60:],
            }
            if light:
                return base
            base.update(
                {
                    "connection": dict(self._conn_cfg),
                    "caps": self._caps,
                    "discovery": self._discovery_cache,
                    "suites": {k: list(v) for k, v in cli.CALIB_SUITES.items()},
                    "tasks": [
                        {
                            "name": name,
                            "task_id": spec[0],
                            "needs_motion": spec[1],
                            "timeout_s": spec[2],
                            "description": spec[3],
                        }
                        for name, spec in cli.TASK_SPECS.items()
                    ],
                }
            )
            return base

    # ─────────────────────────── 5D 参数中心 ───────────────────────────

    def list_params(self) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可批量读取参数")
            items: list[dict[str, Any]] = []
            for entry in self.catalog.entries:
                _, val = client.read_param(entry.param_id)
                prefix = f"0x{(entry.param_id >> 8) & 0xFF:02X}"
                items.append(
                    {
                        "id": entry.param_id,
                        "id_hex": f"0x{entry.param_id:04X}",
                        "group": prefix,
                        "group_name": PARAM_GROUPS.get(prefix, "其他"),
                        "field": entry.field,
                        "type": TYPE_NAMES.get(entry.type_code, "u32"),
                        "perm": entry.permission,
                        "unit": entry.unit,
                        "description": entry.description,
                        "value": round(val, 6) if isinstance(val, float) else val,
                        "enum_options": PARAM_ENUMS.get(entry.field),
                    }
                )
            return {"count": len(items), "params": items}

    def write_param(self, key: str | int, value: Any) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可写参数")
            entry = self.catalog.resolve(key)
            client.write_param(entry.param_id, value)
            _, readback = client.read_param(entry.param_id)
            out_val = round(readback, 6) if isinstance(readback, float) else readback
            self._event("info", "PARAM", f"写 RAM: {entry.field} = {out_val}")
            return {
                "id_hex": f"0x{entry.param_id:04X}",
                "field": entry.field,
                "value": out_val,
            }

    def batch_write_params(
        self, items: list[dict[str, Any]], *, save: bool = False
    ) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可批量写参数")
            written: list[dict[str, Any]] = []
            for item in items:
                entry = self.catalog.resolve(item["key"])
                client.write_param(entry.param_id, item["value"])
                _, rb = client.read_param(entry.param_id)
                written.append(
                    {
                        "field": entry.field,
                        "value": round(rb, 6) if isinstance(rb, float) else rb,
                    }
                )
            if save:
                self._active_ctrl = None
                self._generator = None
                client.stop()
                client.save_params()
            self._event(
                "ok",
                "PARAM",
                f"批量写入 {len(written)} 项参数"
                + (" 并已落盘 Flash Page B" if save else " (RAM)"),
            )
            return {"written": written, "count": len(written), "saved": save}

    def save_params(self) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可保存 Flash")
            self._active_ctrl = None
            self._generator = None
            client.stop()
            client.save_params()
            self._event("ok", "FLASH", "已将全部 RAM 参数写入 Flash Page B")
            return {"saved": True}

    def restore_defaults(self) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可恢复默认参数")
            self._active_ctrl = None
            self._generator = None
            client.stop()
            client.restore_defaults()
            self._event("warn", "FLASH", "已恢复默认参数（保留 Page A 出厂标定）")
            return {"restored": True}

    def import_params(self, mapping: dict[str, Any], *, save: bool = False) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可导入参数")
            updated: list[str] = []
            skipped: list[dict[str, str]] = []
            for key, val in mapping.items():
                try:
                    entry = self.catalog.resolve(key)
                    client.write_param(entry.param_id, val)
                    updated.append(entry.field)
                except Exception as exc:
                    skipped.append({"key": str(key), "reason": str(exc)})
            if save:
                client.stop()
                client.save_params()
            return {"updated": len(updated), "skipped": skipped, "saved": save}

    # ─────────────────────────── 诊断与黑匣子 ───────────────────────────

    def get_diagnostics(self, *, reset_peaks: bool = False) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                return self._last_diag or {}
            diag = client.get_diagnostics(reset_peaks=reset_peaks)
            self._last_diag = diag
            return diag

    def read_freeze_frame(self) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可读取黑匣子")
            ff = client.read_freeze_frame()
            self._last_freeze = ff
            return {"available": ff is not None, "freeze_frame": ff}

    # ─────────────────────────── 异步长耗时任务引擎 ───────────────────────────

    def _log_job(self, text: str) -> None:
        stamp = datetime.now().strftime("%H:%M:%S")
        self._job["logs"].append(f"[{stamp}] {text}")
        if len(self._job["logs"]) > 200:
            self._job["logs"] = self._job["logs"][-200:]

    def _start_job(
        self,
        kind: str,
        worker: Callable[[cli.Platform5dClient], dict[str, Any]],
        *,
        require_motion: bool = False,
        confirm_motion_safe: bool = False,
    ) -> dict[str, Any]:
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError(f"任务 {self._job['kind']} 正在运行，请等待完成或点击急停")
            if require_motion and not (self._motion_armed or confirm_motion_safe):
                raise RuntimeError("该操作会驱动电机运动：请先打开顶部「允许运动」开关")
            if require_motion and confirm_motion_safe:
                self._motion_armed = True

            self._active_ctrl = None
            self._generator = None
            self._job_cancel.clear()
            self._job = {
                "running": True,
                "kind": kind,
                "stage": "启动中...",
                "progress_pct": 0,
                "logs": [],
                "result": None,
                "error": None,
                "started_at": datetime.now(timezone.utc).isoformat(),
                "finished_at": None,
            }
            self._log_job(f"启动任务: {kind}")
            self._event("info", "JOB", f"启动异步任务: {kind}")

        def _run() -> None:
            try:
                res = worker(client)
                self._job["result"] = res
                self._job["progress_pct"] = 100
                self._job["stage"] = "完成"
                self._log_job(f"任务完成: {kind}")
                self._event("ok", "JOB", f"任务完成: {kind}")
            except Exception as exc:
                self._job["error"] = str(exc)
                self._job["stage"] = f"失败: {exc}"
                self._log_job(f"任务异常: {exc}")
                self._event("err", "JOB", f"任务失败 [{kind}]: {exc}")
                try:
                    client.calibration_rpc(2, 0)
                except Exception:
                    pass
                try:
                    client.stop()
                except Exception:
                    pass
            finally:
                try:
                    snap = client.get_state()
                    self._last_state = snap.to_dict()
                    self._record_telemetry(snap)
                    self._last_diag = client.get_diagnostics(reset_peaks=False)
                except Exception:
                    pass
                self._job["running"] = False
                self._job["finished_at"] = datetime.now(timezone.utc).isoformat()

        self._job_thread = threading.Thread(target=_run, daemon=True)
        self._job_thread.start()
        return self.get_status()["job"]

    def start_self_test(self, *, clear_fault: bool = True) -> dict[str, Any]:
        def _worker(client: cli.Platform5dClient) -> dict[str, Any]:
            if clear_fault:
                client.clear_fault()
            self._job["stage"] = "执行首板 8 项安全自检..."
            step = client.run_commissioning_task(
                "self-test", poll_interval_s=0.0 if self._mode == "mock" else 0.05
            )
            diag = client.get_diagnostics(reset_peaks=False)
            self._last_diag = diag
            return {"step": step, "hw_check": diag["hw_check"], "passed": bool(step["passed"])}

        return self._start_job("self-test", _worker, require_motion=False)

    def start_calibrate(
        self,
        *,
        suite: str | None = None,
        tasks: list[str] | None = None,
        clear_fault: bool = True,
        save_params: bool = False,
        confirm_motion_safe: bool = False,
    ) -> dict[str, Any]:
        seq = list(tasks) if tasks else list(cli.CALIB_SUITES[suite or "direct-drive"])
        if not seq:
            raise ValueError("标定任务序列不能为空")
        for t in seq:
            if t not in cli.TASK_SPECS:
                raise ValueError(f"未知标定任务: {t}")
        needs_motion = any(cli.TASK_SPECS[t][1] for t in seq)

        def _worker(client: cli.Platform5dClient) -> dict[str, Any]:
            if clear_fault:
                client.clear_fault()
            results: list[dict[str, Any]] = []
            total = len(seq)
            for idx, task_name in enumerate(seq):
                if self._job_cancel.is_set():
                    raise RuntimeError("用户已中止标定序列")
                task_id, _, limit_s, desc = cli.TASK_SPECS[task_name]
                self._job["stage"] = f"({idx + 1}/{total}) 执行 {task_name}: {desc}"
                self._log_job(f"开始子任务 {idx + 1}/{total}: {task_name}")
                t0 = time.monotonic()
                code, active_task, _ = client.calibration_rpc(1, task_id)
                if code != 0:
                    raise RuntimeError(
                        f"启动 {task_name} 被拒绝: {cli.RESULT_NAMES.get(code, code)}"
                    )
                seen_active = active_task == task_id
                while True:
                    if self._job_cancel.is_set():
                        client.calibration_rpc(2, task_id)
                        raise RuntimeError("用户已急停中止标定")
                    if time.monotonic() - t0 > limit_s:
                        client.calibration_rpc(2, task_id)
                        raise TimeoutError(f"标定任务 {task_name} 超时 ({limit_s:.1f}s)")
                    _, active_task, sub_pct = client.calibration_rpc(0, task_id)
                    fb = client.get_state()
                    if active_task == task_id or fb.state == 4:
                        seen_active = True
                    self._job["progress_pct"] = int(((idx + sub_pct / 100.0) / total) * 100)
                    if fb.state == 8 or fb.fault_bits != 0:
                        raise RuntimeError(
                            f"标定子任务 {task_name} 触发故障: fault=0x{fb.fault_bits:08X}"
                        )
                    if (
                        fb.state == 5
                        and active_task == 0
                        and (seen_active or task_name == "set-zero")
                    ):
                        results.append(
                            {
                                "task": task_name,
                                "task_id": task_id,
                                "description": desc,
                                "elapsed_s": round(time.monotonic() - t0, 2),
                                "progress_pct": 100,
                                "fault_bits": f"0x{fb.fault_bits:08X}",
                                "passed": True,
                            }
                        )
                        self._log_job(f"子任务 {task_name} PASS ({results[-1]['elapsed_s']}s)")
                        break
                    if self._mode != "mock":
                        time.sleep(0.08)
            if save_params:
                client.save_params()
                self._log_job("已落盘 Page B 参数")
            return {"tasks": seq, "steps": results, "passed": all(r["passed"] for r in results)}

        return self._start_job(
            "calibrate",
            _worker,
            require_motion=needs_motion,
            confirm_motion_safe=confirm_motion_safe,
        )

    def start_verify_cogging(
        self,
        *,
        speed: float = 0.25,
        cogging_order: int = 24,
        settle_s: float = 0.8,
        measure_s: float = 2.0,
        min_tone_db: float = 8.0,
        min_rms_pct: float = 10.0,
        confirm_motion_safe: bool = False,
    ) -> dict[str, Any]:
        def _worker(client: cli.Platform5dClient) -> dict[str, Any]:
            self._job["stage"] = f"齿槽闭环对比验收 ({cogging_order} 阶 @ {speed} rad/s)"
            res = cli.run_cogging_verification(
                client,
                speed_rad_s=speed,
                settle_s=0.3 if self._mode == "mock" else settle_s,
                measure_s=0.8 if self._mode == "mock" else measure_s,
                sample_interval_s=0.0 if self._mode == "mock" else 0.01,
                cogging_order=cogging_order,
                min_tone_db=min_tone_db,
                min_rms_reduction_pct=min_rms_pct,
                clock=self._mock.clock if self._mock else time.monotonic,
            )
            self._log_job(
                f"齿槽抑制 {res['tone_suppression_db']:.1f} dB / RMS -{res['rms_reduction_pct']:.1f}%"
            )
            return res

        return self._start_job(
            "verify-cogging",
            _worker,
            require_motion=True,
            confirm_motion_safe=confirm_motion_safe,
        )

    def start_scope_capture(
        self,
        *,
        trigger: str = "immediate",
        decim: int = 1,
        count: int = cli.SCOPE_CAPACITY,
        trigger_ma: int = 0,
        pulse_torque_nm: float | None = None,
        pulse_ms: float = 25.0,
        fft_field: str = "iq_meas_a",
        confirm_motion_safe: bool = False,
    ) -> dict[str, Any]:
        needs_motion = pulse_torque_nm is not None

        def _worker(client: cli.Platform5dClient) -> dict[str, Any]:
            trig = "on-run" if pulse_torque_nm is not None else trigger
            self._job["stage"] = f"武装片上示波器 (decim={decim}, count={count})"
            client.scope_arm(
                trigger=trig, decim=int(decim), count=int(count), trigger_iq_ma=int(trigger_ma)
            )
            if pulse_torque_nm is not None:
                self._job["stage"] = f"施加 {pulse_torque_nm} N·m 脉冲阶跃 ({pulse_ms} ms)"
                pulse_s = max(0.005, min(0.25, float(pulse_ms) * 1e-3))
                t0 = time.monotonic()
                try:
                    while time.monotonic() - t0 < pulse_s:
                        client.send_control(1, float(pulse_torque_nm))
                        if self._mode != "mock":
                            time.sleep(0.002)
                        else:
                            break
                finally:
                    client.stop()
            client.scope_wait_ready(
                timeout_s=3.0, poll_interval_s=0.0 if self._mode == "mock" else 0.02
            )
            self._job["stage"] = "回读片上高速波形缓冲..."
            data = client.scope_fetch()
            data["spectrum"] = cli.compute_scope_spectrum(
                data["samples"], int(data["sample_rate_hz"]), field=fft_field
            )
            self._last_scope = data
            return data

        return self._start_job(
            "scope",
            _worker,
            require_motion=needs_motion,
            confirm_motion_safe=confirm_motion_safe,
        )

    def start_bode(
        self,
        *,
        loop: str = "current",
        f_min: float = 5.0,
        f_max: float = 80.0,
        points: int = 10,
        repeats: int = 3,
        pulse_torque_nm: float | None = None,
        amp: float | None = None,
        bias: float = 0.0,
        confirm_motion_safe: bool = False,
    ) -> dict[str, Any]:
        def _worker(client: cli.Platform5dClient) -> dict[str, Any]:
            self._job["stage"] = f"执行 {loop.upper()} Bode 扫频..."
            if self._mode == "mock":
                # 离线仿真快速返回真实计算管线结果（验证前后端与 Notch 一键下发）
                client.scope_arm(trigger="immediate", decim=1, count=cli.SCOPE_CAPACITY)
                sc = client.scope_fetch()
                bode = cli.compute_step_bode([sc["samples"]], int(sc["sample_rate_hz"]))
                bode["recommended_notches"] = [
                    {"slot": 0, "freq_hz": 120.0, "q": 4.0, "prominence_db": 9.2, "peak_db": 6.1}
                ]
                res = {"loop": loop, "bode": bode, "passed": True}
            else:
                res = cli.run_bode_sweep(
                    client,
                    loop=loop,
                    f_min_hz=float(f_min),
                    f_max_hz=float(f_max),
                    n_points=int(points),
                    repeats=int(repeats),
                    pulse_torque_nm=pulse_torque_nm,
                    sine_amp=amp,
                    sine_bias=float(bias),
                )
            self._last_bode = res
            self._log_job(
                f"Bode({loop}) 完成: pts={len(res['bode']['points'])}, "
                f"bw={res['bode'].get('bandwidth_3db_hz')} Hz, "
                f"notches={len(res['bode'].get('recommended_notches', []))}"
            )
            return res

        return self._start_job(
            "bode",
            _worker,
            require_motion=True,
            confirm_motion_safe=confirm_motion_safe,
        )

    def apply_recommended_notch(
        self, *, slot: int = 0, freq_hz: float, q: float, save: bool = False
    ) -> dict[str, Any]:
        if slot not in (0, 1):
            raise ValueError("Notch 槽位仅支持 0 或 1")
        f_key = f"load_notch{slot}_freq_hz"
        q_key = f"load_notch{slot}_q"
        with self._lock:
            client = self._require_client()
            if self._job["running"]:
                raise RuntimeError("任务运行中暂不可写入 Notch")
            client.write_param(f_key, float(freq_hz))
            client.write_param(q_key, float(q))
            if save:
                client.stop()
                client.save_params()
            return {"slot": slot, "freq_hz": float(freq_hz), "q": float(q), "saved": save}

    def start_verify_motion(
        self,
        *,
        otg_step_rad: float = 1.5,
        clear_fault: bool = True,
        confirm_motion_safe: bool = False,
    ) -> dict[str, Any]:
        def _worker(client: cli.Platform5dClient) -> dict[str, Any]:
            if clear_fault:
                client.clear_fault()
            self._job["stage"] = "执行跨机型自适应运动闭环验收 (OTG/MIT/DOB/碰撞)..."
            res = cli.run_motion_verification(
                client,
                otg_step_rad=float(otg_step_rad),
                dt_s=0.0 if self._mode == "mock" else 0.015,
                clock=self._mock.clock if self._mock else time.monotonic,
                sleep_fn=(lambda _s: None) if self._mode == "mock" else time.sleep,
            )
            self._log_job(
                f"verify-motion {'PASS' if res['passed'] else 'FAIL'} "
                f"({res['profile']['profile_kind']})"
            )
            return res

        return self._start_job(
            "verify-motion",
            _worker,
            require_motion=True,
            confirm_motion_safe=confirm_motion_safe,
        )

    def start_ota(self, *, package_dir: str, target: str | None = None) -> dict[str, Any]:
        pkg_path = Path(package_dir)
        if not pkg_path.is_dir():
            raise FileNotFoundError(f"OTA 升级包目录不存在: {package_dir}")
        target_sel = target or None
        if target_sel is None:
            meta_file = pkg_path / "package.json"
            if meta_file.is_file():
                meta = json.loads(meta_file.read_text(encoding="utf-8"))
                target_sel = meta.get("target") or None
        pkg = UpgradePackage.load(pkg_path, target_selection=target_sel)

        def _worker(client: cli.Platform5dClient) -> dict[str, Any]:
            if self._mode == "mock":
                self._job["stage"] = "离线仿真跳过真机刷写，校验升级包通过"
                return {
                    "mock": True,
                    "crc32": f"0x{pkg.crc32:08X}",
                    "image_bytes": len(pkg.image),
                    "passed": True,
                }
            if self._identity is None or self._bus is None:
                raise RuntimeError("未连接实机 CAN-FD 总线")
            uid_bytes = bytes.fromhex(self._identity["_uid_bytes_hex"])
            node = int(self._conn_cfg["node"])
            t0 = time.monotonic()

            def _on_stage(msg: str) -> None:
                self._job["stage"] = msg
                self._log_job(f"OTA: {msg}")

            up = UpgradeClient(self._bus, node, uid_bytes, on_stage=_on_stage)
            summary = up.run(pkg)
            after = client.identify(expected_uid=uid_bytes)
            self._identity = {k: v for k, v in after.items() if k != "uid_bytes"}
            self._identity["_uid_bytes_hex"] = after["uid_bytes"].hex()
            passed = (
                after["boot_state"] == 1 and after["image_crc32"].lower() == f"0x{pkg.crc32:08x}"
            )
            return {
                "elapsed_s": round(time.monotonic() - t0, 2),
                "after_crc32": after["image_crc32"],
                "boot_state": after["boot_state"],
                "summary": summary,
                "passed": passed,
            }

        return self._start_job("ota", _worker, require_motion=False)


# ─────────────────────────── HTTP + SSE 服务封装 ───────────────────────────


def make_handler(session: StudioSession) -> type[BaseHTTPRequestHandler]:
    class StudioHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def handle_one_request(self) -> None:
            try:
                super().handle_one_request()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                self.close_connection = True

        def log_message(self, fmt: str, *args: Any) -> None:
            # 保持控制台静默干净
            return

        def _send_json(self, code: int, payload: Any) -> None:
            body = json.dumps(payload, ensure_ascii=False, default=dataclasses.asdict).encode(
                "utf-8"
            )
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)
            self.close_connection = True

        def _read_json(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)
            try:
                if path in ("/", "/index.html"):
                    html_bytes = UI_HTML_PATH.read_bytes()
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(html_bytes)))
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Connection", "close")
                    self.end_headers()
                    self.wfile.write(html_bytes)
                    self.close_connection = True
                elif path == "/api/status":
                    if qs.get("refresh", ["0"])[0] in ("1", "true", "yes"):
                        session.refresh_discovery()
                    self._send_json(HTTPStatus.OK, session.get_status())
                elif path == "/api/params":
                    self._send_json(HTTPStatus.OK, session.list_params())
                elif path == "/api/diag":
                    reset = qs.get("reset", ["0"])[0] in ("1", "true", "yes")
                    self._send_json(HTTPStatus.OK, session.get_diagnostics(reset_peaks=reset))
                elif path == "/api/freeze-frame":
                    self._send_json(HTTPStatus.OK, session.read_freeze_frame())
                elif path == "/api/telemetry":
                    self._send_json(HTTPStatus.OK, {"samples": session.get_telemetry_full()})
                elif path == "/api/stream":
                    self._handle_sse()
                else:
                    self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Unknown path: {path}"})
            except Exception as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})

        def _handle_sse(self) -> None:
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            try:
                while True:
                    light = session.get_status(light=True)
                    msg = f"data: {json.dumps(light, ensure_ascii=False)}\n\n".encode("utf-8")
                    self.wfile.write(msg)
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                self.close_connection = True
                return

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            try:
                body = self._read_json()
                if path == "/api/connect":
                    res = session.connect(
                        mode=str(body.get("mode", "mock")),
                        dll=str(body.get("dll", "")),
                        device=int(body.get("device", 0)),
                        channel=int(body.get("channel", 1)),
                        arb_bps=int(body.get("arb_bps", 500_000)),
                        data_bps=int(body.get("data_bps", 2_000_000)),
                        node=int(body.get("node", 1)),
                        gear_ratio=float(body.get("gear_ratio", 1.0)),
                    )
                    self._send_json(HTTPStatus.OK, res)
                elif path == "/api/disconnect":
                    self._send_json(HTTPStatus.OK, session.disconnect())
                elif path == "/api/scan":
                    self._send_json(
                        HTTPStatus.OK,
                        session.scan_bus(
                            mode=str(body.get("mode", "hardware")),
                            dll=str(body.get("dll", "")),
                            device=int(body.get("device", 0)),
                            channel=int(body.get("channel", 0)),
                            arb_bps=int(body.get("arb_bps", 1_000_000)),
                            data_bps=int(body.get("data_bps", 5_000_000)),
                            start_node=int(body.get("start_node", 1)),
                            end_node=int(body.get("end_node", 16)),
                        ),
                    )
                elif path == "/api/arm":
                    self._send_json(
                        HTTPStatus.OK, session.set_motion_armed(bool(body.get("armed", False)))
                    )
                elif path == "/api/estop":
                    self._send_json(HTTPStatus.OK, session.estop())
                elif path == "/api/clear-fault":
                    self._send_json(HTTPStatus.OK, session.clear_fault())
                elif path == "/api/control":
                    self._send_json(HTTPStatus.OK, session.set_control(body))
                elif path == "/api/generator":
                    self._send_json(HTTPStatus.OK, session.set_generator(body))
                elif path == "/api/params/write":
                    self._send_json(HTTPStatus.OK, session.write_param(body["key"], body["value"]))
                elif path == "/api/params/batch-write":
                    self._send_json(
                        HTTPStatus.OK,
                        session.batch_write_params(
                            list(body.get("items", [])), save=bool(body.get("save", False))
                        ),
                    )
                elif path == "/api/params/save":
                    self._send_json(HTTPStatus.OK, session.save_params())
                elif path == "/api/params/restore":
                    self._send_json(HTTPStatus.OK, session.restore_defaults())
                elif path == "/api/params/import":
                    self._send_json(
                        HTTPStatus.OK,
                        session.import_params(
                            dict(body.get("params", {})), save=bool(body.get("save", False))
                        ),
                    )
                elif path == "/api/self-test":
                    self._send_json(
                        HTTPStatus.OK,
                        session.start_self_test(clear_fault=bool(body.get("clear_fault", True))),
                    )
                elif path == "/api/calibrate":
                    self._send_json(
                        HTTPStatus.OK,
                        session.start_calibrate(
                            suite=body.get("suite"),
                            tasks=body.get("tasks"),
                            clear_fault=bool(body.get("clear_fault", True)),
                            save_params=bool(body.get("save_params", False)),
                            confirm_motion_safe=bool(body.get("confirm_motion_safe", False)),
                        ),
                    )
                elif path == "/api/verify-cogging":
                    self._send_json(
                        HTTPStatus.OK,
                        session.start_verify_cogging(
                            speed=float(body.get("speed", 0.25)),
                            cogging_order=int(body.get("cogging_order", 24)),
                            settle_s=float(body.get("settle_s", 0.8)),
                            measure_s=float(body.get("measure_s", 2.0)),
                            min_tone_db=float(body.get("min_tone_db", 8.0)),
                            min_rms_pct=float(body.get("min_rms_pct", 10.0)),
                            confirm_motion_safe=bool(body.get("confirm_motion_safe", False)),
                        ),
                    )
                elif path == "/api/scope/capture":
                    pulse = body.get("pulse_torque_nm")
                    self._send_json(
                        HTTPStatus.OK,
                        session.start_scope_capture(
                            trigger=str(body.get("trigger", "immediate")),
                            decim=int(body.get("decim", 1)),
                            count=int(body.get("count", cli.SCOPE_CAPACITY)),
                            trigger_ma=int(body.get("trigger_ma", 0)),
                            pulse_torque_nm=float(pulse) if pulse not in (None, "") else None,
                            pulse_ms=float(body.get("pulse_ms", 25.0)),
                            fft_field=str(body.get("fft_field", "iq_meas_a")),
                            confirm_motion_safe=bool(body.get("confirm_motion_safe", False)),
                        ),
                    )
                elif path == "/api/bode/run":
                    pulse = body.get("pulse_torque_nm")
                    amp = body.get("amp")
                    self._send_json(
                        HTTPStatus.OK,
                        session.start_bode(
                            loop=str(body.get("loop", "current")),
                            f_min=float(body.get("f_min", 5.0)),
                            f_max=float(body.get("f_max", 80.0)),
                            points=int(body.get("points", 10)),
                            repeats=int(body.get("repeats", 3)),
                            pulse_torque_nm=float(pulse) if pulse not in (None, "") else None,
                            amp=float(amp) if amp not in (None, "") else None,
                            bias=float(body.get("bias", 0.0)),
                            confirm_motion_safe=bool(body.get("confirm_motion_safe", False)),
                        ),
                    )
                elif path == "/api/bode/apply-notch":
                    self._send_json(
                        HTTPStatus.OK,
                        session.apply_recommended_notch(
                            slot=int(body.get("slot", 0)),
                            freq_hz=float(body["freq_hz"]),
                            q=float(body["q"]),
                            save=bool(body.get("save", False)),
                        ),
                    )
                elif path == "/api/verify-motion":
                    self._send_json(
                        HTTPStatus.OK,
                        session.start_verify_motion(
                            otg_step_rad=float(body.get("otg_step_rad", 1.5)),
                            clear_fault=bool(body.get("clear_fault", True)),
                            confirm_motion_safe=bool(body.get("confirm_motion_safe", False)),
                        ),
                    )
                elif path == "/api/ota/run":
                    self._send_json(
                        HTTPStatus.OK,
                        session.start_ota(
                            package_dir=str(body["package_dir"]),
                            target=body.get("target"),
                        ),
                    )
                else:
                    self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Unknown endpoint: {path}"})
            except Exception as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})

    return StudioHandler


def create_server(
    host: str = "127.0.0.1", port: int = 8765, session: StudioSession | None = None
) -> tuple[ThreadingHTTPServer, StudioSession]:
    """创建本地 5D Servo Studio HTTP 服务实例（便于测试或嵌入启动）。"""
    sess = session or StudioSession()
    server = ThreadingHTTPServer((host, port), make_handler(sess))
    server.daemon_threads = True
    return server, sess


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="监听地址，默认仅本机 127.0.0.1")
    parser.add_argument("--port", type=int, default=8765, help="监听端口，默认 8765")
    parser.add_argument("--mock", action="store_true", help="启动后自动连接离线仿真模式")
    parser.add_argument("--open", action="store_true", help="启动后自动打开系统浏览器")
    args = parser.parse_args(argv)

    server, session = create_server(args.host, args.port)
    if args.mock:
        session.connect(mode="mock", node=7, gear_ratio=40.0)

    url = f"http://{args.host}:{args.port}/"
    print(f"[5D Servo Studio] Listening on {url} (Ctrl+C 退出并自动停机)", flush=True)

    def _shutdown(_sig: int, _frame: Any) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    if args.open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    finally:
        session.disconnect()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
