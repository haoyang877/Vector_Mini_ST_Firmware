"""AT32F456 单轴位置台架手动控制台：使用普通 CAN，不占用 RTT 调试器。"""

import argparse
import json
import math
import os
import queue
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Callable

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "host_app"))
from can_motor_operations import describe_faults, describe_warnings  # noqa: E402
from ports.controlcanfd import ControlCanFd  # noqa: E402
from upgrade_client import decode_reply, encode_frames  # noqa: E402

OUTPUT_COORDINATES = 1 << 26


class Console:
    """在主线程串行处理 CAN；输入线程只收集用户命令。"""

    def __init__(self, bus, config: dict) -> None:
        self.bus = bus
        self.node = config["node"]
        self.uid = bytes.fromhex(config["uid"])
        if not 1 <= self.node <= 254 or self.node == 2 or len(self.uid) != 12:
            raise ValueError("台架配置须包含单播节点和12字节UID，节点不得为主站2")
        if "zero_motor_mrad" in config or "zero_output_mrad" not in config:
            raise ValueError(
                "旧电机坐标零位不能直接迁移：请重新确认输出轴原点，配置 zero_output_mrad"
            )
        self.zero = config["zero_output_mrad"]
        self.limit = config["max_output_deg"]
        if (
            type(self.zero) is not int
            or not -2147483647 <= self.zero <= 2147483647
            or not math.isfinite(self.limit)
            or self.limit <= 0
        ):
            raise ValueError("输出轴零位须为有效i32 mrad，max_output_deg须为有限正数")
        self.sequence = int(time.monotonic() * 1000) % 65535
        self.active = False
        self.goal = None
        self.app_version = 0
        self.hardware = 0
        self.features = 0
        self.last_metadata = None

    def request(self, kind: int, make_payload: Callable[[int], bytes]) -> bytes:
        """发送一个关联请求，严格匹配回复序号和设备。"""
        self.sequence = self.sequence % 65535 + 1
        for identifier, data in encode_frames(
            self.node, kind, make_payload(self.sequence), self.sequence
        ):
            self.bus.send(identifier, data)
        deadline = time.monotonic() + 0.22
        while time.monotonic() < deadline:
            frame = self.bus.receive(max(0.001, deadline - time.monotonic()))
            if frame:
                try:
                    return decode_reply(*frame, self.node, kind, self.sequence)
                except ValueError:
                    continue
        raise TimeoutError(f"CAN {kind} 应答超时")

    def verify_device(self) -> None:
        """核对UID、APP身份及输出坐标能力；旧坐标协议不能建立会话。"""
        self.features = 0
        info = self.request(1, lambda seq: struct.pack("<IIHH", 0, seq, 0, 0))
        if len(info) != 32 or info[:12] != self.uid:
            raise RuntimeError("设备 UID 与台架配置不符")
        identity = self.request(1, lambda seq: struct.pack("<IIHH", 0, seq, 1, 0))
        if len(identity) != 32 or identity[21:23] != bytes((self.node, 1)):
            raise RuntimeError("所选节点未运行 APP")
        caps = self.request(2, lambda seq: struct.pack("<IIHH", 0, seq, 0, 0))
        if len(caps) != 16 or not int.from_bytes(caps[:4], "little") & OUTPUT_COORDINATES:
            raise RuntimeError("固件未声明输出坐标能力 CAPS bit26，不能使用此位置控制台")
        if not int.from_bytes(caps[4:6], "little") & (1 << 3):
            raise RuntimeError("固件未声明位置模式")
        self.app_version = int.from_bytes(info[20:24], "little")
        self.hardware = int.from_bytes(info[16:18], "little")
        self.features = int.from_bytes(caps[:4], "little")

    def status(self, *, report: bool = False) -> tuple[int, int, int, int | None]:
        """读取输出轴位置mrad；元数据变化时输出可区分字段的诊断事件。"""
        p = self.request(108, lambda _: b"")
        if len(p) != 45:
            raise RuntimeError("位置状态长度无效")
        fields = struct.unpack("<HHI4iH8h3B", p)
        if fields[0] or fields[-3] != self.node:
            raise RuntimeError("位置状态无效")
        state, mode, faults, flags = fields[-2], fields[-1], fields[2], fields[7]
        metadata = (state, mode, faults, flags)
        if report or metadata != self.last_metadata:
            print(
                json.dumps(
                    dict(
                        event="position_feedback",
                        host_s=time.monotonic(),
                        node=self.node,
                        uid=self.uid.hex(),
                        app_version=f"0x{self.app_version:08X}",
                        hardware=self.hardware,
                        state=state,
                        mode=mode,
                        fault_bits=f"0x{faults:08X}",
                        fault_text=describe_faults(
                            faults, app_version=self.app_version, hardware=self.hardware
                        ),
                        valid_bits=f"0x{flags & 0x0FFF:03X}",
                        warning_bits=f"0x{flags >> 12:X}",
                        warning_text=describe_warnings(
                            flags >> 12, app_version=self.app_version, hardware=self.hardware
                        ),
                        raw_feedback_hex=p.hex(),
                    ),
                    ensure_ascii=False,
                )
            )
            self.last_metadata = metadata
        position = fields[4] if flags & 2 and fields[4] != -2147483648 else None
        return state, mode, faults, position

    def show(self) -> None:
        """显示当前输出轴相对台架零位的角度及原始诊断事件。"""
        state, mode, fault, position = self.status(report=True)
        angle = (
            "未知" if position is None else f"{math.degrees((position - self.zero) * 0.001):+.3f}°"
        )
        print(f"state={state} mode={mode} fault_bits=0x{fault:08X} 输出侧={angle}")

    def accepted(self, kind: int, payload: bytes) -> None:
        """核对命令的受理结果；拒绝不视为生效。"""
        reply = self.request(kind, lambda _: payload)
        result, detail = struct.unpack("<HH", reply)
        if result not in (0, 1):
            raise RuntimeError(f"CAN {kind} 拒绝：result={result} detail=0x{detail:04x}")

    def start(self) -> None:
        """显式启动普通位置模式，并保持已确认坐标中的当前位置。"""
        if not self.features & OUTPUT_COORDINATES:
            raise RuntimeError("请先核对设备的输出坐标能力")
        state, mode, fault, position = self.status()
        if (state, mode, fault) != (5, 0, 0) or self.active:
            raise RuntimeError("启动需要 IDLE、零故障")
        if position is None:
            raise RuntimeError("编码器尚无有效位置")
        if abs(math.degrees((position - self.zero) * 0.001)) > self.limit:
            raise RuntimeError("当前位置在本次台架行程之外")
        self.goal = position
        self.active = True
        self.accepted(117, bytes([3, 0, 0, 0]))
        deadline = time.monotonic() + 0.25
        while time.monotonic() < deadline:
            state, mode, fault, _ = self.status()
            if fault:
                break
            if (state, mode) == (6, 3):
                self.renew()
                print("位置模式已运行，保持启动位置")
                return
            time.sleep(0.003)
        raise RuntimeError("未进入位置模式")

    def renew(self) -> None:
        """用新序号续发同一输出轴目标，随后核对模式及故障。"""
        self.accepted(116, struct.pack("<B3xiiii", 3, self.goal, 0, 0, 0))
        state, mode, fault, _ = self.status()
        if (state, mode, fault) != (6, 3, 0):
            raise RuntimeError(
                f"位置模式已退出：state={state} mode={mode} fault_bits=0x{fault:08X}"
            )

    def move(self, angle: float) -> None:
        """角度是相对台架输出原点的度数；线上的绝对目标不再乘减速比。"""
        if not self.active or not math.isfinite(angle) or abs(angle) > self.limit:
            raise ValueError(f"先 start，目标须在 ±{self.limit:g}° 内")
        goal = self.zero + round(math.radians(angle) * 1000)
        if not -2147483647 <= goal <= 2147483647:
            raise ValueError("输出轴目标超出i32 mrad线路范围")
        self.goal = goal
        self.renew()
        print(f"目标已受理：输出侧 {angle:+g}°")

    def stop(self) -> None:
        """请求STOP并回读确认停机；超时保留未确认状态。"""
        self.accepted(110, b"")
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            state, mode, fault, _ = self.status()
            if state in (5, 8) and mode == 0:
                self.active = False
                print(f"已停机：state={state} fault_bits=0x{fault:08X}")
                return
            time.sleep(0.01)
        raise RuntimeError("STOP 未确认，请现场核查")

    def serve(self) -> None:
        """串行响应用户命令；退出和异常均保留原STOP确认流程。"""
        self.verify_device()
        self.show()
        print("命令：start | move <输出侧目标角度> | status | stop | quit。连接后保持 idle。")
        commands = queue.Queue()

        def read_commands():
            for line in sys.stdin:
                commands.put(line.strip())
            commands.put("quit")

        threading.Thread(target=read_commands, daemon=True).start()
        try:
            while True:
                try:
                    line = commands.get(timeout=0.08)
                except queue.Empty:
                    if self.active:
                        self.renew()
                    continue
                parts = line.split()
                if parts == ["quit"]:
                    return
                if parts == ["start"]:
                    self.start()
                elif parts == ["stop"]:
                    self.stop()
                elif parts == ["status"]:
                    self.show()
                elif len(parts) == 2 and parts[0] == "move":
                    self.move(float(parts[1]))
                elif parts:
                    print("可用命令：start / move <角度> / status / stop / quit")
        finally:
            if self.active:
                self.stop()


def main() -> None:
    """显式加载已核验台架配置；仅 start 指令使能。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", required=True, type=Path)
    parser.add_argument("--dll", type=Path, help="覆盖台架配置中的 USB-CAN SDK 路径")
    args = parser.parse_args()
    config = json.loads(args.bench.read_text(encoding="utf-8-sig"))
    dll = (args.dll or Path(config["can_dll"])).resolve()
    with os.add_dll_directory(str(dll.parent)), ControlCanFd(dll) as bus:
        Console(bus, config).serve()


if __name__ == "__main__":
    main()
