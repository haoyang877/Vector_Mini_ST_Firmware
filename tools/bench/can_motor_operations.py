"""CAN标定票据和速度会话；调用方独占端口，本模块不打开设备或修改控制参数。"""

import csv
import math
import queue
import struct
import time
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Any, TextIO

from hardware_check import COUNTER_DB, Link, Rejected, reserve_counters
from ports.controlcanfd import ControlCanFd

JOB = struct.Struct("<HHIHBB")
STAGES = {
    0x1000: "准备",
    0x1001: "编码器/Hall LUT",
    0x1002: "电角零位",
    0x1003: "机械零位",
    0x1004: "联合电角零位",
    0x1010: "等待保存",
    0x1011: "已保存，等待完成",
}


def read_device_status(bus, node: int, expected_uid: str) -> dict:
    """读取实际版本和运行状态；身份不匹配时不沿用先前设备的数据。"""
    link = Link(bus, node, timeout_s=0.5)
    info = link.request(1, page=0)
    identity = link.request(1, page=1)
    if len(info) != 32 or info[:12].hex() != expected_uid:
        raise ValueError("设备UID已改变，请重新识别")
    if len(identity) != 32 or identity[21] != node or identity[22] not in (1, 2):
        raise ValueError("设备身份页无效")
    result = dict(
        node=node,
        uid=expected_uid,
        app_version=int.from_bytes(info[20:24], "little"),
        loader_version=int.from_bytes(info[24:28], "little"),
        hardware=int.from_bytes(info[16:18], "little"),
        role=identity[22],
        boot_state=identity[23],
        checked_at=time.time(),
    )
    if identity[22] == 1:
        status = link.status()
        result.update(
            warnings=int.from_bytes(status[24:26], "little") >> 12,
            state=status[43],
            mode=status[44],
            faults=int.from_bytes(status[4:8], "little"),
            **status_measurements(status),
        )
    return result


def status_measurements(status: bytes) -> dict:
    """解析108中的母线电压、电流和电机NTC，缺失有效位/无效哨兵均保留为空。"""
    flags = int.from_bytes(status[24:26], "little")
    values = {}
    for key, offset, bit, scale in (
        ("bus_voltage_v", 26, 4, 100),
        ("bus_current_a", 28, 5, 1000),
        ("motor_temperature_c", 36, 9, 100),
    ):
        raw = struct.unpack_from("<h", status, offset)[0]
        values[key] = raw / scale if flags & (1 << bit) and raw != -32768 else None
    return values


def speed_feedback(status: bytes, target: float, elapsed_s: float) -> dict:
    """按108有效位解码六路参考/反馈；无效哨兵不进入曲线和CSV数值列。"""
    flags = int.from_bytes(status[24:26], "little")
    row = dict(
        elapsed_s=elapsed_s,
        target_rad_s=target,
        valid_bits=flags & 0x0FFF,
        warnings=flags >> 12,
        state=status[43],
        mode=status[44],
        faults=int.from_bytes(status[4:8], "little"),
        **status_measurements(status),
    )
    for key, offset, bit, fmt in (
        ("reference_position_rad", 8, 0, "i"),
        ("position_rad", 12, 1, "i"),
        ("reference_speed_rad_s", 16, 2, "i"),
        ("actual_rad_s", 20, 3, "i"),
        ("reference_iq_a", 30, 6, "h"),
        ("iq_a", 32, 7, "h"),
    ):
        raw = struct.unpack_from("<" + fmt, status, offset)[0]
        sentinel = -2147483648 if fmt == "i" else -32768
        row[key] = raw / 1000 if flags & (1 << bit) and raw != sentinel else None
    return row


def fault_bitmap_version(*, app_version: int, hardware: int) -> int | None:
    """由已识别硬件和APP版本选择位图；未知身份不能用于诊断放行。"""
    if hardware not in (1, 2) or not app_version or not 0 < app_version <= 0xFFFFFF:
        return None
    threshold = 0x10B00 if hardware == 2 else 0x10700
    return 2 if app_version >= threshold else 1


def uses_feedback_v2_2(*, app_version: int, hardware: int) -> bool:
    """型号协议v2.2退役热功能、MCU温度槽和电气测量无效告警。"""
    return fault_bitmap_version(app_version=app_version, hardware=hardware) == 2 and (
        app_version >= (0x10C00 if hardware == 2 else 0x10800)
    )


def uses_feedback_v2_3(*, app_version: int, hardware: int) -> bool:
    """识别快采样故障与告警位已退役的 APP。"""
    return fault_bitmap_version(app_version=app_version, hardware=hardware) == 2 and (
        app_version >= (0x10C01 if hardware == 2 else 0x10801)
    )


def uses_feedback_v2_4(*, app_version: int, hardware: int) -> bool:
    """识别 NTC 无效告警及两项故障位已退役的 APP。"""
    return fault_bitmap_version(app_version=app_version, hardware=hardware) == 2 and (
        app_version >= (0x10C02 if hardware == 2 else 0x10802)
    )


def feedback_warning_mask(*, app_version: int, hardware: int) -> int:
    """返回该版本有定义的归一化告警位掩码。"""
    context = dict(app_version=app_version, hardware=hardware)
    if uses_feedback_v2_4(**context):
        return 0x8
    if uses_feedback_v2_3(**context):
        return 0xC
    if uses_feedback_v2_2(**context) or fault_bitmap_version(**context) is None:
        return 0xD
    return 0xF


def describe_faults(
    bits: int, *, include_codes: bool = True, app_version: int = 0, hardware: int = 0
) -> str:
    """按硬件和APP版本解释故障；v2一位一故障，旧版保留类别兼容。"""
    version = fault_bitmap_version(app_version=app_version, hardware=hardware)
    if bits and version is None:
        return f"0x{bits:08X}（故障编码版本未知）"
    names = []
    known = 0
    retired = 0
    group_details = {
        9: (1 << 10) | (1 << 13),
        14: (1 << 18) | (1 << 22) | (1 << 23) | (1 << 24) | (1 << 25),
        15: (1 << 19) | (1 << 20) | (1 << 21),
    }
    faults = (
        (0, "过流"),
        (1, "过压"),
        (2, "欠压"),
        (4, "MCU过温"),
        (5, "编码器故障"),
        (6, "CAN断连"),
        (9, "配置/标定错误"),
        (10, "参数非法"),
        (13, "编码器未标定"),
        (12, "温度传感器或其他未分类故障"),
        (14, "电流校零/角度标定故障"),
        (15, "电气辨识故障"),
        (16, "母线过流" if hardware == 2 and app_version >= 0x10A00 else "电机绕组热保护"),
        (17, "电机NTC过温"),
        (18, "电流零偏校准故障"),
        (19, "相电阻辨识故障"),
        (20, "相电感辨识故障"),
        (21, "摩擦辨识故障"),
        (22, "齿槽补偿标定故障"),
        (23, "线性Hall标定故障"),
        (24, "标定结果保存故障"),
        (25, "标定超速"),
    )
    if version == 2:
        group_details = {}
        if app_version >= (0x10B01 if hardware == 2 else 0x10701):
            retired = (1 << 4) | (1 << 7) | (1 << 11) | (1 << 14) | (1 << 28)
        if uses_feedback_v2_2(app_version=app_version, hardware=hardware):
            retired |= (1 << 3) | (1 << 12) | (1 << 26)
        if uses_feedback_v2_3(app_version=app_version, hardware=hardware):
            retired |= 1 << 15
        if uses_feedback_v2_4(app_version=app_version, hardware=hardware):
            retired |= (1 << 9) | (1 << 27)
        names_by_bit = dict(faults)
        names_by_bit.update(
            {
                3: "电压模式电流超限",
                7: "极对数非法",
                8: "无感控制故障",
                9: "控制执行异常",
                11: "温度传感器故障",
                12: "自检超时",
                14: "电机绕组热保护",
                15: "快采样持续停滞",
                16: "母线过流",
                26: "电气测量持续无效",
                27: "电机NTC持续无效或过期",
                28: "外环持续延迟",
                31: "未知内部故障",
            }
        )
        faults = sorted(names_by_bit.items())
    for bit, name in faults:
        if retired & (1 << bit):
            continue
        known |= 1 << bit
        if bits & (1 << bit) and not bits & group_details.get(bit, 0):
            names.append(name)
    if bits & ~known:
        names.append(f"未知故障位0x{bits & ~known:08X}" if include_codes else "未识别故障")
    return "、".join(names) if names else "无故障"


def is_hall_calibration_fault_candidate(bits: int, *, app_version: int, hardware: int) -> bool:
    """按已知版本匹配纯Hall候选故障；放行仍须核验本轮保存记录。"""
    version = fault_bitmap_version(app_version=app_version, hardware=hardware)
    if version == 2:
        return bits == 1 << 23
    return version == 1 and bits in (1 << 14, (1 << 14) | (1 << 23))


def describe_warnings(bits: int, *, app_version: int = 0, hardware: int = 0) -> str:
    """当前告警按各自来源显示，自动解除后返回无告警。"""
    known = feedback_warning_mask(app_version=app_version, hardware=hardware)
    names = ("快采样停更", "电气测量无效", "电机NTC无效或过期", "外环延迟")
    labels = [name for bit, name in enumerate(names) if bits & known & (1 << bit)]
    unknown = bits & ~known
    if unknown:
        labels.append(f"未知告警位0x{unknown:X}")
    return "、".join(labels) or "无告警"


def fault_snapshot(data: bytes, *, app_version: int = 0, hardware: int = 0) -> dict:
    bits = int.from_bytes(data[4:8], "little")
    return dict(
        state=data[43],
        mode=data[44],
        faults=bits,
        app_version=app_version,
        hardware=hardware,
        warnings=int.from_bytes(data[24:26], "little") >> 12,
        fault_text=describe_faults(bits, app_version=app_version, hardware=hardware),
        raw=data.hex(),
    )


def run_clear_fault(
    bus, node, expected_uid, *, expected_faults=None, stopped=lambda: False, progress=lambda _: None
):
    """显式清错只发送一次107；身份、静止状态及108回读决定结果，不启相。"""
    link = Link(bus, node, timeout_s=0.5)
    report = dict(profile="clear_fault", node=node, passed=False, cleared=False, clear_sent=False)
    try:
        info = link.request(1, page=0)
        if len(info) != 32 or info[:12].hex() != expected_uid:
            report["identity_changed"] = True
            raise ValueError("当前节点UID已改变，请重新扫描识别；未发送清除命令")
        report["uid"] = info[:12].hex()
        fault_version = dict(
            app_version=int.from_bytes(info[20:24], "little"),
            hardware=int.from_bytes(info[16:18], "little"),
        )
        report.update(fault_version)
        identity = link.request(1, page=1)
        if len(identity) != 32 or identity[21:23] != bytes((node, 1)):
            raise ValueError("所选节点未运行APP；未发送清除命令")
        before = report["before"] = fault_snapshot(link.status(), **fault_version)
        if before["state"] not in (5, 8) or before["mode"] != 0:
            raise ValueError("请先停止电机并结束标定，再清除故障；未发送清除命令")
        if expected_faults is not None and (
            before["state"] != 8 or before["faults"] != expected_faults
        ):
            raise ValueError("当前故障与本轮已归档的 Hall 标定故障不一致；未发送清除命令")
        if expected_faults is not None and (
            fault_bitmap_version(**fault_version) is None
            or (
                expected_faults != 0x20
                and not is_hall_calibration_fault_candidate(expected_faults, **fault_version)
            )
        ):
            raise ValueError("当前版本不能将该故障确认为 Hall 诊断候选；未发送清除命令")
        if stopped():
            report["cancelled"] = True
            return report
        if before["faults"] == 0 and before["state"] == 5:
            report.update(after=before, passed=True, cleared=True)
            return report
        progress("正在清除故障，随后回读确认；不会启动电机")
        report["clear_sent"] = True
        try:
            reply = link.request(107)
            if len(reply) != 4:
                raise ValueError("Type107清除应答长度错误")
            result, detail = struct.unpack("<HH", reply)
            report.update(result=result, detail=detail)
            if result not in (0, 1):
                report["fatal"] = f"Type107拒绝清除，result={result} detail={detail}"
        except (TimeoutError, ValueError) as exc:
            report["fatal"] = str(exc)
        deadline = time.monotonic() + 2
        while not stopped() and time.monotonic() < deadline:
            try:
                after = report["after"] = fault_snapshot(link.status(), **fault_version)
                report["cleared"] = (
                    after["faults"] == 0 and after["state"] == 5 and after["mode"] == 0
                )
                if report["cleared"] or "fatal" in report:
                    break
            except TimeoutError:
                pass
            time.sleep(0.05)
        report["cancelled"] = stopped()
        report["passed"] = report["cleared"] and "fatal" not in report
        if not report["cleared"] and "fatal" not in report:
            report["fatal"] = "清除未确认：故障源仍存在或尚未恢复空闲，请检查电机/编码器连接"
    except (OSError, ValueError, RuntimeError, TimeoutError) as exc:
        report["fatal"] = str(exc)
    finally:
        report["communication_timeouts"] = link.timeouts
        report["reply_timeout_ms"] = 500
    return report


def speed_value(text: str) -> float:
    """解析线路rad/s，坐标由设备能力声明；按有符号毫弧度范围限制输入。"""
    try:
        value = float(text)
    except ValueError:
        raise ValueError("目标速度须填写有效数值，单位为rad/s") from None
    if not math.isfinite(value) or abs(value) > 2147483.647:
        raise ValueError("目标速度须为有限数值且在线路表示范围内")
    return value


class TraceBus:
    """原始帧流式写盘，长期速度会话不在内存累积报文。"""

    def __init__(self, bus: ControlCanFd, stream: TextIO) -> None:
        self.bus = bus
        self.writer = csv.writer(stream)
        self.writer.writerow(("host_s", "direction", "can_id", "wire_hex"))

    def send(self, identifier: int, data: bytes) -> None:
        self.writer.writerow((time.monotonic(), "tx", hex(identifier), data.hex()))
        self.bus.send(identifier, data)

    def receive(self, timeout: float) -> tuple[int, bytes] | None:
        frame = self.bus.receive(timeout)
        if frame:
            self.writer.writerow((time.monotonic(), "rx", hex(frame[0]), frame[1].hex()))
        return frame


class MotionCounters:
    """分别补充UID预留的续租/目标号，续租补块不消耗目标号的半圈窗口。"""

    def __init__(self, path: Path, uid: str, previous: int | None, target: int | None) -> None:
        self.path, self.uid = path, uid
        self.lease_value, self.target_value = reserve_counters(path, uid, previous, target)
        self.leases_left, self.targets_left = 512, 16

    def lease(self) -> int:
        while True:
            if not self.leases_left:
                self.lease_value, _ = reserve_counters(
                    self.path, self.uid, None, None, lease_count=512, target_count=0
                )
                self.leases_left = 512
            self.lease_value = (self.lease_value + 1) & 0xFFFFFFFF
            self.leases_left -= 1
            if self.lease_value:
                return self.lease_value

    def target(self) -> int:
        if not self.targets_left:
            _, self.target_value = reserve_counters(
                self.path, self.uid, None, None, lease_count=0, target_count=16
            )
            self.targets_left = 16
        self.target_value = (self.target_value + 1) & 65535
        self.targets_left -= 1
        return self.target_value


def _scalar(link, identifier, *, saved=False):
    data = link.request(123 if saved else 120, bytes((identifier, 0, 0, 0)))
    if len(data) != 20 or data[:4] != bytes(4) or data[4] != identifier or data[5] not in (1, 2):
        raise Rejected(f"参数0x{identifier:02X}回读失败")
    return {
        "value": int.from_bytes(data[8:12], "little", signed=data[5] == 1),
        "revision": int.from_bytes(data[12:16], "little"),
        "saved_revision": int.from_bytes(data[16:20], "little"),
    }


def _speed_limit(link, requested, report):
    current = _scalar(link, 1)
    if requested is None:
        return current["value"] / 1000
    requested = speed_value(str(requested))
    if requested < 0.001:
        raise ValueError("速度上限至少为0.001 rad/s")
    raw = math.floor(requested * 1000 + 0.5)
    report["requested_speed_limit_rad_s"] = raw / 1000
    if raw != current["value"]:
        data = link.request(121, struct.pack("<4BIi", 1, 1, 4, 0, current["revision"], raw))
        if len(data) != 20 or data[:6] != b"\0\0\0\0\x01\x01":
            detail = struct.unpack_from("<HH", data) if len(data) >= 4 else None
            raise Rejected(f"速度上限写入被拒绝：{detail}；请核对板端轴配置包络")
        current = _scalar(link, 1)
        if current["value"] != raw:
            raise Rejected("速度上限写入后回读不匹配，未使能")
    report["speed_limit_revision"] = current["revision"]
    return current["value"] / 1000


def _identify(link, report, feature, *, allowed_fault: int = 0):
    info = link.request(1, page=0)
    identity = link.request(1, page=1)
    caps = link.request(2, page=0)
    if len(info) != 32 or info[:12] in (bytes(12), b"\xff" * 12):
        raise Rejected("芯片身份无效")
    if len(identity) != 32 or identity[21] != link.node or identity[22] != 1:
        raise Rejected("所选节点未运行APP")
    if len(caps) != 16 or not int.from_bytes(caps[:4], "little") & (1 << feature):
        raise Rejected("固件未声明所选操作的能力")
    report.update(
        uid=info[:12].hex(),
        app_version=int.from_bytes(info[20:24], "little"),
        loader_version=int.from_bytes(info[24:28], "little"),
        hardware=int.from_bytes(info[16:18], "little"),
        role=1,
        boot_state=identity[23],
        capabilities=int.from_bytes(caps[:4], "little"),
    )
    status = link.status()
    idle = status[4:8] == bytes(4) and status[43:] == bytes((5, 0))
    expected_fault = (
        allowed_fault
        and int.from_bytes(status[4:8], "little") == allowed_fault
        and status[43:] == bytes((8, 0))
    )
    if not idle and not expected_fault:
        report["initial_status"] = fault_snapshot(
            status, app_version=report["app_version"], hardware=report["hardware"]
        )

        bits = report["initial_status"]["faults"]
        raise Rejected(
            f"操作需要IDLE、模式NONE及零故障；当前{report['initial_status']['fault_text']}（0x{bits:08X}）"
        )
    return caps, status


def _stop(link, report):
    report["stop_confirmed"] = False
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        try:
            code = link.command(110)
            status = link.status()
            faults = int.from_bytes(status[4:8], "little")
            if faults:
                report["observed_stop_faults"] = report.get("observed_stop_faults", 0) | faults
            if code == 0 and status[43] in (5, 8) and status[44] == 0:
                report["final_status"] = dict(
                    state=status[43],
                    mode=status[44],
                    faults=faults,
                    app_version=report.get("app_version", 0),
                    hardware=report.get("hardware", 0),
                )
                report["stop_confirmed"] = True
                report["stop_faults"] = faults
                if report["stop_faults"]:
                    report.update(
                        passed=False,
                        fatal=f"已关相，{describe_faults(faults, app_version=report.get('app_version', 0), hardware=report.get('hardware', 0))}"
                        f"（0x{report['stop_faults']:08X}）",
                    )
                return
        except (TimeoutError, OSError, ValueError, Rejected):
            pass
        time.sleep(0.02)
    raise TimeoutError("STOP后未确认实际关相")


def _job(link, ticket, expected_kind, report):
    for attempt in range(3):
        try:
            data = link.request(161, struct.pack("<I", ticket))
            break
        except TimeoutError:
            if attempt == 2:
                raise
            # Flash保存可能暂停前台；只重查同一票据，保留每次超时。
            report["job_status_retries"] = report.get("job_status_retries", 0) + 1
            time.sleep(0.1)
    if len(data) != JOB.size:
        raise Rejected("标定票据回复长度错误")
    result, detail, current, kind, phase, effects = JOB.unpack(data)
    if result or current != ticket or kind != expected_kind:
        raise Rejected("标定票据已失效或与本次任务不符")
    return dict(ticket=current, kind=kind, phase=phase, effects=effects, detail=detail)


def run_angle_calibration(
    bus: ControlCanFd | TraceBus,
    node: int,
    *,
    kind: int = 1,
    stopped: Callable[[], bool] = lambda: False,
    progress: Callable[[str], None] = lambda _: None,
    on_identified: Callable[[dict], None] = lambda _: None,
    on_sample: Callable[[Link], None] | None = None,
    expected_uid: str | None = None,
) -> dict:
    """执行既有角度或电零位任务，完成和保存回读匹配才成功；未知启动或取消收敛到STOP。"""
    link = Link(bus, node, timeout_s=0.5)
    report = dict(
        profile="motor_calibration", node=node, passed=False, cancelled=False, reply_timeout_ms=500
    )
    started = False
    try:
        if kind not in (1, 2):
            raise ValueError("仅支持编码器/Hall角度及电角零位标定")
        _identify(link, report, 15)
        if expected_uid is not None and report["uid"] != expected_uid:
            raise Rejected("标定前设备 UID 改变，请重新识别")
        report["before_revision"] = _scalar(link, 0)
        on_identified(report)
        if stopped():
            report["cancelled"] = True
            return report
        for _ in range(3):
            started = True
            data = link.request(160, struct.pack("<HH", kind, 0))
            if len(data) != JOB.size:
                raise Rejected("标定启动回复长度错误")
            result, detail, ticket, actual_kind, phase, effects = JOB.unpack(data)
            if result == 1 and ticket and actual_kind == kind and phase == 1 and effects == 1:
                report.update(ticket=ticket, kind=actual_kind, phase=phase, effects=effects)
                break
            if result > 1 and detail == 5:
                # 明确拒绝的旧序号才能换号；丢ACK不重放启动。
                link.sequence = (link.sequence + 0x7FFF) & 65535
                continue
            if (result > 1 and detail == 4) or (result == 0 and phase in (2, 4, 5)):
                continue
            raise Rejected(f"标定未受理，结果{result}，明细0x{detail:04X}")
        else:
            raise Rejected("未取得新标定票据")
        deadline = time.monotonic() + 100
        cancelled = False
        while time.monotonic() < deadline:
            if stopped() and not cancelled:
                cancel = link.request(162, struct.pack("<I", ticket))
                if len(cancel) != JOB.size:
                    raise Rejected("标定取消回复长度错误")
                result, _, current, actual_kind, _, _ = JOB.unpack(cancel)
                if result not in (0, 1) or current != ticket or actual_kind != kind:
                    raise Rejected("标定取消未受理")
                cancelled = True
                report["cancel_requested"] = True
                deadline = min(deadline, time.monotonic() + 2)
            job = _job(link, ticket, kind, report)
            report.update(job)
            if job["phase"] in (1, 3) and 0x1000 <= job["detail"] <= 0x1004:
                report["last_calibration_stage"] = job["detail"]
            progress(f"票据{ticket} · {STAGES.get(job['detail'], '处理')} · 阶段{job['phase']}")
            if job["phase"] == 2 and job["effects"] == 2:
                active, saved = _scalar(link, 0), _scalar(link, 0, saved=True)
                report.update(active_revision=active, saved_revision=saved)
                if not active["revision"] or active["revision"] != saved["saved_revision"]:
                    raise Rejected("标定终态完成，但Flash保存修订回读不匹配")
                report["passed"] = True
                break
            if job["phase"] == 4:
                report["cancelled"] = True
                break
            if job["phase"] not in (1, 3):
                if job["phase"] == 5 and job["detail"] == 8:
                    raise Rejected("标定记录写入 Flash 失败（明细 0x0008）")
                raise Rejected(f"标定失败，阶段{job['phase']}，明细0x{job['detail']:04X}")
            if on_sample is not None and report.get("capabilities", 0) & (1 << 25):
                sample_until = time.monotonic() + 0.1
                while time.monotonic() < sample_until and not stopped():
                    on_sample(link)
                    time.sleep(0.01)
            else:
                time.sleep(0.1)
        else:
            raise TimeoutError("标定或取消超过期限")
    except (TimeoutError, OSError, ValueError, Rejected) as exc:
        report["fatal"] = str(exc)
        report["calibration_error"] = str(exc)
    finally:
        if started:
            try:
                _stop(link, report)
            except (TimeoutError, OSError, ValueError, Rejected) as exc:
                report.update(passed=False, fatal=str(exc), stop_error=str(exc))
        report["communication_timeouts"] = link.timeouts
        report["communication_reliability_passed"] = not bool(link.timeouts)
    return report


@dataclass(frozen=True)
class SpeedSettling:
    """稳速窗口启动前的保持时间、等待上限和反馈判据。"""

    hold_s: float
    timeout_s: float
    tolerance: float
    max_gap_s: float


@dataclass(frozen=True)
class OutputSpeedTest:
    """定时台架测试的时长与型号电机轴限速，测试输入使用输出轴。"""

    duration_s: float
    motor_limit_rad_s: float
    calibration_revision: int | None = None
    hall_fault: int = 0
    settling: SpeedSettling | None = None


def run_speed_control(
    bus: ControlCanFd | TraceBus,
    node: int,
    target: float,
    travel_deg: float | None,
    commands: Any,
    out: Path,
    *,
    previous: int | None = 0,
    previous_target: int | None = 0,
    counter_db: Path = COUNTER_DB,
    speed_limit: float | None = None,
    expected_uid: str | None = None,
    output_test: OutputSpeedTest | None = None,
    output_target: bool = False,
    stopped: Callable[[], bool] = lambda: False,
    progress: Callable[[str], None] = lambda _: None,
    feedback: Callable[[dict], None] = lambda _: None,
) -> dict:
    """执行模式2；定时任务和输出轴手动面板均沿用板端限速。"""
    link = Link(bus, node)
    report = dict(
        profile="motor_speed",
        node=node,
        passed=False,
        samples=0,
        updates=0,
        reply_timeout_ms=50,
        enable_attempted=False,
    )
    started = False
    try:
        target = speed_value(str(target))
        settling = output_test.settling if output_test else None
        if travel_deg is not None and (not math.isfinite(travel_deg) or travel_deg <= 0):
            raise ValueError("两侧可用输出行程须为正数")
        if output_target and (speed_limit is not None or output_test is not None):
            raise ValueError("手动输出轴速度控制沿用板端限速")
        if output_test is not None and (
            speed_limit is not None
            or not 0 < output_test.duration_s <= 12
            or not math.isfinite(output_test.motor_limit_rad_s)
            or output_test.motor_limit_rad_s <= 0
        ):
            raise ValueError("定时测速需要有效的测试时长和型号限速，并沿用板端限速")
        if settling and not (
            0 < settling.hold_s < settling.timeout_s <= 10
            and 0 < settling.tolerance < 1
            and 0 < settling.max_gap_s <= settling.hold_s
            and target != 0
        ):
            raise ValueError("稳速窗口配置或目标转速无效")
        hall_fault = output_test.hall_fault if output_test is not None else 0
        if hall_fault and not output_test.calibration_revision:
            raise ValueError("Hall 故障后测速需要本轮编码器保存修订和明确的故障码")
        caps, status = _identify(link, report, 13, allowed_fault=hall_fault)
        if expected_uid is not None and report["uid"] != expected_uid:
            raise Rejected("速度测试前设备 UID 改变，请重新识别")
        fault_version = dict(app_version=report["app_version"], hardware=report["hardware"])
        warning_mask = feedback_warning_mask(**fault_version)
        if hall_fault and (
            fault_bitmap_version(**fault_version) is None
            or (
                hall_fault != 0x20
                and not is_hall_calibration_fault_candidate(hall_fault, **fault_version)
            )
        ):
            raise Rejected("当前版本不能将该故障确认为 Hall 诊断候选；未清错或使能")
        if output_test is not None and output_test.calibration_revision is not None:
            saved = _scalar(link, 0, saved=True)
            revision = output_test.calibration_revision
            if not revision or (saved["revision"], saved["saved_revision"]) != (revision, revision):
                raise Rejected("高速测试前活动或保存修订与本轮标定不一致")
            report["verified_saved_revision"] = revision
        features = int.from_bytes(caps[:4], "little")
        motor_axis_speed = output_test is not None and bool(features & (1 << 27))
        output_coordinates = bool(features & (1 << 26)) and not motor_axis_speed
        if hall_fault and output_coordinates:
            raise Rejected("当前固件仅支持输出坐标速度接口，需升级以使用电机轴测速")
        read_status = partial(link.status, motor_axis=True) if motor_axis_speed else link.status
        if motor_axis_speed:
            motor_status = read_status()
            if motor_status[4:8] != status[4:8] or motor_status[43:] != status[43:]:
                raise Rejected("电机轴状态与本轮已核对的空闲或 Hall 故障状态不一致")
            status = motor_status
        required_feedback = 10 if motor_axis_speed else 2
        report["motion_coordinate"] = "output_shaft" if output_coordinates else "motor_shaft"
        if not int.from_bytes(caps[4:6], "little") & (1 << 2):
            raise Rejected("固件不支持速度闭环模式2")
        active_limit = _scalar(link, 1)["value"] / 1000
        limit = active_limit
        if speed_limit is not None:
            limit = speed_value(str(speed_limit))
        report["current_limit_a"] = _scalar(link, 2)["value"] / 1000
        geometry = link.request(126)
        if len(geometry) != 32 or geometry[:6] != b"\0\0\0\0\x01\0":
            raise Rejected("减速比回读无效")
        ratio = struct.unpack_from("<i", geometry, 24)[0] / 1000
        if limit <= 0 or ratio < 1 or status[24] & required_feedback != required_feedback:
            raise Rejected("速度限额、减速比或编码器反馈无效")
        report.update(
            speed_limit_rad_s=active_limit,
            output_speed_limit_rad_s=active_limit / ratio,
            gear_ratio=ratio,
        )
        if output_test is not None:
            output_limit = min(limit, output_test.motor_limit_rad_s) / ratio
            if abs(target) > output_limit:
                raise ValueError(f"目标超出实际输出轴限速 {output_limit * 60 / math.tau:.2f} rpm")
            max_duration_s = output_test.duration_s + (settling.timeout_s if settling else 0)
            required_deg = math.degrees(abs(target) * (max_duration_s + 0.5))
            if travel_deg is not None and required_deg > travel_deg:
                raise ValueError(f"高速测试至少需要单向可用行程 {required_deg:.0f}°（输出轴）")
            if not output_coordinates:
                target *= ratio
        feedback_ratio = 1.0 if output_coordinates else ratio
        target_limit = limit / ratio if output_coordinates else limit
        target_scale = feedback_ratio if output_target else 1.0
        target_shaft = "输出轴" if output_coordinates or output_target else "电机轴"

        def checked_target(value, source):
            command_value = value * target_scale
            input_limit = target_limit / target_scale
            if abs(command_value) > target_limit:
                raise ValueError(
                    f"{target_shaft}目标 {value:.6g} rad/s 超出{source} "
                    f"±{input_limit:.6g} rad/s（±{input_limit * 60 / math.tau:.2f} rpm）"
                )
            return command_value

        checked_target(target, "本次输入限值" if speed_limit is not None else "板端限值")
        if not stopped() and hall_fault and status[43] == 8:
            clear = run_clear_fault(
                bus,
                node,
                report["uid"],
                expected_faults=hall_fault,
                stopped=stopped,
                progress=progress,
            )
            report["hall_fault_clear"] = clear
            if clear.get("cancelled"):
                report["cancelled"] = True
                return report
            if not clear.get("passed") or clear.get("communication_timeouts"):
                raise Rejected(clear.get("fatal") or "Hall 标定故障清除或通信回读未通过")
            status = read_status()
            saved = _scalar(link, 0, saved=True)
            if (
                status[4:8] != bytes(4)
                or status[43:] != bytes((5, 0))
                or status[24] & required_feedback != required_feedback
            ):
                raise Rejected("Hall 故障清除后，空闲状态或电机端位置反馈无效")
            if (saved["revision"], saved["saved_revision"]) != (revision, revision):
                raise Rejected("Hall 故障清除后，本轮编码器保存修订发生变化")
        if stopped():
            report["cancelled"] = True
            return report
        if speed_limit is not None and not int.from_bytes(caps[:4], "little") & (1 << 14):
            raise Rejected("固件未声明速度参数配置能力")
        limit = _speed_limit(link, speed_limit, report)
        if limit <= 0.0:
            raise Rejected("板端速度限额无效")
        target_limit = limit / ratio if output_coordinates else limit
        report.update(
            speed_limit_rad_s=limit,
            output_speed_limit_rad_s=limit / ratio,
            target_speed_limit_rad_s=target_limit,
        )
        checked_target(target, "板端限值")
        counters = MotionCounters(counter_db, report["uid"], previous, previous_target)
        origin_mrad = struct.unpack_from("<i", status, 12)[0]
        if origin_mrad == -0x80000000:
            raise Rejected("速度测试前机械位置无效")
        origin = origin_mrad / 1000
        if stopped():
            report["cancelled"] = True
            return report
        started = True
        report["enable_attempted"] = True
        link.command(117, bytes((2, 0, 0, 0)))
        deadline = time.monotonic() + 0.25
        while True:
            status = read_status()
            if status[43:] == bytes((6, 2)) and status[4:8] == bytes(4):
                break
            if stopped() or time.monotonic() >= deadline or status[4:8] != bytes(4):
                raise Rejected("速度使能后未进入运行态")
            time.sleep(0.005)

        def set_target(value):
            nonlocal target
            value = speed_value(str(value))
            command_value = checked_target(value, "板端限值")
            magnitude = math.floor(abs(command_value) * 1000 + 0.5)
            scaled = -magnitude if command_value < 0 else magnitude
            link.command(
                116,
                struct.pack("<BB2x4i", 2, int(motor_axis_speed), 0, scaled, 0, 0),
                sequence=counters.target(),
            )
            target = command_value
            report["updates"] += 1
            progress(f"速度模式已使能 · {target_shaft}目标 {value:g} rad/s")

        set_target(target)
        collection_started = time.monotonic()
        end_s = settling.timeout_s if settling else output_test.duration_s if output_test else None
        within_since = previous_sample_s = None
        if settling:
            progress(f"等待实测转速连续 {settling.hold_s:g} 秒进入目标范围")
        with (out / "speed.csv").open("w", newline="", encoding="utf-8") as stream:
            columns = (
                "host_s",
                "elapsed_s",
                "target_rad_s",
                "reference_position_rad",
                "position_rad",
                "reference_speed_rad_s",
                "actual_rad_s",
                "reference_iq_a",
                "iq_a",
                "valid_bits",
                "warnings",
                "state",
                "mode",
                "faults",
                "bus_voltage_v",
                "bus_current_a",
                "motor_temperature_c",
            )
            if output_test is not None:
                columns += ("motion_coordinate", "output_rpm", "bus_input_power_w")
            writer = csv.DictWriter(stream, fieldnames=columns)
            writer.writeheader()
            next_flush = time.monotonic() + 0.25
            while not stopped() and (
                end_s is None or time.monotonic() - collection_started < end_s
            ):
                link.command(118, struct.pack("<I", counters.lease()))
                try:
                    value = commands.get_nowait()
                except queue.Empty:
                    value = None
                if value is not None and not stopped():
                    if settling:
                        raise Rejected("稳速检测期间目标转速须保持固定")
                    set_target(value)
                status = read_status()
                if status[4:8] != bytes(4) or status[43:] != bytes((6, 2)):
                    raise Rejected("速度反馈故障或运行模式改变")
                now = time.monotonic()
                row = speed_feedback(status, target, now - collection_started)
                missing_motion = row["actual_rad_s"] is None or row["position_rad"] is None
                if missing_motion and not row["warnings"] & warning_mask & 1:
                    raise Rejected("速度反馈含无效位置或速度")
                if (
                    travel_deg is not None
                    and row["position_rad"] is not None
                    and abs(row["position_rad"] - origin) / feedback_ratio
                    > math.radians(travel_deg)
                ):
                    raise Rejected("速度运动到达本次可用输出行程")
                if output_test is not None:
                    voltage, current = row["bus_voltage_v"], row["bus_current_a"]
                    row.update(
                        motion_coordinate=report["motion_coordinate"],
                        output_rpm=row["actual_rad_s"] / feedback_ratio * 60 / math.tau
                        if row["actual_rad_s"] is not None
                        else None,
                        bus_input_power_w=voltage * current
                        if voltage is not None and current is not None
                        else None,
                    )
                writer.writerow(dict(host_s=now, **row))
                if settling and "steady_window_s" not in report:
                    elapsed = row["elapsed_s"]
                    relative_error = (
                        abs(row["actual_rad_s"] - target) / abs(target)
                        if row["actual_rad_s"] is not None
                        else math.inf
                    )
                    inside = relative_error <= settling.tolerance or math.isclose(
                        relative_error, settling.tolerance, rel_tol=0, abs_tol=1e-12
                    )
                    if not inside:
                        within_since = None
                    elif (
                        within_since is None
                        or not 0 < elapsed - previous_sample_s <= settling.max_gap_s
                    ):
                        within_since = elapsed
                    elif (
                        elapsed <= settling.timeout_s and elapsed - within_since >= settling.hold_s
                    ):
                        end_s = elapsed + output_test.duration_s
                        report["steady_window_s"] = (elapsed, end_s)
                        progress(f"已进入稳速区，开始记录 {output_test.duration_s:g} 秒")
                    previous_sample_s = elapsed
                if now >= next_flush:
                    stream.flush()
                    next_flush = now + 0.25
                report["samples"] += 1
                report["last_feedback"] = row
                if output_target:
                    display_row = dict(row, output_speed_limit_rad_s=limit / ratio)
                    for key in (
                        "target_rad_s",
                        "reference_speed_rad_s",
                        "actual_rad_s",
                        "reference_position_rad",
                        "position_rad",
                    ):
                        if row[key] is not None:
                            display_row[key] = row[key] / feedback_ratio
                    feedback(display_row)
                else:
                    feedback(row)
                time.sleep(0.05)
        if settling and "steady_window_s" not in report and not stopped():
            report.update(
                settling_timed_out=True,
                fatal=f"{settling.timeout_s:g} 秒内转速未连续 {settling.hold_s:g} 秒进入目标 ±{100 * settling.tolerance:g}%",
            )
        else:
            report["passed"] = True
    except (TimeoutError, OSError, ValueError, Rejected) as exc:
        report["fatal"] = str(exc)
    finally:
        if started:
            try:
                _stop(link, report)
            except (TimeoutError, OSError, ValueError, Rejected) as exc:
                report.update(passed=False, fatal=str(exc))
        report["communication_timeouts"] = link.timeouts
        report["communication_reliability_passed"] = not bool(link.timeouts)
    return report
