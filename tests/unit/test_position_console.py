"""手动位置台架的输出坐标、能力门禁和故障记录回归；不加载设备SDK。"""

import io
import json
import math
import struct
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/bench"))
from position_console import OUTPUT_COORDINATES, Console


def bench_config(**changes):
    """生成假身份台架配置；ratio模拟仍保留的非控制元数据。"""
    return (
        dict(
            node=6,
            uid="01" * 12,
            zero_output_mrad=0,
            max_output_deg=30.0,
            ratio=40,
        )
        | changes
    )


class Device(Console):
    """只替换传输边界；真实Console负责目标编码、回读解析和运行流程。"""

    def __init__(self, **config):
        super().__init__(None, bench_config(**config))
        self.commands = []
        self.info = bytearray(32)
        self.info[:12] = self.uid
        struct.pack_into("<H", self.info, 16, 2)
        struct.pack_into("<I", self.info, 20, 0x10A01)
        self.identity = bytearray(32)
        self.identity[21:23] = bytes((6, 1))
        self.caps = struct.pack("<I6H", OUTPUT_COORDINATES, 1 << 3, 64, 46, 0, 500, 500)
        self.feedback = bytearray(45)
        struct.pack_into("<H", self.feedback, 24, 0xA)
        self.feedback[42:] = bytes((6, 5, 0))

    def request(self, kind, make_payload):
        self.sequence += 1
        payload = make_payload(self.sequence)
        self.commands.append((kind, payload))
        if kind == 1:
            return bytes(self.info if struct.unpack("<IIHH", payload)[2] == 0 else self.identity)
        if kind == 2:
            return self.caps
        if kind == 108:
            return bytes(self.feedback)
        if kind == 117:
            self.feedback[43:] = bytes((6, 3))
        elif kind == 110:
            self.feedback[43:] = bytes((5, 0))
        return bytes(4)

    def set_position(self, position):
        struct.pack_into("<i", self.feedback, 12, position)

    def targets(self):
        return [struct.unpack("<B3x4i", p) for kind, p in self.commands if kind == 116]


class PositionConsoleTest(unittest.TestCase):
    def setUp(self):
        self.output = io.StringIO()
        self.redirect = redirect_stdout(self.output)
        self.redirect.__enter__()
        self.addCleanup(self.redirect.__exit__, None, None, None)

    def events(self):
        return [
            json.loads(line) for line in self.output.getvalue().splitlines() if line.startswith("{")
        ]

    def test_old_zero_config_is_rejected_even_when_new_field_also_exists(self):
        for config in (
            dict(node=6, uid="01" * 12, zero_motor_mrad=0, ratio=40, max_output_deg=30),
            bench_config(zero_motor_mrad=0),
        ):
            with (
                self.subTest(config=config),
                self.assertRaisesRegex(ValueError, "zero_output_mrad"),
            ):
                Console(None, config)

    def test_invalid_coordinate_configuration_is_rejected(self):
        for changes in (
            dict(zero_output_mrad=-2147483648),
            dict(zero_output_mrad=2147483648),
            dict(zero_output_mrad=0.5),
            dict(zero_output_mrad=True),
            dict(max_output_deg=math.inf),
            dict(max_output_deg=0),
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                Device(**changes)

    def test_coordinate_capability_required_before_motion(self):
        device = Device()
        with self.assertRaisesRegex(RuntimeError, "输出坐标能力"):
            device.start()
        device.caps = struct.pack("<I6H", 1 << 27, 1 << 3, 64, 46, 0, 500, 500)
        with self.assertRaisesRegex(RuntimeError, "bit26"):
            device.verify_device()
        self.assertFalse(any(kind in (116, 117) for kind, _ in device.commands))

    def test_wrong_identity_or_mode_never_starts(self):
        for wrong in ("uid", "node", "role", "mode"):
            device = Device()
            if wrong == "uid":
                device.info[0] ^= 1
            elif wrong == "node":
                device.identity[21] = 7
            elif wrong == "role":
                device.identity[22] = 2
            else:
                device.caps = struct.pack("<I6H", OUTPUT_COORDINATES, 1 << 2, 64, 46, 0, 500, 500)
            with self.subTest(wrong=wrong), self.assertRaises(RuntimeError):
                device.verify_device()
            self.assertFalse(any(kind in (116, 117) for kind, _ in device.commands))

    def test_start_holds_output_position_and_one_degree_is_not_multiplied(self):
        device = Device(zero_output_mrad=100)
        device.set_position(250)
        device.verify_device()
        device.start()
        self.assertEqual(device.targets(), [(3, 250, 0, 0, 0)])
        self.assertIn((117, bytes((3, 0, 0, 0))), device.commands)
        device.move(1)
        self.assertEqual(device.targets()[-1], (3, 117, 0, 0, 0))
        device.move(-1)
        self.assertEqual(device.targets()[-1], (3, 83, 0, 0, 0))

    def test_output_readback_is_not_divided_by_ratio(self):
        device = Device(zero_output_mrad=100)
        device.set_position(1100)
        device.verify_device()
        device.show()
        self.assertIn("输出侧=+57.296°", self.output.getvalue())

    def test_initial_output_travel_limit_still_prevents_start(self):
        device = Device()
        device.set_position(600)
        device.verify_device()
        with self.assertRaisesRegex(RuntimeError, "行程"):
            device.start()
        self.assertFalse(any(kind == 117 for kind, _ in device.commands))

    def test_invalid_feedback_and_sentinel_prevent_start(self):
        for valid, position in ((0, 100), (2, -2147483648)):
            device = Device()
            device.set_position(position)
            struct.pack_into("<H", device.feedback, 24, valid)
            device.verify_device()
            with self.subTest(valid=valid), self.assertRaisesRegex(RuntimeError, "有效位置"):
                device.start()
            self.assertFalse(any(kind == 117 for kind, _ in device.commands))

    def test_invalid_target_or_travel_limit_does_not_send_target(self):
        device = Device()
        device.verify_device()
        device.start()
        previous = device.targets()
        for angle in (30.001, -30.001, math.nan, math.inf):
            with self.subTest(angle=angle), self.assertRaises(ValueError):
                device.move(angle)
        self.assertEqual(device.targets(), previous)

    def test_line_range_is_checked_after_adding_output_origin(self):
        device = Device(zero_output_mrad=2147483640)
        device.set_position(2147483640)
        device.verify_device()
        device.start()
        previous = device.targets()
        with self.assertRaisesRegex(ValueError, "线路范围"):
            device.move(1)
        self.assertEqual(device.targets(), previous)

    def test_warning_and_missing_measurements_keep_existing_session(self):
        device = Device()
        device.verify_device()
        device.start()
        struct.pack_into("<H", device.feedback, 24, 0x1000)
        device.set_position(-2147483648)
        device.renew()
        event = self.events()[-1]
        self.assertTrue(device.active)
        self.assertFalse(any(kind == 110 for kind, _ in device.commands))
        self.assertEqual(event["fault_bits"], "0x00000000")
        self.assertEqual(event["warning_bits"], "0x1")
        self.assertEqual(event["valid_bits"], "0x000")
        self.assertEqual(event["warning_text"], "快采样停更")

    def test_fault_and_warning_0x1000_log_distinct_fields_and_version(self):
        device = Device()
        device.verify_device()
        struct.pack_into("<I", device.feedback, 4, 0x1000)
        struct.pack_into("<H", device.feedback, 24, 0x100A)
        device.status()
        event = self.events()[-1]
        self.assertEqual(event["fault_bits"], "0x00001000")
        self.assertEqual(event["warning_bits"], "0x1")
        self.assertEqual(event["valid_bits"], "0x00A")
        self.assertEqual(event["app_version"], "0x00010A01")
        self.assertEqual(event["hardware"], 2)
        self.assertEqual(event["raw_feedback_hex"], bytes(device.feedback).hex())
        self.assertIn("其他未分类故障", event["fault_text"])
        self.assertIn("快采样", event["warning_text"])

    def test_bit16_label_uses_device_version(self):
        for version, text in ((0x10A01, "母线过流"), (0x10900, "电机绕组热保护")):
            device = Device()
            struct.pack_into("<I", device.info, 20, version)
            struct.pack_into("<I", device.feedback, 4, 1 << 16)
            device.verify_device()
            device.status()
            self.assertEqual(self.events()[-1]["fault_text"], text)

    def test_diagnostic_repeats_only_on_metadata_change_or_explicit_status(self):
        device = Device()
        device.verify_device()
        device.status()
        device.set_position(10)
        device.status()
        self.assertEqual(len(self.events()), 1)
        struct.pack_into("<H", device.feedback, 24, 0x400A)
        device.status()
        self.assertEqual(len(self.events()), 2)
        device.show()
        self.assertEqual(len(self.events()), 3)

    def test_manual_quit_and_invalid_move_both_stop_confirmed_session(self):
        for commands in ("start\nmove 1\nquit\n", "start\nmove 31\n"):
            device = Device()
            with self.subTest(commands=commands), patch("sys.stdin", io.StringIO(commands)):
                if "31" in commands:
                    with self.assertRaises(ValueError):
                        device.serve()
                else:
                    device.serve()
            self.assertEqual(device.commands[-2:], [(110, b""), (108, b"")])
            self.assertFalse(device.active)

    def test_real_fault_during_move_still_requests_stop(self):
        device = Device()
        request = device.request

        def fault_on_move(kind, make_payload):
            result = request(kind, make_payload)
            if kind == 116 and len(device.targets()) == 2:
                struct.pack_into("<I", device.feedback, 4, 0x1000)
                device.feedback[43:] = bytes((8, 0))
            return result

        with (
            patch.object(device, "request", side_effect=fault_on_move),
            patch("sys.stdin", io.StringIO("start\nmove 1\nquit\n")),
            self.assertRaisesRegex(RuntimeError, "fault_bits=0x00001000"),
        ):
            device.serve()
        self.assertEqual(device.commands[-2:], [(110, b""), (108, b"")])
        self.assertFalse(device.active)
        self.assertTrue(any(event["fault_bits"] == "0x00001000" for event in self.events()))


if __name__ == "__main__":
    unittest.main()
