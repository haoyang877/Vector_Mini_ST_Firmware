"""故障位、单次显式清除与回读确认，不访问硬件。"""

import struct
import sys
import unittest
from functools import partial
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/bench"))
import can_motor_operations as ops


class FaultLink:
    def __init__(self, states, reply=b"\0" * 4, uid="01" * 12, *, app_version=0, hardware=0):
        self.states = list(states)
        self.reply, self.uid = reply, uid
        self.requests, self.timeouts = [], {}
        self.app_version, self.hardware = app_version, hardware

    def request(self, kind, *, page=None):
        self.requests.append((kind, page))
        if kind == 1:
            data = bytearray(32)
            if page == 0:
                data[:12] = bytes.fromhex(self.uid)
                struct.pack_into("<H", data, 16, self.hardware)
                struct.pack_into("<I", data, 20, self.app_version)
            else:
                data[21:23] = bytes((6, 1))
            return data
        if kind == 107:
            if isinstance(self.reply, Exception):
                self.timeouts[kind] = 1
                raise self.reply
            return self.reply
        raise AssertionError(f"Unexpected write {kind}")

    def status(self):
        value = self.states.pop(0) if len(self.states) > 1 else self.states[0]
        data = bytearray(45)
        struct.pack_into("<I", data, 4, value[0])
        data[42:] = bytes((6, value[1], value[2]))
        return data


class FaultClearTests(unittest.TestCase):
    def run_clear(self, link, **kwargs):
        clock = [0.0]

        def sleep(seconds):
            clock[0] += seconds

        with (
            patch.object(ops, "Link", return_value=link),
            patch.object(ops.time, "monotonic", side_effect=lambda: clock[0]),
            patch.object(ops.time, "sleep", side_effect=sleep),
        ):
            return ops.run_clear_fault(None, 6, "01" * 12, **kwargs)

    def test_combined_fault_names_and_unknown_bits(self):
        describe = partial(ops.describe_faults, app_version=0x10604, hardware=1)
        self.assertEqual(describe(0), "无故障")
        self.assertEqual(describe(0x20), "编码器故障")
        self.assertEqual(describe(0x200), "配置/标定错误")
        self.assertEqual(describe(0x600), "参数非法")
        self.assertEqual(describe(0x2200), "编码器未标定")
        self.assertEqual(describe(0x0010), "MCU过温")
        self.assertEqual(describe(0x10000), "电机绕组热保护")
        text = describe(0x80000021)
        self.assertIn("过流", text)
        self.assertIn("编码器故障", text)
        self.assertIn("0x80000000", text)
        self.assertIn("其他", describe(1 << 12))

    def test_single_clear_waits_for_actual_idle_and_zero(self):
        link = FaultLink([(32, 8, 0), (32, 8, 0), (0, 5, 0)], struct.pack("<HH", 1, 0))
        report = self.run_clear(link)
        self.assertTrue(report["passed"])
        self.assertEqual(report["before"]["faults"], 32)
        self.assertEqual(report["after"]["faults"], 0)
        self.assertEqual(link.requests.count((107, None)), 1)

    def test_calibration_details_replace_only_their_own_group_name(self):
        describe = partial(ops.describe_faults, app_version=0x10A03, hardware=2)
        cases = (
            (18, 14, "电流零偏校准故障"),
            (19, 15, "相电阻辨识故障"),
            (20, 15, "相电感辨识故障"),
            (21, 15, "摩擦辨识故障"),
            (22, 14, "齿槽补偿标定故障"),
            (23, 14, "线性Hall标定故障"),
            (24, 14, "标定结果保存故障"),
            (25, 14, "标定超速"),
        )
        for bit, group, name in cases:
            with self.subTest(bit=bit):
                self.assertEqual(describe((1 << bit) | (1 << group)), name)
                self.assertEqual(describe(1 << bit), name)
        self.assertEqual(describe(1 << 14), "电流校零/角度标定故障")
        self.assertEqual(describe(1 << 15), "电气辨识故障")
        bits = (1 << 12) | (1 << 14) | (1 << 15) | (1 << 18) | (1 << 24) | (1 << 26)
        self.assertEqual(
            describe(bits),
            "温度传感器或其他未分类故障、电气辨识故障、电流零偏校准故障、标定结果保存故障、未知故障位0x04000000",
        )
        bits |= 1 << 19
        self.assertNotIn("电气辨识故障", describe(bits))
        self.assertIn("相电阻辨识故障", describe(bits))
        self.assertIn("未识别故障", describe(bits, include_codes=False))

    def test_unknown_encoding_preserves_raw_bits_without_guessing_names(self):
        for hardware, version in ((0, 0), (2, 0), (0, 0x10B00), (3, 0x10700), (1, 0xFFFFFFFF)):
            for include_codes in (False, True):
                context = dict(app_version=version, hardware=hardware, include_codes=include_codes)
                self.assertEqual(ops.describe_faults(0, **context), "无故障")
                self.assertEqual(
                    ops.describe_faults(0xC000, **context), "0x0000C000（故障编码版本未知）"
                )

    def test_hall_candidate_rejects_other_details_and_concurrent_faults(self):
        version = dict(app_version=0x10A03, hardware=2)
        self.assertTrue(ops.is_hall_calibration_fault_candidate(0x4000, **version))
        self.assertTrue(ops.is_hall_calibration_fault_candidate(0x804000, **version))
        for bits in (0, 1 << 23, 0x804001, 0x805000, 0x804000 | (1 << 26)):
            self.assertFalse(ops.is_hall_calibration_fault_candidate(bits, **version))
        for bit in (18, 19, 20, 21, 22, 24, 25):
            self.assertFalse(
                ops.is_hall_calibration_fault_candidate(0x4000 | (1 << bit), **version)
            )
            self.assertFalse(
                ops.is_hall_calibration_fault_candidate(0x804000 | (1 << bit), **version)
            )

    def test_new_detail_clear_requires_the_complete_archived_fault_value(self):
        for actual, expected, sent in ((0x804000, 0x804000, True), (0x805000, 0x804000, False)):
            with self.subTest(actual=actual):
                link = FaultLink([(actual, 8, 0), (0, 5, 0)], app_version=0x10A03, hardware=2)
                report = self.run_clear(link, expected_faults=expected)
                self.assertEqual(report["clear_sent"], sent)
                self.assertEqual((107, None) in link.requests, sent)

    def test_v2_bitmap_gates_all_remapped_bits_on_hardware_and_version(self):
        for hardware, before, current in ((2, 0x10AFF, 0x10B00), (1, 0x106FF, 0x10700)):
            with self.subTest(hardware=hardware):
                legacy = dict(app_version=before, hardware=hardware)
                v2 = dict(app_version=current, hardware=hardware)
                for bit, old_name, new_name in (
                    (12, "温度传感器或其他未分类故障", "自检超时"),
                    (14, "电流校零/角度标定故障", "电机绕组热保护"),
                    (15, "电气辨识故障", "快采样持续停滞"),
                ):
                    self.assertEqual(ops.describe_faults(1 << bit, **legacy), old_name)
                    self.assertEqual(ops.describe_faults(1 << bit, **v2), new_name)
                self.assertEqual(
                    ops.describe_faults((1 << 12) | (1 << 14) | (1 << 15) | (1 << 23), **v2),
                    "自检超时、电机绕组热保护、快采样持续停滞、线性Hall标定故障",
                )
                for bit, name in (
                    (3, "电压模式电流超限"),
                    (7, "极对数非法"),
                    (8, "无感控制故障"),
                    (9, "控制执行异常"),
                    (11, "温度传感器故障"),
                    (16, "母线过流"),
                    (26, "电气测量持续无效"),
                    (27, "电机NTC持续无效或过期"),
                    (28, "外环持续延迟"),
                    (31, "未知内部故障"),
                ):
                    self.assertEqual(ops.describe_faults(1 << bit, **v2), name)
                self.assertEqual(
                    ops.describe_faults((1 << 29) | (1 << 30) | (1 << 31), **v2),
                    "未知内部故障、未知故障位0x60000000",
                )
                self.assertEqual(
                    ops.describe_faults((1 << 9) | (1 << 10), **v2), "控制执行异常、参数非法"
                )

    def test_versioned_hall_candidate_and_clear_never_accept_v2_winding_heat(self):
        for hardware, version in ((2, 0x10B00), (1, 0x10700), (2, 0), (0, 0x10B00), (3, 0x10B00)):
            known = hardware in (1, 2) and version != 0
            for bits in (0x20, 0x4000, 0x804000, 0x800000, 0x800001, 0xC00000):
                with self.subTest(hardware=hardware, version=version, bits=bits):
                    context = dict(app_version=version, hardware=hardware)
                    self.assertEqual(
                        ops.is_hall_calibration_fault_candidate(bits, **context),
                        known and bits == 0x800000,
                    )
                    link = FaultLink([(bits, 8, 0), (0, 5, 0)], **context)
                    report = self.run_clear(link, expected_faults=bits)
                    allowed = known and bits in (0x20, 0x800000)
                    self.assertEqual(report["clear_sent"], allowed)
                    self.assertEqual((107, None) in link.requests, allowed)

    def test_retired_fault_bits_keep_historical_decode_without_reusing_numbers(self):
        retired = (
            (4, "MCU过温"),
            (7, "极对数非法"),
            (11, "温度传感器故障"),
            (14, "电机绕组热保护"),
            (28, "外环持续延迟"),
        )
        for hardware, previous, current in ((1, 0x10700, 0x10701), (2, 0x10B00, 0x10B01)):
            for bit, name in retired:
                with self.subTest(hardware=hardware, bit=bit):
                    self.assertEqual(
                        ops.describe_faults(1 << bit, hardware=hardware, app_version=previous), name
                    )
                    self.assertEqual(
                        ops.describe_faults(1 << bit, hardware=hardware, app_version=current),
                        f"未知故障位0x{1 << bit:08X}",
                    )
            self.assertEqual(
                ops.describe_faults(0xD0804891, hardware=hardware, app_version=current),
                "过流、线性Hall标定故障、未知内部故障、未知故障位0x50004890",
            )
            self.assertFalse(
                ops.is_hall_calibration_fault_candidate(
                    0x4000, hardware=hardware, app_version=current
                )
            )
            self.assertTrue(
                ops.is_hall_calibration_fault_candidate(
                    0x800000, hardware=hardware, app_version=current
                )
            )

    def test_v22_retirement_keeps_old_names_and_exposes_reserved_bits(self):
        for hardware, old, new in ((1, 0x10701, 0x10800), (2, 0x10B01, 0x10C00)):
            for bit, name in ((3, "电压模式电流超限"), (12, "自检超时"), (26, "电气测量持续无效")):
                self.assertEqual(
                    ops.describe_faults(1 << bit, hardware=hardware, app_version=old), name
                )
                self.assertEqual(
                    ops.describe_faults(1 << bit, hardware=hardware, app_version=new),
                    f"未知故障位0x{1 << bit:08X}",
                )
            self.assertEqual(
                ops.describe_faults(0x94005899, hardware=hardware, app_version=new),
                "过流、未知内部故障、未知故障位0x14005898",
            )
            self.assertEqual(
                ops.describe_faults(1 << 13, hardware=hardware, app_version=new), "编码器未标定"
            )
            self.assertEqual(
                ops.describe_warnings(2, hardware=hardware, app_version=old), "电气测量无效"
            )
            self.assertEqual(
                ops.describe_warnings(2, hardware=hardware, app_version=new), "未知告警位0x2"
            )
            self.assertTrue(ops.uses_feedback_v2_2(hardware=hardware, app_version=new))
            self.assertFalse(ops.uses_feedback_v2_2(hardware=hardware, app_version=old))
        self.assertFalse(ops.uses_feedback_v2_2(hardware=0, app_version=0x10C00))
        self.assertEqual(ops.describe_warnings(2), "未知告警位0x2")

    def test_v23_retires_fast_sample_fault_and_warning_only_at_new_boundary(self):
        for hardware, old, new in ((1, 0x10800, 0x10801), (2, 0x10C00, 0x10C01)):
            context = {"hardware": hardware, "app_version": new}
            legacy = {"hardware": hardware, "app_version": old}
            self.assertTrue(ops.uses_feedback_v2_2(**legacy))
            self.assertFalse(ops.uses_feedback_v2_3(**legacy))
            self.assertTrue(ops.uses_feedback_v2_3(**context))
            self.assertEqual(ops.describe_faults(1 << 15, **legacy), "快采样持续停滞")
            self.assertEqual(
                ops.describe_faults(0x9400D899, **context),
                "过流、未知内部故障、未知故障位0x1400D898",
            )
            self.assertEqual(ops.describe_warnings(1, **legacy), "快采样停更")
            self.assertEqual(
                ops.describe_warnings(15, **context),
                "电机NTC无效或过期、外环延迟、未知告警位0x3",
            )
        self.assertFalse(ops.uses_feedback_v2_3(hardware=0, app_version=0x10C01))

    def test_v24_retires_control_and_ntc_faults_and_keeps_outer_warning(self):
        for hardware, old, new in ((1, 0x10801, 0x10802), (2, 0x10C01, 0x10C02)):
            context = {"hardware": hardware, "app_version": new}
            legacy = {"hardware": hardware, "app_version": old}
            self.assertFalse(ops.uses_feedback_v2_4(**legacy))
            self.assertTrue(ops.uses_feedback_v2_4(**context))
            self.assertTrue(ops.uses_feedback_v2_2(**context))
            self.assertTrue(ops.uses_feedback_v2_3(**context))
            self.assertEqual(
                ops.describe_faults(0x08000200, **legacy), "控制执行异常、电机NTC持续无效或过期"
            )
            self.assertEqual(
                ops.describe_faults(0x9C00DA99, **context),
                "过流、未知内部故障、未知故障位0x1C00DA98",
            )
            self.assertEqual(ops.describe_faults(1 << 17, **context), "电机NTC过温")
            self.assertEqual(ops.describe_warnings(12, **legacy), "电机NTC无效或过期、外环延迟")
            self.assertEqual(ops.describe_warnings(15, **context), "外环延迟、未知告警位0x7")
        self.assertFalse(ops.uses_feedback_v2_4(hardware=0, app_version=0x10C02))
        self.assertFalse(ops.uses_feedback_v2_4(hardware=2, app_version=0x1000000))

    def test_ack_is_not_success_when_source_remains(self):
        report = self.run_clear(FaultLink([(32, 8, 0)]))
        self.assertFalse(report["passed"])
        self.assertFalse(report["cleared"])
        self.assertEqual(report["after"]["faults"], 32)

    def test_rejected_clear_preserves_result_and_state(self):
        report = self.run_clear(FaultLink([(32, 8, 0)], struct.pack("<HH", 5, 9)))
        self.assertFalse(report["passed"])
        self.assertEqual((report["result"], report["detail"]), (5, 9))
        self.assertEqual(report["after"]["faults"], 32)

    def test_lost_ack_does_not_resend_or_hide_timeout(self):
        link = FaultLink([(32, 8, 0), (0, 5, 0)], TimeoutError("ACK lost"))
        report = self.run_clear(link)
        self.assertTrue(report["cleared"])
        self.assertFalse(report["passed"])
        self.assertEqual(report["communication_timeouts"], {107: 1})
        self.assertEqual(link.requests.count((107, None)), 1)

    def test_uid_change_prevents_write(self):
        link = FaultLink([(32, 8, 0)], uid="02" * 12)
        report = self.run_clear(link)
        self.assertTrue(report["identity_changed"])
        self.assertFalse(report["clear_sent"])
        self.assertNotIn((107, None), link.requests)

    def test_active_state_prevents_write(self):
        for state, mode in ((6, 2), (4, 0), (5, 2)):
            with self.subTest(state=state, mode=mode):
                link = FaultLink([(32, state, mode)])
                self.assertFalse(self.run_clear(link)["clear_sent"])
                self.assertNotIn((107, None), link.requests)

    def test_no_fault_or_cancel_does_not_write(self):
        clean = FaultLink([(0, 5, 0)])
        self.assertTrue(self.run_clear(clean)["passed"])
        self.assertNotIn((107, None), clean.requests)
        cancelled = FaultLink([(32, 8, 0)])
        self.assertTrue(self.run_clear(cancelled, stopped=lambda: True)["cancelled"])
        self.assertNotIn((107, None), cancelled.requests)


if __name__ == "__main__":
    unittest.main()
