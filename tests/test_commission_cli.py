"""5D 通用电机驱动平台产线 CLI 离线单元测试（纯内存仿真，零硬件访问）。"""

from __future__ import annotations

import json
import math
import struct
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import commission_cli as cli  # noqa: E402


class TestCommissionCliOffline(unittest.TestCase):
    """验证 5D 产线 CLI 参数字典、协议编解码、标定流程、安全门禁与频谱验收。"""

    def setUp(self) -> None:
        self.catalog = cli.ParamCatalog()
        self.mock = cli.Mock5dAxisTransport(node=7, catalog=self.catalog)
        self.client = cli.Platform5dClient(self.mock, 7, catalog=self.catalog)

    def test_param_catalog_resolution_and_codec(self) -> None:
        """单一数据源 params.def 须能按名称和十六进制 ID 解析并无损编解码。"""
        self.assertGreaterEqual(len(self.catalog.entries), 50)
        entry_by_name = self.catalog.resolve("cogging_comp_gain")
        entry_by_hex = self.catalog.resolve("0x0206")
        self.assertEqual(entry_by_name, entry_by_hex)
        self.assertEqual(entry_by_name.type_code, 2)

        bits_f = cli.encode_param_bits(2, 0.85)
        self.assertAlmostEqual(float(cli.decode_param_bits(2, bits_f)), 0.85, places=5)
        bits_i = cli.encode_param_bits(1, -1)
        self.assertEqual(cli.decode_param_bits(1, bits_i), -1)
        with self.assertRaises(ValueError):
            cli.encode_param_bits(2, float("nan"))

    def test_identify_caps_state_and_uid_guard(self) -> None:
        """三页身份查询、能力表、44B 遥测解码与 UID 强校验须一致生效。"""
        info = self.client.identify(expected_uid=self.mock.uid)
        self.assertEqual(info["node"], 7)
        self.assertEqual(info["role"], 1)
        self.assertEqual(info["boot_state"], 1)
        self.assertEqual(info["target_layout"]["app_base"], "0x08004000")

        with self.assertRaises(ValueError):
            self.client.identify(expected_uid=bytes(12))

        caps = self.client.get_caps()
        self.assertEqual(caps["max_full_frame"], 64)

        state = self.client.get_state()
        self.assertEqual(state.state, 5)
        self.assertEqual(state.fault_bits, 0)
        self.assertAlmostEqual(state.vbus_v or 0.0, 28.0, places=2)
        self.assertIn("ROTOR_ONLINE", cli.decode_health_flags(state.sensor_health))

    def test_param_rw_save_and_restore(self) -> None:
        """5D 2 字节原生 ID 参数读写、保存与恢复默认须完整闭环。"""
        self.client.write_param("cogging_comp_gain", 0.75)
        _, val = self.client.read_param("0x0206")
        self.assertAlmostEqual(float(val), 0.75, places=5)

        self.client.save_params()
        self.assertEqual(self.mock.saved_count, 1)

        self.client.restore_defaults()
        _, restored = self.client.read_param("cogging_comp_gain")
        self.assertAlmostEqual(float(restored), 1.0, places=5)

    def test_freeze_frame_present_and_absent(self) -> None:
        """Type 128 故障黑匣子在无故障返回 None，有冻结帧时完整解码 64B。"""
        self.assertIsNone(self.client.read_freeze_frame())

        raw = cli.FREEZE_FRAME_STRUCT.pack(
            cli.FREEZE_FRAME_MAGIC,
            0x00000004,  # OV
            0x00000004,
            12345,
            (1 << 8) | 2,
            16384,
            3450,
            100,
            -50,
            -50,
            0,
            120,
            10,
            450,
            420,
            455,
            32768,
            32768,
            32768,
            0x0007,
            1.25,
            -0.5,
            80,
            0x0001,
            0xAABBCCDD,
        )
        self.mock.freeze_frame = raw
        ff = self.client.read_freeze_frame()
        self.assertIsNotNone(ff)
        assert ff is not None
        self.assertEqual(ff["first_fault_bit"], "0x00000004")
        self.assertAlmostEqual(ff["vbus_v"], 34.5, places=2)
        self.assertAlmostEqual(ff["elec_angle_deg"], 90.0, places=2)
        self.assertAlmostEqual(ff["joint_pos_rad"], 1.25, places=4)

    def test_commissioning_sequence_and_fault_abort_safety(self) -> None:
        """正常标定应推进到 IDLE；中途故障须自动取消任务并下发 Type 110 关波。"""
        progress_log: list[tuple[str, int]] = []
        res = self.client.run_commissioning_task(
            "cogging",
            poll_interval_s=0.0,
            on_progress=lambda name, pct: progress_log.append((name, pct)),
        )
        self.assertTrue(res["passed"])
        self.assertEqual(res["task_id"], 9)
        self.assertTrue(any(pct == 100 for _, pct in progress_log))

        zero_res = self.client.run_commissioning_task("set-zero", poll_interval_s=0.0)
        self.assertTrue(zero_res["passed"])
        self.assertTrue(self.mock.sensor_health & (1 << 3))

        # 注入故障：必须触发异常且自动执行 cancel + stop
        self.mock.fail_task_id = 4
        with self.assertRaises(RuntimeError):
            self.client.run_commissioning_task("rotor-lut", poll_interval_s=0.0)
        self.assertGreaterEqual(self.mock.cancel_count, 1)
        self.assertGreaterEqual(self.mock.stop_count, 1)

    def test_cogging_verification_metrics_and_gain_restore(self) -> None:
        """齿槽补偿闭环对比验收须准确计算 24 槽主频 dB 抑制并恢复原增益与停机。"""
        self.client.write_param("cogging_comp_gain", 0.65)
        eval_res = cli.run_cogging_verification(
            self.client,
            speed_rad_s=0.25,
            settle_s=0.4,
            measure_s=1.0,
            sample_interval_s=0.0,
            cogging_order=24,
            min_tone_db=15.0,
            min_rms_reduction_pct=50.0,
            clock=self.mock.clock,
        )
        self.assertTrue(eval_res["passed"])
        self.assertAlmostEqual(
            eval_res["target_freq_hz"], 24.0 * 40.0 * 0.25 / (2.0 * math.pi), places=1
        )
        self.assertGreater(eval_res["tone_suppression_db"], 22.0)
        self.assertGreater(eval_res["rms_reduction_pct"], 85.0)
        # 验收结束后须已关波并恢复原增益 0.65
        self.assertEqual(self.mock.state, 5)
        _, restored_gain = self.client.read_param("cogging_comp_gain")
        self.assertAlmostEqual(float(restored_gain), 0.65, places=5)

    def test_motion_safety_guard_blocks_unconfirmed_cli(self) -> None:
        """未显式声明 --confirm-motion-safe 时，转动类标定与齿槽验收须直接拒绝。"""
        with self.assertRaises(RuntimeError):
            cli.main(["calibrate", "--node", "7", "--suite", "cogging-only"])
        with self.assertRaises(RuntimeError):
            cli.main(["verify-cogging", "--node", "7"])
        with self.assertRaises(RuntimeError):
            cli.main(["verify-motion", "--node", "7"])
        with self.assertRaises(RuntimeError):
            cli.main(["scope", "--node", "7", "--pulse-torque-nm", "2.0"])

    def test_cli_check_offline_and_params_list(self) -> None:
        """check-offline 须完整跑通并输出合法 JSON 证据报告，不接触任何硬件。"""
        with tempfile.TemporaryDirectory() as tmp:
            out_path = Path(tmp) / "offline_report.json"
            rc = cli.main(["check-offline", "--out", str(out_path)])
            self.assertEqual(rc, 0)
            data = json.loads(out_path.read_text(encoding="utf-8"))
            self.assertFalse(data["hardware_contacted"])
            self.assertTrue(data["passed"])
            self.assertGreaterEqual(data["param_count"], 50)
            self.assertTrue(data["cogging_verification"]["passed"])

        # params list 纯离线列出参数表
        self.assertEqual(cli.main(["params", "list"]), 0)

    def test_decode_feedback_invalid_sentinel_handling(self) -> None:
        """44B 反馈中 valid_bits 清零的槽位应解码为 None 而非错误哨兵数值。"""
        buf = bytearray(44)
        struct.pack_into("<HHI", buf, 0, 0, 1, 0)
        struct.pack_into("<4i", buf, 8, -0x80000000, -0x80000000, -0x80000000, -0x80000000)
        struct.pack_into("<H", buf, 24, 0)
        struct.pack_into("<7h", buf, 26, -32768, -32768, -32768, -32768, -32768, -32768, -32768)
        struct.pack_into("<4B", buf, 40, 7, 5, 0, 0)
        snap = cli.decode_feedback_44b(bytes(buf))
        self.assertIsNone(snap.joint_pos_rad)
        self.assertIsNone(snap.joint_vel_rad_s)
        self.assertIsNone(snap.vbus_v)
        self.assertIsNone(snap.iq_a)

    def test_diagnostics_and_self_test(self) -> None:
        """Type 129 DWT 耗时审计（含峰值重置）与 task_id=8 首板安全自检须完整闭环。"""
        d0 = self.client.get_diagnostics(reset_peaks=False)
        self.assertEqual(d0["dwt"]["cpu_mhz"], 180)
        self.assertEqual(d0["dwt"]["fast_max_cycles"], 2650)
        self.assertEqual(d0["dwt"]["fast_sensor_cycles"], 1350)
        self.assertAlmostEqual(d0["dwt"]["fast_sensor_us"], 7.5, places=2)
        self.assertGreater(d0["dwt"]["fast_ctrl_us"], 4.0)
        self.assertFalse(d0["hw_check"]["completed"])

        step = self.client.run_commissioning_task("self-test", poll_interval_s=0.0)
        self.assertTrue(step["passed"])
        self.assertEqual(step["task_id"], 8)

        d1 = self.client.get_diagnostics(reset_peaks=True)
        self.assertTrue(d1["hw_check"]["completed"])
        self.assertTrue(d1["hw_check"]["passed"])
        self.assertEqual(d1["hw_check"]["pass_mask"], "0x00FF")

        d2 = self.client.get_diagnostics(reset_peaks=False)
        self.assertEqual(d2["dwt"]["fast_max_cycles"], 2150)

        # 确认 UpgradeClient 升级入口方法契约与 _cmd_ota 调用保持一致
        self.assertTrue(callable(getattr(cli.UpgradeClient, "run", None)))

    def test_scope_capture_spectrum_html_and_mutex(self) -> None:
        """Type 130 片上录波须支持 on-run 触发、2样本/帧导出、频谱与 HTML 渲染及标定互斥。"""
        st_armed = self.client.scope_arm(trigger="on-run", decim=5, count=128)
        self.assertEqual(st_armed["state_name"], "ARMED")
        self.assertEqual(st_armed["sample_rate_hz"], 4000)

        # 下发控制帧进入 RUN 后自动捕获完成
        self.client.send_control(2, 0.5)
        st_ready = self.client.scope_wait_ready(timeout_s=0.5, poll_interval_s=0.0)
        self.assertEqual(st_ready["state_name"], "READY")
        self.assertEqual(st_ready["captured_count"], 128)

        data = self.client.scope_fetch()
        self.assertEqual(data["sample_count"], 128)
        self.assertEqual(data["sample_rate_hz"], 4000)
        self.assertAlmostEqual(data["samples"][0]["iq_ref_a"], 1.0, places=3)

        spec = cli.compute_scope_spectrum(data["samples"], data["sample_rate_hz"])
        self.assertAlmostEqual(spec["peak_freq_hz"], 125.0, delta=35.0)

        with tempfile.TemporaryDirectory() as tmp:
            html_path = Path(tmp) / "scope.html"
            cli.render_scope_html(data, html_path, title="Unit Test Scope")
            text = html_path.read_text(encoding="utf-8")
            self.assertIn("Unit Test Scope", text)
            self.assertIn("iq_meas_a", text)

        st_idle = self.client.scope_stop()
        self.assertEqual(st_idle["state_name"], "IDLE")

        # 标定态 (state=4) 武装示波器须被拒绝（6 KiB ServiceScratch 互斥）
        self.mock.state = 4
        with self.assertRaises(RuntimeError):
            self.client.scope_arm(trigger="immediate", decim=1, count=32)

    def test_verify_motion_and_param_restore(self) -> None:
        """verify-motion 须跑通 OTG/MIT/DOB 抗扰/DOB 碰撞与恢复，并无损还原临时参数。"""
        self.client.write_param("pos_kp", 11.5)
        self.client.write_param("load_dob_comp_gain", 0.35)
        res = cli.run_motion_verification(
            self.client,
            dt_s=0.0,
            clock=self.mock.clock,
            sleep_fn=lambda _s: None,
        )
        self.assertTrue(res["passed"])
        self.assertTrue(res["otg"]["passed"])
        self.assertTrue(res["mit"]["passed"])
        self.assertTrue(res["dob_rejection"]["passed"])
        self.assertTrue(res["dob_collision"]["passed"])
        self.assertEqual(res["dob_collision"]["freeze_frame_first_fault"], "0x00010000")

        # 退出后须已关波并完整还原原有参数
        self.assertEqual(self.mock.state, 5)
        _, kp_after = self.client.read_param("pos_kp")
        _, dob_after = self.client.read_param("load_dob_comp_gain")
        self.assertAlmostEqual(float(kp_after), 11.5, places=4)
        self.assertAlmostEqual(float(dob_after), 0.35, places=4)
        self.assertEqual(res["profile"]["profile_kind"], "geared_joint")

    def test_verify_motion_direct_drive_autoadapt(self) -> None:
        """直驱电机 (G=1.0, 低惯量/低摩擦) 须自动切换 direct_drive 激励曲线并通过全套验收。"""
        self.client.write_param("load_trans_ratio", 1.0)
        self.client.write_param("load_inertia_eq", 0.000485)
        self.client.write_param("load_coulomb_friction", 0.031)
        self.client.write_param("load_viscous_damping", 0.0001)
        res = cli.run_motion_verification(
            self.client,
            otg_step_rad=2.0,
            dt_s=0.0,
            clock=self.mock.clock,
            sleep_fn=lambda _s: None,
        )
        self.assertTrue(res["passed"])
        self.assertEqual(res["profile"]["profile_kind"], "direct_drive")
        self.assertLess(res["profile"]["mit_sine_kp"], 10.0)
        self.assertLess(res["profile"]["coll_trip_thr"], 0.03)
        self.assertTrue(res["dob_rejection"]["passed"])
        self.assertTrue(res["dob_collision"]["passed"])

    def test_bode_step_sine_auto_notch_and_safety_gate(self) -> None:
        """bode 须精确求取一阶电流环 -3 dB 带宽、步进正弦相位、自动推荐 Notch 峰并强制安全确认。"""
        with self.assertRaises(RuntimeError):
            cli.main(["bode", "--node", "7"])

        # 1. 解析一阶电流环 H(s)=1/(1+s/w0), fc=800 Hz -> 阶跃响应 y(t)=1-exp(-w0*t)
        fs = 20000
        fc = 800.0
        w0 = 2.0 * math.pi * fc
        cap = [
            {
                "iq_ref_a": 1.0,
                "iq_meas_a": 1.0 - math.exp(-w0 * (i / fs)),
            }
            for i in range(384)
        ]
        bode = cli.compute_step_bode([cap], fs)
        self.assertIsNotNone(bode["bandwidth_3db_hz"])
        self.assertAlmostEqual(float(bode["bandwidth_3db_hz"]), fc, delta=40.0)
        # ZOH 离散一阶滞后在 800 Hz @ 20 kHz 含半拍相位 (-45° - 0.5*800/20000*360° = -52.2°)
        self.assertAlmostEqual(float(bode["phase_at_bw_deg"]), -52.2, delta=2.0)

        # 2. 步进正弦相干解调 (60 Hz, 增益 2.5, 相位 -35°) + 谐振峰自动推荐 Notch
        f_test = 60.0
        fs_sine = 2000
        ph_rad = math.radians(-35.0)
        sine_samples = [
            {
                "iq_meas_a": 0.4 * math.sin(2.0 * math.pi * f_test * i / fs_sine),
                "vel_rad_s": 1.0 * math.sin(2.0 * math.pi * f_test * i / fs_sine + ph_rad),
            }
            for i in range(384)
        ]
        pt = cli.analyze_stepped_sine_point(sine_samples, fs_sine, f_test)
        self.assertAlmostEqual(pt["mag_linear"], 2.5, delta=0.08)
        self.assertAlmostEqual(pt["phase_deg"], -35.0, delta=2.0)

        synth_pts = [
            {"freq_hz": 10.0, "mag_db": 10.0, "phase_deg": -85.0},
            {"freq_hz": 20.0, "mag_db": 4.0, "phase_deg": -90.0},
            {"freq_hz": 40.0, "mag_db": -2.0, "phase_deg": -95.0},
            {"freq_hz": 65.0, "mag_db": 6.5, "phase_deg": -140.0},  # +12.5 dB 谐振峰
            {"freq_hz": 90.0, "mag_db": -9.0, "phase_deg": -175.0},
            {"freq_hz": 130.0, "mag_db": -12.0, "phase_deg": -180.0},
        ]
        notches = cli.recommend_notch_from_bode(synth_pts, min_freq_hz=15.0, prominence_db=4.0)
        self.assertEqual(len(notches), 1)
        self.assertAlmostEqual(notches[0]["freq_hz"], 65.0, places=1)
        self.assertGreaterEqual(notches[0]["q"], 1.5)

        with tempfile.TemporaryDirectory() as tmp:
            html_path = Path(tmp) / "bode.html"
            cli.render_bode_html(
                {"loop": "current", "bode": {**bode, "recommended_notches": notches}},
                html_path,
                title="Unit Test Bode",
            )
            txt = html_path.read_text(encoding="utf-8")
            self.assertIn("Unit Test Bode", txt)
            self.assertIn("load_notch", txt)
            self.assertEqual(notches[0]["slot"], 0)

    def test_dual_metrology_type129_op2(self) -> None:
        """Type 129 op=2 双编高精度计量帧须返回完整 float32 角度、差值与霍尔原始值。"""
        m = self.client.get_dual_metrology()
        self.assertTrue(m["output_valid"])
        self.assertIsInstance(m["rotor_pos_rad"], float)
        self.assertIsInstance(m["joint_pos_rad"], float)
        self.assertIsInstance(m["output_abs_rad"], float)
        self.assertIsInstance(m["dual_diff_rad"], float)
        self.assertIn("hall_sin_raw", m)
        self.assertIn("hall_cos_raw", m)
        self.assertIn("rotor_mech_q15", m)

    def test_legacy_45b_golden_feedback_decode(self) -> None:
        """现役 5 号机 45B 黄金反馈向量须逐字段精确解码，且 decode_feedback_44b 自动兼容 45B。"""
        # 来源: yg_protocol_motor_live_v1_9_vectors.json -> live_current_feedback
        golden_45b = bytes.fromhex(
            "00007b0000000000000000801efbffff00000080c4090000fa0dea0b7d0006ff07fff609008024fa3f00010601"
        )
        fb = cli.decode_feedback_45b(golden_45b)
        self.assertEqual(fb["result_code"], 0)
        self.assertEqual(fb["correlated_seq"], 123)
        self.assertEqual(fb["valid_bits"], 0x0DFA)
        self.assertIsNone(fb["ref_pos_rad"])
        self.assertAlmostEqual(float(fb["actual_pos_rad"]), -1.250, places=3)
        self.assertAlmostEqual(float(fb["actual_vel_rad_s"]), 2.500, places=3)
        self.assertAlmostEqual(float(fb["vbus_v"]), 30.50, places=2)
        self.assertAlmostEqual(float(fb["iq_ref_a"]), -0.250, places=3)
        self.assertAlmostEqual(float(fb["iq_a"]), -0.249, places=3)
        self.assertEqual(fb["node"], 1)
        self.assertEqual(fb["state"], 6)
        self.assertEqual(fb["mode"], 1)

        snap = cli.decode_feedback_44b(golden_45b)
        self.assertEqual(snap.node, 1)
        self.assertEqual(snap.state, 6)
        self.assertEqual(snap.mode, 1)
        self.assertAlmostEqual(float(snap.joint_pos_rad), -1.250, places=3)
        self.assertAlmostEqual(float(snap.iq_a), -0.249, places=3)


if __name__ == "__main__":
    unittest.main()
