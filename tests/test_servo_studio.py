"""5D Servo Studio 本地 Web 后端接口、SSE 推送与运动安全门禁离线单元测试。"""

from __future__ import annotations

import json
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import servo_studio as studio  # noqa: E402


class TestServoStudioOffline(unittest.TestCase):
    """在本地临时端口启动真实 ThreadingHTTPServer + Mock 会话，验证全量 API 与安全边界。"""

    def setUp(self) -> None:
        self.server, self.session = studio.create_server("127.0.0.1", 0)
        self.port = self.server.server_address[1]
        self.base = f"http://127.0.0.1:{self.port}"
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.session.disconnect()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.0)

    def _req(self, path: str, body: dict[str, Any] | None = None) -> tuple[int, Any]:
        url = f"{self.base}{path}"
        data = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Content-Type": "application/json"} if data is not None else {}
        req = urllib.request.Request(url, data=data, headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=5.0) as resp:
                ctype = resp.headers.get("Content-Type", "")
                raw = resp.read()
                if "application/json" in ctype:
                    return resp.status, json.loads(raw.decode("utf-8"))
                return resp.status, raw.decode("utf-8")
        except urllib.error.HTTPError as err:
            return err.code, json.loads(err.read().decode("utf-8"))

    def _wait_job(self, timeout_s: float = 5.0) -> dict[str, Any]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            _, st = self._req("/api/status")
            if not st["job"]["running"]:
                return st["job"]
            time.sleep(0.02)
        self.fail("异步 Studio 任务等待超时")

    def test_ui_html_and_initial_disconnected_state(self) -> None:
        """首页应返回离线单页 HTML；服务启动默认未连接且运动锁关闭。"""
        code, html = self._req("/")
        self.assertEqual(code, 200)
        self.assertIn("5D Servo Studio", html)
        self.assertIn("AT32 Yaw", html)
        self.assertIn("G431", html)

        code, st = self._req("/api/status")
        self.assertEqual(code, 200)
        self.assertFalse(st["connected"])
        self.assertFalse(st["motion_armed"])
        self.assertEqual(st["mode"], "disconnected")
        self.assertGreaterEqual(len(st["tasks"]), 9)

    def test_mock_connect_motion_safety_gate_and_estop(self) -> None:
        """未解锁运动锁时必须拦截运动下发；解锁后支持持续控制，急停必须立即锁回并停机。"""
        code, st = self._req("/api/connect", {"mode": "mock", "node": 7, "gear_ratio": 40.0})
        self.assertEqual(code, 200)
        self.assertTrue(st["connected"])
        self.assertEqual(st["identity"]["node"], 7)

        # 未开启允许运动前，控制、Bode、运动标定均应返回 400 拦截
        code, err = self._req("/api/control", {"mode": "speed", "value": 1.0})
        self.assertEqual(code, 400)
        self.assertIn("安全锁", err["error"])

        code, err = self._req("/api/bode/run", {"loop": "current"})
        self.assertEqual(code, 400)
        self.assertIn("允许运动", err["error"])

        # 解锁并下发速度控制
        code, st = self._req("/api/arm", {"armed": True})
        self.assertEqual(code, 200)
        self.assertTrue(st["motion_armed"])

        code, res = self._req("/api/control", {"mode": "speed", "value": 1.5})
        self.assertEqual(code, 200)
        self.assertTrue(res["active"])
        self.assertEqual(res["state"]["state"], 6)

        # 触发急停：立刻关波、取消持续目标并重新锁住安全锁
        code, st = self._req("/api/estop", {})
        self.assertEqual(code, 200)
        self.assertFalse(st["motion_armed"])
        self.assertIsNone(st["active_control"])
        self.assertEqual(st["state"]["state"], 5)

    def test_params_crud_save_import_and_restore(self) -> None:
        """69 项 5D 参数全量读取、单项写入、批量导入、落盘与恢复默认应全闭环通过。"""
        self._req("/api/connect", {"mode": "mock", "node": 7, "gear_ratio": 40.0})
        code, pdata = self._req("/api/params")
        self.assertEqual(code, 200)
        self.assertGreaterEqual(pdata["count"], 69)

        code, wr = self._req("/api/params/write", {"key": "cogging_comp_gain", "value": 0.65})
        self.assertEqual(code, 200)
        self.assertAlmostEqual(wr["value"], 0.65, places=4)

        code, imp = self._req(
            "/api/params/import",
            {"params": {"load_notch0_freq_hz": 125.0, "load_notch0_q": 4.5}, "save": True},
        )
        self.assertEqual(code, 200)
        self.assertEqual(imp["updated"], 2)
        self.assertTrue(imp["saved"])

        code, res = self._req("/api/params/restore", {})
        self.assertEqual(code, 200)
        self.assertTrue(res["restored"])

    def test_self_test_calibrate_scope_bode_notch_and_verifications(self) -> None:
        """全量异步任务（自检、标定、20kHz 录波、Bode+Notch、齿槽与运动闭环、黑匣子）均须通过。"""
        self._req("/api/connect", {"mode": "mock", "node": 7, "gear_ratio": 40.0})

        # 1. 静止任务无需运动安全锁：首板自检 + id-rl + 静采示波器
        code, _ = self._req("/api/self-test", {"clear_fault": True})
        self.assertEqual(code, 200)
        job = self._wait_job()
        self.assertIsNone(job["error"])
        self.assertTrue(job["result"]["passed"])
        self.assertTrue(job["result"]["hw_check"]["passed"])

        code, _ = self._req("/api/calibrate", {"tasks": ["id-rl"], "save_params": False})
        self.assertEqual(code, 200)
        job = self._wait_job()
        self.assertIsNone(job["error"])
        self.assertTrue(job["result"]["passed"])

        code, _ = self._req("/api/scope/capture", {"trigger": "immediate", "decim": 1, "count": 64})
        self.assertEqual(code, 200)
        job = self._wait_job()
        self.assertIsNone(job["error"])
        self.assertEqual(job["result"]["sample_count"], 64)
        self.assertGreater(job["result"]["spectrum"]["peak_freq_hz"], 0.0)

        # 2. 解锁运动锁，验证 Bode 扫频 + 一键写入推荐 Notch
        self._req("/api/arm", {"armed": True})
        code, _ = self._req("/api/bode/run", {"loop": "current"})
        self.assertEqual(code, 200)
        job = self._wait_job()
        self.assertIsNone(job["error"])
        self.assertTrue(job["result"]["passed"])
        notches = job["result"]["bode"]["recommended_notches"]
        self.assertGreaterEqual(len(notches), 1)

        code, nt = self._req(
            "/api/bode/apply-notch",
            {
                "slot": notches[0]["slot"],
                "freq_hz": notches[0]["freq_hz"],
                "q": notches[0]["q"],
                "save": True,
            },
        )
        self.assertEqual(code, 200)
        self.assertTrue(nt["saved"])

        # 3. 齿槽闭环对比验收与跨机型自适应运动闭环验收（同时触发碰撞黑匣子）
        code, _ = self._req("/api/verify-cogging", {"speed": 0.25, "cogging_order": 24})
        self.assertEqual(code, 200)
        job = self._wait_job()
        self.assertIsNone(job["error"])
        self.assertTrue(job["result"]["passed"])

        code, _ = self._req("/api/verify-motion", {"otg_step_rad": 1.5})
        self.assertEqual(code, 200)
        job = self._wait_job()
        self.assertIsNone(job["error"])
        self.assertTrue(job["result"]["passed"])

        # verify-motion 第 4 步碰撞测试会写入 64B FreezeFrame，读取应解码成功
        code, ff = self._req("/api/freeze-frame")
        self.assertEqual(code, 200)
        self.assertTrue(ff["available"])
        self.assertEqual(ff["freeze_frame"]["first_fault_bit"], "0x00010000")

        # 4. 诊断接口（含峰值清零）
        code, diag = self._req("/api/diag?reset=1")
        self.assertEqual(code, 200)
        self.assertEqual(diag["dwt"]["outer_overrun_count"], 0)

    def test_sse_stream_and_mock_ota_discovery(self) -> None:
        """SSE 实时事件流应推送合法 JSON 帧；Mock 模式 OTA 应能校验已构建升级包。"""
        self._req("/api/connect", {"mode": "mock", "node": 1, "gear_ratio": 1.0})
        with urllib.request.urlopen(f"{self.base}/api/stream", timeout=3.0) as resp:
            self.assertEqual(resp.status, 200)
            line = resp.readline().decode("utf-8")
            self.assertTrue(line.startswith("data: "))
            payload = json.loads(line[len("data: ") :])
            self.assertTrue(payload["connected"])
            self.assertEqual(payload["mode"], "mock")

        pkgs = studio.discover_ota_packages()
        if pkgs:
            code, _ = self._req("/api/ota/run", {"package_dir": pkgs[0]["dir"]})
            self.assertEqual(code, 200)
            job = self._wait_job()
            self.assertIsNone(job["error"])
            self.assertTrue(job["result"]["passed"])
            self.assertTrue(job["result"]["mock"])

    def test_bus_scan_signal_generator_batch_write_and_events(self) -> None:
        """总线节点扫描、波形激励器目标遥测、批量参数写入、枚举元信息与日志流须全闭环通过。"""
        # 1. Mock 总线节点扫描
        code, scan = self._req("/api/scan", {"mode": "mock", "start_node": 1, "end_node": 16})
        self.assertEqual(code, 200)
        node_ids = [n["node"] for n in scan["nodes"]]
        self.assertIn(1, node_ids)
        self.assertIn(7, node_ids)

        # 2. 连接后验证枚举元信息与批量写参
        self._req("/api/connect", {"mode": "mock", "node": 7, "gear_ratio": 40.0})
        code, pdata = self._req("/api/params")
        self.assertEqual(code, 200)
        fusion = next(p for p in pdata["params"] if p["field"] == "sensor_fusion_mode")
        self.assertIsNotNone(fusion["enum_options"])
        self.assertGreaterEqual(len(fusion["enum_options"]), 4)

        code, bw = self._req(
            "/api/params/batch-write",
            {
                "items": [
                    {"key": "speed_kp", "value": 0.45},
                    {"key": "pos_kp", "value": 12.0},
                ],
                "save": True,
            },
        )
        self.assertEqual(code, 200)
        self.assertEqual(bw["count"], 2)
        self.assertTrue(bw["saved"])

        # 3. 波形激励发生器受安全锁保护；解锁后产生 ref_vel 目标曲线，急停自动终止
        code, _ = self._req(
            "/api/generator", {"mode": 2, "wave": "square", "amp": 1.5, "freq_hz": 1.0}
        )
        self.assertEqual(code, 400)

        self._req("/api/arm", {"armed": True})
        code, gen = self._req(
            "/api/generator", {"mode": 2, "wave": "square", "amp": 1.5, "freq_hz": 1.0}
        )
        self.assertEqual(code, 200)
        self.assertTrue(gen["enabled"])
        time.sleep(0.18)

        code, tel = self._req("/api/telemetry")
        self.assertEqual(code, 200)
        self.assertTrue(any(s.get("ref_vel") is not None for s in tel["samples"]))

        code, st = self._req("/api/estop", {})
        self.assertEqual(code, 200)
        self.assertIsNone(st["generator"])
        self.assertGreaterEqual(len(st["events"]), 3)


if __name__ == "__main__":
    unittest.main()
