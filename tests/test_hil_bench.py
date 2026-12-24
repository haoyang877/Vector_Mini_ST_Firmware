"""5D 通用电机驱动平台一键桌面 HIL 回归套件离线单元测试（纯内存仿真，零硬件访问）。"""

from __future__ import annotations

import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import commission_cli as cli  # noqa: E402
from esc_sdk.hil import (  # noqa: E402
    HIL_PROFILES,
    HilBenchConfig,
    HilDiffThresholds,
    compare_hil_baseline,
    load_hil_config,
    render_hil_html,
    run_hil_bench,
)


class TestHilBenchOffline(unittest.TestCase):
    """覆盖 HIL 配置加载、6 段全流程编排、异常安全恢复、基线 Diff 退化拦截与 CLI 入口。"""

    def setUp(self) -> None:
        self.catalog = cli.ParamCatalog()
        self.mock = cli.Mock5dAxisTransport(node=7, catalog=self.catalog, gear_ratio=40.0)
        self.client = cli.Platform5dClient(self.mock, 7, catalog=self.catalog)

    def test_hil_profiles_and_json_config_override(self) -> None:
        """内置多构型预设与外部 JSON 配置须可自由覆盖，零单机硬编码假设。"""
        for name in ("yaw_40to1", "direct_drive", "wheel"):
            self.assertIn(name, HIL_PROFILES)
            cfg = load_hil_config(profile=name)
            self.assertEqual(cfg.profile_name, name)
            self.assertGreater(len(cfg.cogging_speeds_rad_s), 0)

        with tempfile.TemporaryDirectory() as td:
            custom_json = Path(td) / "custom_actuator.json"
            custom_json.write_text(
                json.dumps(
                    {
                        "profile_name": "custom_ballscrew",
                        "cogging_speeds_rad_s": [0.4, 0.9],
                        "cogging_order": 36,
                        "run_motion": False,
                        "min_current_bw_hz": 250.0,
                        "diff_thresholds": {"max_fast_avg_delta_pct": 8.0},
                    }
                ),
                encoding="utf-8",
            )
            cfg = load_hil_config(config_path=custom_json)
            self.assertEqual(cfg.profile_name, "custom_ballscrew")
            self.assertEqual(cfg.cogging_speeds_rad_s, (0.4, 0.9))
            self.assertEqual(cfg.cogging_order, 36)
            self.assertFalse(cfg.run_motion)
            self.assertAlmostEqual(cfg.min_current_bw_hz, 250.0)
            self.assertAlmostEqual(cfg.diff_thresholds.max_fast_avg_delta_pct, 8.0)

    def test_hil_bench_full_mock_flow_and_param_restore(self) -> None:
        """完整 6 段 HIL 回归须全绿通过、产齐指标汇总、关波停机并严格恢复测试前 RAM 参数。"""
        self.client.write_param("cogging_comp_gain", 0.72)
        self.client.write_param("load_dob_comp_gain", 0.35)

        cfg = HilBenchConfig(
            profile_name="yaw_40to1",
            cogging_speeds_rad_s=(0.25, 0.50),
            cogging_settle_s=0.3,
            cogging_measure_s=0.8,
            current_bode_repeats=1,
            min_current_bw_hz=250.0,
            run_motion=True,
        )
        report = run_hil_bench(
            self.client,
            cfg,
            sample_interval_s=0.0,
            poll_interval_s=0.0,
            clock=self.mock.clock,
            sleep_fn=lambda _s: None,
        )

        self.assertTrue(report["passed"], msg=json.dumps(report["stages"], ensure_ascii=False))
        self.assertEqual(report["identity"]["node"], 7)
        metrics = report["metrics_summary"]
        self.assertGreater(metrics["fast_avg_us"], 0.0)
        self.assertEqual(metrics["outer_overrun_count"], 0)
        self.assertGreater(metrics["current_bw_3db_hz"], 250.0)
        self.assertGreater(metrics["cogging_mean_rms_reduction_pct"], 70.0)
        self.assertGreater(metrics["cogging_mean_tone_db"], 18.0)
        self.assertIsNotNone(metrics["cogging_worst_on_rms_rad_s"])
        self.assertGreater(metrics["cogging_worst_on_rms_rad_s"], 0.0)
        self.assertEqual(len(report["stages"]["cogging"]["runs"]), 2)
        self.assertTrue(report["stages"]["motion"]["passed"])
        self.assertTrue(report["stages"]["blackbox"]["passed"])

        # 回归结束必须回到 IDLE 且无损恢复原有 RAM 参数
        self.assertEqual(self.mock.state, 5)
        _, cog_after = self.client.read_param("cogging_comp_gain")
        _, dob_after = self.client.read_param("load_dob_comp_gain")
        self.assertAlmostEqual(float(cog_after), 0.72, places=4)
        self.assertAlmostEqual(float(dob_after), 0.35, places=4)

    def test_hil_bench_exception_safety_restores_and_stops(self) -> None:
        """中途任务故障时必须捕获/恢复 RAM 参数并强制下发 Type 110 关波停机。"""
        self.client.write_param("cogging_comp_gain", 0.61)
        self.mock.fail_task_id = 8  # FACTORY_HW_CHECK 注入故障
        cfg = HilBenchConfig(
            profile_name="fault_inject",
            run_self_test=True,
            run_current_bode=False,
            cogging_speeds_rad_s=(),
            run_motion=False,
        )
        stop_before = self.mock.stop_count
        report = run_hil_bench(
            self.client,
            cfg,
            sample_interval_s=0.0,
            poll_interval_s=0.0,
            clock=self.mock.clock,
            sleep_fn=lambda _s: None,
        )
        self.assertFalse(report["passed"])
        self.assertFalse(report["stages"]["self_test"]["passed"])
        self.assertGreater(self.mock.stop_count, stop_before)
        _, cog_after = self.client.read_param("cogging_comp_gain")
        self.assertAlmostEqual(float(cog_after), 0.61, places=4)

    def test_hil_baseline_diff_pass_and_regression_detection(self) -> None:
        """相对基线 Diff 须放行无退化/改进结果，并精确拦截 DWT、带宽、齿槽与 overrun 退化。"""
        base_report: dict[str, Any] = {
            "metrics_summary": {
                "fast_avg_us": 17.0,
                "fast_max_us": 22.0,
                "outer_max_us": 24.0,
                "outer_overrun_count": 0,
                "current_bw_3db_hz": 1100.0,
                "cogging_mean_rms_reduction_pct": 85.0,
                "cogging_mean_tone_db": 24.0,
                "cogging_worst_on_rms_rad_s": 0.0040,
            }
        }
        thresholds = HilDiffThresholds()

        # 1. 轻微改进 -> 全绿通过
        better = copy.deepcopy(base_report)
        better["metrics_summary"]["fast_avg_us"] = 16.5
        better["metrics_summary"]["current_bw_3db_hz"] = 1180.0
        better["metrics_summary"]["cogging_worst_on_rms_rad_s"] = 0.0032
        diff_ok = compare_hil_baseline(better, base_report, thresholds)
        self.assertTrue(diff_ok["passed"])
        self.assertEqual(diff_ok["regressions"], [])

        # 2. DWT 耗时恶化 +18% -> 拦截
        slow_dwt = copy.deepcopy(base_report)
        slow_dwt["metrics_summary"]["fast_avg_us"] = 20.1
        diff_dwt = compare_hil_baseline(slow_dwt, base_report, thresholds)
        self.assertFalse(diff_dwt["passed"])
        self.assertIn("fast_avg_us", diff_dwt["regressions"])

        # 3. 电流环带宽塌陷 -25% -> 拦截
        low_bw = copy.deepcopy(base_report)
        low_bw["metrics_summary"]["current_bw_3db_hz"] = 820.0
        diff_bw = compare_hil_baseline(low_bw, base_report, thresholds)
        self.assertFalse(diff_bw["passed"])
        self.assertIn("current_bw_3db_hz", diff_bw["regressions"])

        # 4. 齿槽 ON 稳速 RMS 恶化 +35% -> 拦截
        bad_cog = copy.deepcopy(base_report)
        bad_cog["metrics_summary"]["cogging_worst_on_rms_rad_s"] = 0.0054
        diff_cog = compare_hil_baseline(bad_cog, base_report, thresholds)
        self.assertFalse(diff_cog["passed"])
        self.assertIn("cogging_worst_on_rms_rad_s", diff_cog["regressions"])

        # 5. 外环出现 overrun -> 拦截
        overrun = copy.deepcopy(base_report)
        overrun["metrics_summary"]["outer_overrun_count"] = 2
        diff_ov = compare_hil_baseline(overrun, base_report, thresholds)
        self.assertFalse(diff_ov["passed"])
        self.assertIn("outer_overrun_count", diff_ov["regressions"])

    def test_hil_html_and_cli_mock_entrypoint_and_safety_gate(self) -> None:
        """CLI hil-bench --mock 须支持 JSON/HTML 报告与基线比对；实机缺少安全确认须直接拒绝。"""
        with tempfile.TemporaryDirectory() as td:
            out_json = Path(td) / "hil_cur.json"
            out_html = Path(td) / "hil_cur.html"
            rc = cli.main(
                [
                    "hil-bench",
                    "--mock",
                    "--node",
                    "7",
                    "--profile",
                    "yaw_40to1",
                    "--cogging-speeds",
                    "0.25",
                    "--no-motion",
                    "--out",
                    str(out_json),
                    "--html",
                    str(out_html),
                ]
            )
            self.assertEqual(rc, 0)
            self.assertTrue(out_json.is_file())
            self.assertTrue(out_html.is_file())
            html_text = out_html.read_text(encoding="utf-8")
            self.assertIn("5D HIL Bench Regression Report", html_text)
            self.assertIn("fast_avg_us", html_text)

            # 用一份人为抬高指标的基线 JSON 触发退化拦截，CLI 须返回非零退出码 1
            cur_data = json.loads(out_json.read_text(encoding="utf-8"))
            strict_base = copy.deepcopy(cur_data)
            strict_base["metrics_summary"]["fast_avg_us"] = 5.0
            base_json = Path(td) / "strict_base.json"
            base_json.write_text(json.dumps(strict_base), encoding="utf-8")

            rc_reg = cli.main(
                [
                    "hil-bench",
                    "--mock",
                    "--node",
                    "7",
                    "--profile",
                    "yaw_40to1",
                    "--cogging-speeds",
                    "0.25",
                    "--no-motion",
                    "--baseline",
                    str(base_json),
                    "--out",
                    str(Path(td) / "hil_reg.json"),
                ]
            )
            self.assertEqual(rc_reg, 1)

            # 非 mock 实机模式若未传 --confirm-motion-safe 须直接抛 SystemExit 拒绝执行
            with self.assertRaises(SystemExit):
                cli.main(["hil-bench", "--node", "7", "--profile", "yaw_40to1"])

        # 独立验证 render_hil_html 渲染器
        with tempfile.TemporaryDirectory() as td:
            html_path = Path(td) / "standalone.html"
            render_hil_html(cur_data, html_path, title="Standalone HIL Check")
            self.assertIn("Standalone HIL Check", html_path.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
