"""检查生产 APP 的文件、公开函数前缀、依赖方向和实例所有权。"""

import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

APP = Path(__file__).resolve().parents[2] / "firmware/app"
MODULE_PREFIXES = {
    "app": "App",
    "app_hardware_check": "AppHardwareCheck",
    "app_loader": "AppLoader",
    "app_protocol": "AppProtocol",
    "app_motor_configuration": "AppMotorConfiguration",
    "motor_axis": "MotorAxis",
    "motor_state_machine": "MotorStateMachine",
    "motor_calibration": "MotorCalibration",
}


VALUE_HEADERS = {"hardware_check_state"}
INTERNAL_HEADERS = {"app_hardware_check_internal", "motor_state_machine_internal"}
SUBMODULE_UNITS = {
    "app_rtt": "app",
    "app_hardware_check_stages": "app_hardware_check",
    "motor_axis_parameters": "motor_axis",
    "motor_state_machine_foreground": "motor_state_machine",
    "motor_state_machine_calibration": "motor_state_machine",
}

MODULE_PATHS = {
    "app": "app.h",
    "app_loader": "app_loader.h",
    "app_hardware_check": "diagnostics/app_hardware_check.h",
    "app_protocol": "protocol/app_protocol.h",
    "app_motor_configuration": "protocol/app_motor_configuration.h",
    "motor_axis": "axis/motor_axis.h",
    "motor_state_machine": "axis/motor_state_machine.h",
    "motor_calibration": "axis/motor_calibration.h",
}


class AppModuleContractTests(unittest.TestCase):
    def test_production_control_and_protocol_use_single_precision(self):
        """检查核心源码里的类型、普通浮点字面量及常见双精度数学调用。"""
        comments_and_strings = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"', re.DOTALL)
        floating_literal = r"(?<![\w.])(?:\d+\.\d*|\.\d+)(?:[eE][+-]?\d+)?(?![\w.])"
        scientific_literal = r"(?<![\w.])\d+[eE][+-]?\d+(?![\w.])"
        binary64 = re.compile(
            rf"\bdouble\b|{floating_literal}|{scientific_literal}|"
            r"\b(?:round|fabs|fma|sqrt|fmin|fmax|sin|cos|atan2|ldexp|scalbn)\s*\("
        )
        for module in ("app", "motor", "parameters", "communication", "config"):
            for path in (APP.parent / module).rglob("*.[ch]"):
                source = comments_and_strings.sub(" ", path.read_text(encoding="utf-8"))
                self.assertNotRegex(source, binary64, path.as_posix())

    def test_only_loader_app_links_the_handoff(self):
        root = APP.parents[1]
        for project, loader_enabled in (
            ("projects/at32f456/application/ESC-APP-AT32F456-Standalone.uvprojx", False),
            ("projects/at32f456/application/ESC-APP-AT32F456.uvprojx", True),
            ("projects/stm32g4/MDK-ARM/ESC-APP-STM32G431.uvprojx", False),
            ("projects/stm32g4/MDK-ARM/ESC-APP-STM32G431-LoaderApp.uvprojx", True),
        ):
            target = ET.parse(root / project).find(".//Targets/Target")
            sources = [item.text for item in target.findall(".//FileName")]
            self.assertEqual(sources.count("app_loader.c"), int(loader_enabled), project)
            defines = target.findtext("TargetOption/TargetArmAds/Cads/VariousControls/Define")
            self.assertEqual("YG_APP_LOADER_IMAGE=1" in defines.split(","), loader_enabled, project)

    def test_public_names_and_modules(self):
        self.assertEqual(
            {p.stem for p in APP.rglob("*.c")},
            set(MODULE_PREFIXES) | set(SUBMODULE_UNITS),
        )
        self.assertEqual(
            {p.stem for p in APP.rglob("*.h")},
            set(MODULE_PREFIXES) | VALUE_HEADERS | INTERNAL_HEADERS | {"motor_state"},
        )
        state_types = (APP / "axis/motor_state.h").read_text(encoding="utf-8")
        self.assertNotRegex(state_types, r"(?m)^\s*#include|^\w+[ \t*]+\w+\s*\(")
        for name, prefix in MODULE_PREFIXES.items():
            with self.subTest(module=name):
                source = (APP / MODULE_PATHS[name]).read_text(encoding="utf-8")
                declarations = re.findall(r"^\w+[ \t*]+(\w+)\s*\(", source, re.MULTILINE)
                public = [func for func in declarations if not func.startswith("RTT_")]
                self.assertTrue(public)
                self.assertTrue(all(func.startswith(prefix + "_") for func in public), public)

    def test_value_headers_only_declare_instance_storage(self):
        """纯值类型头不增加运行模块、函数入口或静态状态；轴核心不反向依赖诊断头。"""
        calibration = (APP / "axis/motor_calibration.h").read_text(encoding="utf-8")
        self.assertNotIn("hardware_check_state.h", calibration)
        self.assertIn("maintenance_align;", calibration)
        diagnostics = (APP / "diagnostics/app_hardware_check.h").read_text(encoding="utf-8")
        self.assertIn("HardwareCheckWorkspace *workspace;", diagnostics)
        for name in VALUE_HEADERS:
            text = (APP / f"diagnostics/{name}.h").read_text(encoding="utf-8")
            text = re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.DOTALL)
            self.assertFalse((APP / f"diagnostics/{name}.c").exists())
            self.assertNotRegex(text, r"\b(?:extern|static)\b")
            self.assertNotRegex(text, re.compile(r"^\w+[ \t*]+\w+\s*\(", re.MULTILINE), name)
            self.assertIn("} HardwareCheckWorkspace;", text)

    def test_module_state_is_instance_owned(self):
        # C 函数体与函数声明均不匹配；检查文件级和函数内静态工作对象（app_rtt 独占 RTT 上行缓冲）。
        for path in APP.rglob("*.c"):
            if path.name == "app_rtt.c":
                continue
            text = path.read_text(encoding="utf-8")
            text = re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.DOTALL)
            self.assertNotRegex(
                text, r"\bstatic\s+(?!const\b)[\w\s*]+?\s+\w+\s*(?:\[[^;]*?\]\s*)?[=;]", path.name
            )

    def test_runtime_modules_do_not_import_composition(self):
        for path in (APP / "axis").rglob("*.[ch]"):
            text = path.read_text(encoding="utf-8")
            self.assertNotRegex(
                text, r'#include\s+"(?:app(?:_\w+)?|hardware_check_state|yg_protocol)\.h"'
            )
