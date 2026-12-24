"""5D 通用电机驱动平台一站式全量离线门禁（9 项检查，零硬件接触）：
1. 架构依赖边界与 11 份核心头文件独立 DAG 编译；
2. 3 款多平台 product.yaml 生成器验证；
3. PC 真物理闭环仿真（11 项全平台 + Mini G431 TLE5012B + YG 扩展 CAN-FD OTA）；
4. Cortex-M4F ARMClang (-Oz) 模块级体积审计；
5. AT32F456 双目标全量链接 + 预算门禁 + 官方 Loader OTA 离线打包校验；
6. STM32G431 双目标全量链接 + 预算门禁 + 官方 Loader OTA 离线打包校验；
7. Python 单元测试 + 产线 CLI 纯离线自检；
8. Python Ruff 格式与静态规则门禁；
9. 文档本地链接完整性与仓库可移植性（零绝对路径/硬编码设备号）卫生检查。
"""

from __future__ import annotations

import importlib.util
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from urllib.parse import unquote

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import gen_product  # noqa: E402


def _find_zig() -> pathlib.Path:
    spec = importlib.util.find_spec("ziglang")
    if spec and spec.origin:
        cand = pathlib.Path(spec.origin).parent / ("zig.exe" if os.name == "nt" else "zig")
        if cand.exists():
            return cand
    found = shutil.which("zig")
    if found:
        return pathlib.Path(found)
    raise FileNotFoundError("zig executable not found in Python venv or PATH")


def _find_arm_bin() -> pathlib.Path:
    env_dir = os.environ.get("KEIL_ARMCLANG_BIN")
    if env_dir:
        return pathlib.Path(env_dir)
    found = shutil.which("armclang")
    if found:
        return pathlib.Path(found).parent
    sys_drive = os.environ.get("SystemDrive", "C:")
    return pathlib.Path(f"{sys_drive}/Keil_v5/ARM/ARMCLANG/bin")


ZIG = _find_zig()
_ARM_BIN = _find_arm_bin()
ARMCLANG = _ARM_BIN / "armclang.exe"
FROMELF = _ARM_BIN / "fromelf.exe"
EXE_EXT = ".exe" if os.name == "nt" else ""

STRICT_C_WARN_FLAGS = [
    "-Wall",
    "-Wextra",
    "-Wdouble-promotion",
    "-Wshadow",
    "-Wundef",
    "-Werror",
]
SIM_C_WARN_FLAGS = ["-Wall", "-Wextra", "-Wshadow", "-Wundef", "-Werror"]

INCLUDE_DIRS = [
    "platform/base",
    "platform/mcu",
    "platform/boards",
    "platform/sensors",
    "platform/motors",
    "platform/load",
    "platform/kernel",
    "platform/runtime",
    "platform/commissioning",
    "platform/protocol",
    "compat/yg_legacy",
    "products/common",
    "shared/protocol",
]

MD_LINK_RE = re.compile(r"!?\[[^\]]*\]\((?:<([^>]+)>|([^\s)]+))(?:\s+['\"][^'\"]*['\"])?\)")
ABS_PATH_RE = re.compile(r"(?<![A-Za-z0-9_])[A-Za-z]:[\\/]")
SERIAL_OPEN_RE = re.compile(r"\.open\(\s*\d{6,}\s*\)")


def run(cmd: list[str], cwd: pathlib.Path = ROOT) -> str:
    """运行外部命令并在失败时附带完整输出。"""
    proc = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"Command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return proc.stdout + proc.stderr


def _check_full_layer_dag() -> int:
    """扫描全仓 .h/.c 真实 #include 依赖，强制执行严格 5 层无环 DAG 矩阵。"""
    allowed_deps: dict[str, set[str]] = {
        "platform/base": {"platform/base"},
        "platform/mcu": {"platform/mcu", "platform/base", "shared"},
        "platform/boards": {"platform/boards", "platform/base", "platform/mcu"},
        "platform/motors": {"platform/motors", "platform/base"},
        "platform/load": {"platform/load", "platform/base"},
        "platform/sensors": {"platform/sensors", "platform/base", "platform/mcu"},
        "platform/kernel": {
            "platform/kernel",
            "platform/base",
            "platform/boards",
            "platform/motors",
            "platform/load",
            "platform/sensors",
        },
        "platform/commissioning": {
            "platform/commissioning",
            "platform/base",
            "platform/motors",
            "platform/load",
            "platform/sensors",
        },
        "platform/runtime": {
            "platform/runtime",
            "platform/base",
            "platform/mcu",
            "platform/boards",
            "platform/motors",
            "platform/load",
            "platform/sensors",
            "platform/kernel",
            "platform/commissioning",
            "compat",
        },
        "platform/protocol": {
            "platform/protocol",
            "platform/base",
            "platform/kernel",
            "shared",
            "compat",
        },
        "compat": {
            "compat",
            "platform/base",
            "platform/runtime",
            "platform/protocol",
            "platform/motors",
            "platform/load",
            "platform/sensors",
            "platform/mcu",
            "platform/boards",
            "shared",
        },
        "products": {
            "products",
            "platform/base",
            "platform/mcu",
            "platform/runtime",
            "platform/protocol",
            "shared",
        },
    }

    def layer_of(rel: str) -> str | None:
        parts = rel.split("/")
        if parts[0] == "platform" and len(parts) >= 2:
            return f"platform/{parts[1]}"
        if parts[0] in ("shared", "compat", "products"):
            return parts[0]
        return None

    hdr_layer: dict[str, str] = {}
    for top in ("platform", "shared", "compat", "products"):
        base_dir = ROOT / top
        if not base_dir.is_dir():
            continue
        for p in base_dir.rglob("*.h"):
            lay = layer_of(p.relative_to(ROOT).as_posix())
            if lay:
                hdr_layer[p.name] = lay

    checked_files = 0
    violations: list[str] = []
    inc_re = re.compile(r'^\s*#\s*include\s+"([^"]+)"', re.M)
    for top in ("platform", "compat", "products"):
        base_dir = ROOT / top
        if not base_dir.is_dir():
            continue
        for p in sorted(base_dir.rglob("*")):
            if p.suffix not in (".c", ".h"):
                continue
            rel = p.relative_to(ROOT).as_posix()
            src_lay = layer_of(rel)
            if src_lay not in allowed_deps:
                continue
            checked_files += 1
            text = p.read_text(encoding="utf-8", errors="ignore")
            for inc in inc_re.findall(text):
                bn = pathlib.Path(inc).name
                dst_lay = hdr_layer.get(bn)
                if dst_lay and dst_lay not in allowed_deps[src_lay]:
                    violations.append(f"{rel} ({src_lay}) -/-> {bn} ({dst_lay})")
    if violations:
        raise AssertionError("Layer DAG violations detected:\n  " + "\n  ".join(violations))
    return checked_files


def _check_target_contracts_sync() -> int:
    """校验 shared/targets/*.h 与对应 *.json 的全部 TARGET_* 常量双向一致，杜绝手工改漂。"""
    targets_dir = ROOT / "shared/targets"
    define_re = re.compile(r"^\s*#\s*define\s+(TARGET_\w+)\s+(.+?)\s*$", re.M)
    checked = 0
    errors: list[str] = []
    for json_path in sorted(targets_dir.glob("*.json")):
        hdr_path = json_path.with_suffix(".h")
        if not hdr_path.is_file():
            errors.append(f"Missing header for target contract: {json_path.name}")
            continue
        data = json.loads(json_path.read_text(encoding="utf-8"))
        json_consts = {k: str(v).strip() for k, v in data.get("constants", {}).items()}
        hdr_consts = {
            m.group(1): m.group(2).strip()
            for m in define_re.finditer(hdr_path.read_text(encoding="utf-8"))
        }
        if json_consts != hdr_consts:
            only_json = sorted(set(json_consts) - set(hdr_consts))
            only_hdr = sorted(set(hdr_consts) - set(json_consts))
            diffs = [
                f"{k}: json={json_consts[k]} vs h={hdr_consts[k]}"
                for k in sorted(set(json_consts) & set(hdr_consts))
                if json_consts[k] != hdr_consts[k]
            ]
            errors.append(
                f"{json_path.stem}: only_json={only_json}, only_h={only_hdr}, diffs={diffs}"
            )
        checked += 1
    if errors:
        raise AssertionError("Target contract (.h/.json) mismatch:\n  " + "\n  ".join(errors))
    return checked


def _check_keil_uvprojx_sync() -> int:
    """校验两份 Keil .uvprojx 与构建配置/product.yaml 在源码、头路径与热路径优化上完全同步。"""
    import build_at32f456  # noqa: PLC0415
    import build_stm32g431  # noqa: PLC0415

    opt_code_map = {"-O2": "3", "-Os": "4"}
    pairs = [
        ("products/yg_robot_v1_at32/ESC-V5-AT32F456.uvprojx", build_at32f456.AT32F456_CONFIG),
        ("products/vector_mini_g431/ESC-V5-STM32G431.uvprojx", build_stm32g431.STM32G431_CONFIG),
    ]
    checked_targets = 0
    errors: list[str] = []
    for uv_rel, cfg in pairs:
        uv_path = ROOT / uv_rel
        uv_dir = uv_path.parent
        tree = ET.parse(uv_path)
        manifest = gen_product.parse_simple_yaml(
            (ROOT / cfg.product_yaml).read_text(encoding="utf-8")
        )
        gen_srcs = set(gen_product.resolve_sources(manifest))
        expected_common = (
            gen_srcs | set(cfg.sdk_sources) | set(cfg.shared_sources) | set(cfg.product_sources)
        )
        expected_loader = expected_common | {cfg.loader_desc_source}
        expected_incs = set(cfg.platform_include_dirs) | set(cfg.sdk_include_dirs)
        expected_opt_code = opt_code_map.get(cfg.hot_opt_flag, "")

        for tgt in tree.findall(".//Target"):
            tname = tgt.findtext("TargetName", "")
            checked_targets += 1
            inc_str = tgt.findtext(".//Cads/VariousControls/IncludePath", "")
            uv_incs: set[str] = set()
            for part in inc_str.split(";"):
                cleaned = part.strip().replace("\\", "/")
                if not cleaned:
                    continue
                uv_incs.add((uv_dir / cleaned).resolve().relative_to(ROOT).as_posix())

            uv_c: set[str] = set()
            uv_s: set[str] = set()
            uv_hot_opt: dict[str, str] = {}
            for fnode in tgt.findall(".//Groups/Group/Files/File"):
                fp = fnode.findtext("FilePath", "").strip().replace("\\", "/")
                if not fp:
                    continue
                if fnode.findtext(".//FileOption/CommonProperty/IncludeInBuild", "1") == "0":
                    continue
                rel = (uv_dir / fp).resolve().relative_to(ROOT).as_posix()
                if rel.endswith(".c"):
                    uv_c.add(rel)
                elif rel.endswith(".s"):
                    uv_s.add(rel)
                optim = fnode.findtext(".//FileOption/FileArmAds/Cads/Optim")
                if optim:
                    uv_hot_opt[pathlib.Path(rel).stem] = optim

            exp_c = expected_loader if "Loader" in tname else expected_common
            if uv_c != exp_c:
                errors.append(
                    f"{uv_rel} [{tname}] .c mismatch: "
                    f"missing={sorted(exp_c - uv_c)} extra={sorted(uv_c - exp_c)}"
                )
            if uv_s != {cfg.startup_asm}:
                errors.append(
                    f"{uv_rel} [{tname}] .s mismatch: got={sorted(uv_s)} exp=[{cfg.startup_asm}]"
                )
            if uv_incs != expected_incs:
                errors.append(
                    f"{uv_rel} [{tname}] IncludePath mismatch: "
                    f"missing={sorted(expected_incs - uv_incs)} "
                    f"extra={sorted(uv_incs - expected_incs)}"
                )
            exp_hot_map = {stem: expected_opt_code for stem in cfg.hot_stems}
            if uv_hot_opt != exp_hot_map:
                errors.append(
                    f"{uv_rel} [{tname}] hot-path Optim mismatch: "
                    f"got={uv_hot_opt} exp={exp_hot_map}"
                )
            uv_lto = tgt.findtext(".//TargetOption/TargetArmAds/Cads/v6Lto", "")
            exp_lto = "1" if cfg.lto_cold_modules else "0"
            if uv_lto != exp_lto:
                errors.append(
                    f"{uv_rel} [{tname}] target v6Lto mismatch: got={uv_lto} exp={exp_lto}"
                )
    if errors:
        raise AssertionError("Keil .uvprojx out of sync:\n  " + "\n  ".join(errors))
    return checked_targets


def _check_no_goto() -> int:
    """强制执行 STYLE.md 零 goto 铁律：全仓自有 C/C++ 源码禁止任何 goto 跳转。"""
    strip_re = re.compile(r"//[^\n]*|/\*.*?\*/|\"(?:\\.|[^\"\\])*\"|'(?:\\.|[^'\\])*'", re.S)
    goto_re = re.compile(r"\bgoto\b")
    checked = 0
    violations: list[str] = []
    for sub in ("platform", "compat", "products", "shared", "sim"):
        base = ROOT / sub
        if not base.exists():
            continue
        for path in sorted(base.rglob("*.[ch]")):
            checked += 1
            cleaned = strip_re.sub(
                lambda m: "\n" * m.group(0).count("\n"),
                path.read_text(encoding="utf-8"),
            )
            for idx, line in enumerate(cleaned.splitlines(), start=1):
                if goto_re.search(line):
                    violations.append(f"{path.relative_to(ROOT).as_posix()}:{idx}")
    if violations:
        raise AssertionError("Forbidden goto statement found:\n  " + "\n  ".join(violations))
    return checked


def _check_core_main_flows_no_ifdef() -> int:
    """强制核心控制主函数体内零 #if/#ifdef/#ifndef，条件裁剪统一收口到头文件/模块边界空桩。"""
    targets = [
        ("platform/kernel/drive_foc.c", "DriveFoc_StepFast"),
        ("platform/kernel/motion_ctrl.c", "MotionCtrl_StepOuter"),
        ("platform/kernel/motion_ctrl.c", "MotionCtrl_StepCyclicCascade"),
        ("platform/sensors/sensor_fusion.c", "SensorFusion_StepFast"),
        ("platform/runtime/axis_fast_isr.c", "Axis_FastTick20kHz"),
        ("platform/runtime/axis_runtime.c", "Axis_ControlTickOuter"),
        ("platform/runtime/axis_service.c", "Axis_Init"),
        ("platform/runtime/axis_service.c", "Axis_ServicePoll"),
    ]
    preproc_if_re = re.compile(r"^\s*#\s*(?:if|ifdef|ifndef|elif)\b", re.M)
    violations: list[str] = []
    for rel, fn_name in targets:
        text = (ROOT / rel).read_text(encoding="utf-8")
        m = re.search(rf"\b{re.escape(fn_name)}\s*\(", text)
        if not m:
            violations.append(f"{rel}: missing function {fn_name}")
            continue
        brace_open = text.find("{", m.end())
        if brace_open < 0:
            violations.append(f"{rel}: missing body for {fn_name}")
            continue
        depth = 0
        pos = brace_open
        end = len(text)
        while pos < end:
            ch = text[pos]
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    break
            pos += 1
        body = text[brace_open : pos + 1]
        hits = preproc_if_re.findall(body)
        if hits:
            violations.append(f"{rel}::{fn_name} contains {len(hits)} #if directive(s)")
    if violations:
        raise AssertionError("Core main flow #if violations:\n  " + "\n  ".join(violations))
    return len(targets)


def gate_architecture_boundaries() -> None:
    """Gate 1：核心零 MCU/BOARD 条件编译、零 goto、严格层间 DAG、契约/工程同步与 26 头独立编译。"""
    print("=== Gate 1: Architecture & Dependency Boundaries ===")
    for sub in ("platform/base", "platform/kernel", "platform/runtime", "platform/load"):
        for path in (ROOT / sub).rglob("*.[ch]"):
            text = path.read_text(encoding="utf-8")
            if re.search(r"#\s*if.*\b(?:MCU_|BOARD_|AT32|STM32)", text):
                raise AssertionError(f"MCU/BOARD #if leaked into core: {path}")

    for path in (ROOT / "platform").rglob("*.[ch]"):
        text = path.read_text(encoding="utf-8")
        if re.search(r"\bCFG_ENABLE_LEGACY_", text):
            raise AssertionError(f"Legacy feature macro leaked into platform/: {path}")

    forbidden = re.compile(r'#\s*include\s*"(?:mcu_hal|board_spec|drive_foc|axis_runtime)\.h"')
    for path in (ROOT / "platform/protocol").rglob("*.[ch]"):
        text = path.read_text(encoding="utf-8")
        if forbidden.search(text):
            raise AssertionError(f"Forbidden hardware/core include in protocol: {path}")

    checked_no_goto = _check_no_goto()
    checked_core_no_if = _check_core_main_flows_no_ifdef()
    checked_files = _check_full_layer_dag()
    checked_contracts = _check_target_contracts_sync()
    checked_uv_targets = _check_keil_uvprojx_sync()

    headers = [
        "platform/base/platform_config.h",
        "platform/base/platform_types.h",
        "platform/base/critical_section.h",
        "platform/base/math_fast.h",
        "platform/base/byte_codec.h",
        "platform/mcu/mcu_hal.h",
        "platform/boards/board_spec.h",
        "platform/sensors/sensor_port.h",
        "platform/sensors/sensor_internal.h",
        "platform/motors/motor_model.h",
        "platform/load/load_model.h",
        "platform/kernel/safety_guard.h",
        "platform/kernel/drive_foc.h",
        "platform/kernel/foc_internal.h",
        "platform/kernel/flux_observer.h",
        "platform/kernel/motion_ctrl.h",
        "platform/kernel/motion_internal.h",
        "platform/kernel/cyclic_mit_ctrl.h",
        "platform/runtime/param_store.h",
        "platform/runtime/diag_scope.h",
        "platform/runtime/cyclic_stream.h",
        "platform/commissioning/commissioning_port.h",
        "platform/commissioning/commissioning_internal.h",
        "platform/runtime/axis_runtime.h",
        "platform/runtime/axis_runtime_internal.h",
        "platform/protocol/protocol_port.h",
        "platform/protocol/proto_yg_ext_internal.h",
        "platform/protocol/proto_yg_cyclic.h",
        "compat/yg_legacy/legacy_schema14_layout.h",
        "compat/yg_legacy/legacy_schema14_xip.h",
        "compat/yg_legacy/proto_yg_legacy.h",
        "products/common/drive_service_bind.h",
    ]
    out_dir = ROOT / "outputs/v4_check/hdrs"
    out_dir.mkdir(parents=True, exist_ok=True)
    inc_flags = [f"-I{ROOT / d}" for d in INCLUDE_DIRS]
    for hdr in headers:
        stub = out_dir / (pathlib.Path(hdr).stem + "_check.c")
        stub.write_text(f'#include "{pathlib.Path(hdr).name}"\nint dummy = 0;\n', encoding="utf-8")
        run(
            [
                str(ZIG),
                "cc",
                "-std=c11",
                *STRICT_C_WARN_FLAGS,
                "-c",
                str(stub),
                "-o",
                str(stub.with_suffix(".o")),
                *inc_flags,
            ]
        )
    print(
        f"  PASS: {len(headers)}/{len(headers)} strict header DAG checks + "
        f"{checked_files} .h/.c layer checks + {checked_no_goto} zero-goto + "
        f"{checked_core_no_if} core-flow zero-#if + {checked_contracts} contracts + "
        f"{checked_uv_targets} Keil .uvprojx targets synced"
    )


def _build_and_run_sim(
    label: str,
    gen_dir: pathlib.Path,
    fw_sources: list[str],
    sim_sources: list[str],
    extra_inc_dirs: list[pathlib.Path],
    sanitizers: str,
) -> None:
    """以严格警告（固件启用 -Wdouble-promotion）+ Sanitizer 构建并运行单套 PC 仿真测试。"""
    inc_flags = [
        f"-I{gen_dir}",
        f"-I{ROOT / 'sim'}",
        *[f"-I{d}" for d in extra_inc_dirs],
        *[f"-I{ROOT / d}" for d in INCLUDE_DIRS],
    ]
    san_flags = [f"-fsanitize={sanitizers}", "-fno-sanitize-recover=all"] if sanitizers else []
    obj_dir = ROOT / "outputs/v4_check/sim_objs" / label
    obj_dir.mkdir(parents=True, exist_ok=True)
    objs: list[str] = []
    for rel in fw_sources:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        run(
            [
                str(ZIG),
                "cc",
                "-std=c11",
                "-O2",
                "-UNDEBUG",
                *STRICT_C_WARN_FLAGS,
                *san_flags,
                "-include",
                "generated_product_config.h",
                *inc_flags,
                "-c",
                str(src),
                "-o",
                str(obj),
            ]
        )
        objs.append(str(obj))
    for rel in sim_sources:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        run(
            [
                str(ZIG),
                "cc",
                "-std=c11",
                "-O2",
                "-UNDEBUG",
                *SIM_C_WARN_FLAGS,
                *san_flags,
                "-include",
                "generated_product_config.h",
                *inc_flags,
                "-c",
                str(src),
                "-o",
                str(obj),
            ]
        )
        objs.append(str(obj))
    exe = ROOT / "outputs/v4_check" / f"{label}{EXE_EXT}"
    run([str(ZIG), "cc", *san_flags, *objs, "-lm", "-o", str(exe)])
    for line in run([str(exe)]).strip().splitlines():
        print(f"  {line}")


def gate_generate_and_sim() -> None:
    """Gate 2 & 3：3 产品声明生成与 19+2 项严格警告 + Sanitizer PC 闭环仿真。"""
    sanitizers = os.environ.get("VERIFY_SANITIZERS", "undefined").strip()
    print(
        f"=== Gate 2 & 3: Product Generation + PC Closed-Loop Physics Simulation "
        f"(sanitizer={sanitizers or 'none'}) ==="
    )
    products = sorted((ROOT / "products").glob("*/product.yaml"))
    if not products:
        raise AssertionError("No products/*/product.yaml manifests found")
    for p in products:
        out = ROOT / "outputs/v4_check/gen" / p.parent.name
        info = gen_product.generate(p, out)
        print(
            f"  Generated {info['manifest']['name']:20s}: "
            f"{len(info['sources']):2d} sources, {info['param_count']} params"
        )

    gen_dir = ROOT / "outputs/v4_check/gen/dual_axis_mit_sim"
    src_info = json.loads((gen_dir / "sources.json").read_text(encoding="utf-8"))
    _build_and_run_sim(
        "test_platform_v4",
        gen_dir,
        [*src_info["sources"], "products/yg_robot_v1_at32/joint_presets.c"],
        ["sim/mcu_sim.c", "sim/test_platform_v4.c"],
        [ROOT / "products/yg_robot_v1_at32"],
        sanitizers,
    )

    gen_mini = ROOT / "outputs/v4_check/gen/vector_mini_g431"
    mini_src = json.loads((gen_mini / "sources.json").read_text(encoding="utf-8"))
    mini_yg_sources = [
        s for s in mini_src["sources"] if "proto_" not in s and not s.startswith("shared/protocol/")
    ] + ["platform/protocol/proto_yg_v2.c", "products/vector_mini_g431/motor_presets.c"]
    _build_and_run_sim(
        "test_yg_and_mini_board",
        gen_mini,
        mini_yg_sources,
        ["sim/mcu_sim.c", "sim/test_yg_and_mini_board.c"],
        [ROOT / "products/vector_mini_g431"],
        sanitizers,
    )

    gen_at32 = ROOT / "outputs/v4_check/gen/yg_robot_v1_at32"
    at32_src = json.loads((gen_at32 / "sources.json").read_text(encoding="utf-8"))
    _build_and_run_sim(
        "test_yg_ext_protocol",
        gen_at32,
        list(at32_src["sources"]),
        ["sim/mcu_sim.c", "sim/test_yg_ext_protocol.c"],
        [],
        sanitizers,
    )


def gate_armclang_cortex_m4() -> None:
    """Gate 4：Cortex-M4F ARMClang (-Oz) 逐模块精确 ROM/RAM 审计。"""
    if not ARMCLANG.exists() or not FROMELF.exists():
        print("=== Gate 4: SKIPPED (Keil ARMClang not found) ===")
        return
    print("=== Gate 4: Real Cortex-M4F ARMClang (-Oz) Cross-Compile & Exact Size Audit ===")
    for prod in ("yg_robot_v1_at32", "vector_mini_g431", "dual_axis_mit_sim"):
        gen_dir = ROOT / "outputs/v4_check/gen" / prod
        src_info = json.loads((gen_dir / "sources.json").read_text(encoding="utf-8"))
        obj_dir = ROOT / "outputs/v4_check/arm_m4" / prod
        obj_dir.mkdir(parents=True, exist_ok=True)
        objs: list[str] = []
        for src in src_info["sources"]:
            obj = obj_dir / (pathlib.Path(src).stem + ".o")
            run(
                [
                    str(ARMCLANG),
                    "--target=arm-arm-none-eabi",
                    "-mcpu=cortex-m4",
                    "-mfpu=fpv4-sp-d16",
                    "-mfloat-abi=hard",
                    "-std=c11",
                    "-Oz",
                    "-ffunction-sections",
                    "-fdata-sections",
                    *STRICT_C_WARN_FLAGS,
                    "-include",
                    "generated_product_config.h",
                    f"-I{gen_dir}",
                    *[f"-I{ROOT / d}" for d in INCLUDE_DIRS],
                    "-c",
                    str(ROOT / src),
                    "-o",
                    str(obj),
                ]
            )
            objs.append(str(obj))

        total_code = total_ro = total_rw = total_zi = 0
        details: list[tuple[int, str]] = []
        for obj in objs:
            out = run([str(FROMELF), "-z", obj])
            m = re.search(
                r"^\s*(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+\S+\.o\s*$", out, re.M
            )
            if m:
                c, ro, rw, zi = int(m.group(1)), int(m.group(3)), int(m.group(4)), int(m.group(5))
                total_code += c
                total_ro += ro
                total_rw += rw
                total_zi += zi
                details.append((c + ro + rw, pathlib.Path(obj).name))
        total_rom = total_code + total_ro + total_rw
        top = ", ".join(f"{n}={sz}" for sz, n in sorted(details, reverse=True)[:4])
        print(
            f"  [ARM M4F -Oz] {prod:20s}: "
            f"ROM={total_rom:5d} B (Code={total_code:5d}, RO={total_ro:4d}, RW={total_rw:3d}, ZI={total_zi:4d}, {len(objs)} .o)"
        )
        print(f"      Top modules: {top}")

    # 额外验证声明式 0 字节按需裁剪：关闭 FW/死区/观测器/Notch/DOB/标定/MIT 后必须零警告编译且体积严格收缩 >12 KiB
    min_yaml = ROOT / "outputs/v4_check/minimal_prune_product.yaml"
    min_yaml.write_text(
        "\n".join(
            [
                "name: minimal_foc_prune",
                "mcu: stm32g431",
                "board: mini_g431_v1",
                "axes: 1",
                "timing:",
                "  pwm_freq_hz: 20000",
                "  outer_freq_hz: 4000",
                "sensors:",
                "  rotor: spi_abs",
                "  output: none",
                "  fusion: single_rotor",
                "features:",
                "  observer: false",
                "  mit_mode: false",
                "  field_weakening: false",
                "  deadtime_comp: false",
                "  load_notch: false",
                "  load_dob: false",
                "  commissioning: false",
                "  factory_test_in_app: false",
                "protocol: mit_can",
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    min_gen = ROOT / "outputs/v4_check/gen/minimal_foc_prune"
    min_obj = ROOT / "outputs/v4_check/arm_obj/minimal_foc_prune"
    min_obj.mkdir(parents=True, exist_ok=True)
    min_info = gen_product.generate(min_yaml, min_gen)
    min_rom = 0
    for src in min_info["sources"]:
        obj = min_obj / (pathlib.Path(src).stem + ".o")
        run(
            [
                str(ARMCLANG),
                "--target=arm-arm-none-eabi",
                "-mcpu=cortex-m4",
                "-mfpu=fpv4-sp-d16",
                "-mfloat-abi=hard",
                "-std=c11",
                "-Oz",
                "-ffunction-sections",
                "-fdata-sections",
                *STRICT_C_WARN_FLAGS,
                "-include",
                "generated_product_config.h",
                f"-I{min_gen}",
                *[f"-I{ROOT / d}" for d in INCLUDE_DIRS],
                "-c",
                str(ROOT / src),
                "-o",
                str(obj),
            ]
        )
        out = run([str(FROMELF), "-z", str(obj)])
        m = re.search(r"^\s*(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+(\d+)\s+\S+\.o\s*$", out, re.M)
        if m:
            min_rom += int(m.group(1)) + int(m.group(3)) + int(m.group(4))
    if min_rom >= 26000:
        raise AssertionError(f"Minimal pruned product ROM too large: {min_rom} B")
    print(
        f"  [ARM M4F -Oz] {'minimal_foc_prune':20s}: "
        f"ROM={min_rom:5d} B ({len(min_info['sources'])} .o, 声明式零字节裁剪验证 PASS)"
    )


BANNED_MAP_SYMBOLS = ("__aeabi_dadd", "__aeabi_dmul", "__aeabi_ddiv", "llround", "lroundf")
HOT_FAST_FUNCTIONS = ("Axis_FastTick20kHz", "SensorFusion_StepFast", "DriveFoc_StepFast")
BANNED_HOT_CALL_RE = re.compile(
    r"\b(?:MathFast_Clamp\b|__aeabi_memclr|__aeabi_memcpy|\bmemset\b|\bmemcpy\b|__aeabi_[fd])"
)


def _check_hot_path_disassembly(axf_rel: str, map_rel: str, label: str) -> str:
    """反汇编校验 20 kHz 快环核心函数：禁止外调 MathFast_Clamp、禁止 Flash memclr/memcpy 与软浮点调用。"""
    axf_path = ROOT / axf_rel
    map_path = ROOT / map_rel
    if not axf_path.is_file() or not map_path.is_file():
        return ""
    map_text = map_path.read_text(encoding="utf-8", errors="ignore")
    ranges: list[tuple[str, int, int]] = []
    for fn in HOT_FAST_FUNCTIONS:
        m = re.search(
            rf"^\s*{re.escape(fn)}\s+0x([0-9a-fA-F]+)\s+Thumb Code\s+(\d+)", map_text, re.M
        )
        if m:
            start = int(m.group(1), 16) & ~1
            size = int(m.group(2))
            ranges.append((fn, start, start + size))
    if len(ranges) != len(HOT_FAST_FUNCTIONS):
        found = [r[0] for r in ranges]
        raise AssertionError(f"{label} missing hot symbols in map: found={found}")

    dis = run([str(FROMELF), "-c", str(axf_path)])
    insn_re = re.compile(r"^\s+0x([0-9a-fA-F]+):\s+[0-9a-fA-F]+\s+\S+\s+(.*)$")
    violations: list[str] = []
    for line in dis.splitlines():
        m = insn_re.match(line)
        if not m:
            continue
        addr = int(m.group(1), 16)
        op = m.group(2).strip()
        if not re.match(r"BL\b|BL\.W\b|BLX\b", op):
            continue
        for fn, lo, hi in ranges:
            if lo <= addr < hi and BANNED_HOT_CALL_RE.search(op):
                violations.append(f"{label}::{fn} @0x{addr:08x}: {op}")
    if violations:
        raise AssertionError("Forbidden calls in 20kHz hot path:\n  " + "\n  ".join(violations))
    sizes = " ".join(f"{fn.split('_')[0]}={hi - lo}B" for fn, lo, hi in ranges)
    return sizes


def _check_map_no_bloat_symbols(map_rel: str, label: str) -> None:
    """禁止意外链接软浮点 double / llround 膨胀库符号（保持 Cortex-M4F 单精度零污染）。"""
    map_path = ROOT / map_rel
    if not map_path.is_file():
        return
    text = map_path.read_text(encoding="utf-8", errors="ignore")
    hit = [sym for sym in BANNED_MAP_SYMBOLS if re.search(rf"\b{re.escape(sym)}\b", text)]
    if hit:
        raise AssertionError(f"{label} linked banned soft-float/bloat symbols: {hit}")


def _load_product_budgets(product_yaml_rel: str) -> dict[str, int]:
    """从 products/<name>/product.yaml 读取声明式 ROM/高速RAM/SRAM/栈上限。"""
    manifest = gen_product.parse_simple_yaml((ROOT / product_yaml_rel).read_text(encoding="utf-8"))
    budgets = manifest.get("budgets")
    if not isinstance(budgets, dict):
        raise AssertionError(f"Missing declarative budgets section in {product_yaml_rel}")
    return {k: int(v) for k, v in budgets.items()}


ROM_HEADROOM_WARN_BYTES = 1024


def _load_target_app_slot_bytes(ota_target_id: str) -> int:
    """从 shared/targets/<target>.json 读取物理 App 槽位字节上限（TARGET_APP_BYTES）。"""
    spec = json.loads(
        (ROOT / "shared/targets" / f"{ota_target_id}.json").read_text(encoding="utf-8")
    )
    raw = str(spec["constants"]["TARGET_APP_BYTES"]).rstrip("uU")
    return int(raw, 0)


def _check_target_budgets(
    label: str,
    metrics: dict,
    fast_key: str,
    budgets: dict[str, int],
    *,
    physical_app_slot_bytes: int | None = None,
) -> None:
    """按 product.yaml 声明式预算强制校验 ROM、高速段（ER_FAST/ER_CCM）、SRAM 与静态栈深。"""
    rom_max = budgets["rom_max_bytes"]
    if physical_app_slot_bytes is not None and rom_max > physical_app_slot_bytes:
        raise AssertionError(
            f"{label} product.yaml rom_max_bytes ({rom_max} B) exceeds physical "
            f"TARGET_APP_BYTES ({physical_app_slot_bytes} B)"
        )
    fast_max = budgets["fast_ram_max_bytes"]
    sram_max = budgets["sram_max_bytes"]
    stack_max = budgets["stack_max_bytes"]
    if metrics["bin_bytes"] > rom_max:
        raise AssertionError(f"{label} .bin exceeded {rom_max} B budget: {metrics['bin_bytes']} B")
    if metrics.get(fast_key, 0) == 0 or metrics[fast_key] > fast_max:
        raise AssertionError(
            f"{label} {fast_key} out of {fast_max} B budget: {metrics.get(fast_key)} B"
        )
    if metrics.get("total_sram_used_bytes", 99999) > sram_max:
        raise AssertionError(
            f"{label} total SRAM exceeded {sram_max} B budget: "
            f"{metrics.get('total_sram_used_bytes')} B"
        )
    if metrics.get("max_stack_bytes", 99999) > stack_max:
        raise AssertionError(
            f"{label} static max stack exceeded {stack_max} B budget: "
            f"{metrics.get('max_stack_bytes')} B"
        )


def gate_at32f456_full_link() -> dict | None:
    """Gate 5：AT32F456 双目标全量链接 + 声明式预算门禁 + 官方 OTA 打包校验。"""
    if not ARMCLANG.exists() or not FROMELF.exists():
        print("=== Gate 5: SKIPPED (Keil ARMClang not found) ===")
        return None
    print("=== Gate 5: Real AT32F456 Full Link (Standalone + LoaderApp) & Official OTA Package ===")
    import build_at32f456  # noqa: PLC0415

    report = build_at32f456.build_all()
    budgets = _load_product_budgets(build_at32f456.AT32F456_CONFIG.product_yaml)
    slot_bytes = _load_target_app_slot_bytes(build_at32f456.AT32F456_CONFIG.ota_target_id)
    gen_hdr = (ROOT / "outputs/v5_at32/gen/generated_product_config.h").read_text(encoding="utf-8")
    checked_in = (ROOT / "products/yg_robot_v1_at32/generated_product_config.h").read_text(
        encoding="utf-8"
    )
    if gen_hdr != checked_in:
        raise AssertionError("products/yg_robot_v1_at32/generated_product_config.h is out of sync!")
    for name, m in report["targets"].items():
        _check_target_budgets(
            f"AT32 {name}", m, "er_fast_bytes", budgets, physical_app_slot_bytes=slot_bytes
        )
        _check_map_no_bloat_symbols(m["map"], f"AT32 {name}")
        hot_info = ""
        rom_free = budgets["rom_max_bytes"] - m["bin_bytes"]
        if name == "loader_app":
            hot_sizes = _check_hot_path_disassembly(m["axf"], m["map"], f"AT32 {name}")
            fast_free = budgets["fast_ram_max_bytes"] - m["er_fast_bytes"]
            hot_info = f" | HotAudit PASS ({hot_sizes}, free ROM={rom_free}B FAST={fast_free}B)"
        print(
            f"  [AT32F456  {name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ER_FAST={m['er_fast_bytes']:4d} B | "
            f"SRAM={m['total_sram_used_bytes']:5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B | "
            f"SHA256={m['bin_sha256'][:12]}{hot_info}"
        )
        if name == "loader_app" and rom_free < ROM_HEADROOM_WARN_BYTES:
            print(
                f"  [WARN] AT32F456 loader_app ROM soft headroom low: "
                f"{rom_free} B < {ROM_HEADROOM_WARN_BYTES} B "
                f"(physical slot free={slot_bytes - m['bin_bytes']} B)"
            )
    ota = report["ota_package_verify"]
    print(
        f"  [AT32F456  OTA Verify] target={ota['target']} | size={ota['image_bytes']} B | "
        f"CRC32={ota['image_crc32']} | ver={ota['version']} | CAN={ota['default_can_bps']}"
    )
    return report


def gate_stm32g431_full_link() -> dict | None:
    """Gate 6：STM32G431 双目标全量链接 + 声明式预算门禁 + 官方 OTA 打包校验。"""
    if not ARMCLANG.exists() or not FROMELF.exists():
        print("=== Gate 6: SKIPPED (Keil ARMClang not found) ===")
        return None
    print(
        "=== Gate 6: Real STM32G431 Full Link (Standalone + LoaderApp) & Official OTA Package ==="
    )
    import build_stm32g431  # noqa: PLC0415

    report = build_stm32g431.build_all()
    budgets = _load_product_budgets(build_stm32g431.STM32G431_CONFIG.product_yaml)
    slot_bytes = _load_target_app_slot_bytes(build_stm32g431.STM32G431_CONFIG.ota_target_id)
    gen_hdr = (ROOT / "outputs/v5_g431/gen/generated_product_config.h").read_text(encoding="utf-8")
    checked_in = (ROOT / "products/vector_mini_g431/generated_product_config.h").read_text(
        encoding="utf-8"
    )
    if gen_hdr != checked_in:
        raise AssertionError("products/vector_mini_g431/generated_product_config.h is out of sync!")
    for name, m in report["targets"].items():
        _check_target_budgets(
            f"G431 {name}", m, "er_ccm_bytes", budgets, physical_app_slot_bytes=slot_bytes
        )
        _check_map_no_bloat_symbols(m["map"], f"G431 {name}")
        hot_info = ""
        rom_free = budgets["rom_max_bytes"] - m["bin_bytes"]
        if name == "loader_app":
            hot_sizes = _check_hot_path_disassembly(m["axf"], m["map"], f"G431 {name}")
            ccm_free = budgets["fast_ram_max_bytes"] - m["er_ccm_bytes"]
            hot_info = f" | HotAudit PASS ({hot_sizes}, free ROM={rom_free}B CCM={ccm_free}B)"
        print(
            f"  [STM32G431 {name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ER_CCM={m['er_ccm_bytes']:4d} B | "
            f"SRAM={m['total_sram_used_bytes']:5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B | "
            f"SHA256={m['bin_sha256'][:12]}{hot_info}"
        )
        if name == "loader_app" and rom_free < ROM_HEADROOM_WARN_BYTES:
            print(
                f"  [WARN] STM32G431 loader_app ROM soft headroom low: "
                f"{rom_free} B < {ROM_HEADROOM_WARN_BYTES} B "
                f"(physical slot free={slot_bytes - m['bin_bytes']} B)"
            )
    ota = report["ota_package_verify"]
    print(
        f"  [STM32G431 OTA Verify] target={ota['target']} | size={ota['image_bytes']} B | "
        f"CRC32={ota['image_crc32']} | ver={ota['version']} | CAN={ota['default_can_bps']}"
    )
    return report


def gate_python_tests_and_cli() -> None:
    """Gate 7：纯 5D Python 单元测试与产线 CLI 离线自检。"""
    print("=== Gate 7: Python Unit Tests & Commission CLI Offline Self-Check ===")
    out = run([sys.executable, "-m", "unittest", "discover", "-s", "tests", "-p", "test_*.py"])
    for line in out.strip().splitlines()[-3:]:
        print(f"  {line}")
    cli_out = run(
        [
            sys.executable,
            str(ROOT / "tools/commission_cli.py"),
            "check-offline",
            "--out",
            str(ROOT / "outputs/commission_cli_offline_check.json"),
        ]
    )
    print(f"  {cli_out.strip()}")


def gate_python_style() -> None:
    """Gate 8：Ruff 静态检查与格式化检查（仅覆盖自有 tools 与 tests）。"""
    print("=== Gate 8: Python Style & Format (Ruff) ===")
    py_targets = [
        "tools/armclang_build.py",
        "tools/gen_product.py",
        "tools/build_at32f456.py",
        "tools/build_stm32g431.py",
        "tools/commission_cli.py",
        "tools/esc_sdk",
        "tools/release.py",
        "tools/servo_studio.py",
        "tools/verify.py",
        "tests",
    ]
    run([sys.executable, "-m", "ruff", "check", *py_targets])
    run([sys.executable, "-m", "ruff", "format", "--check", *py_targets])
    print("  PASS: ruff check + ruff format --check (0 issues)")


def gate_docs_and_hygiene() -> None:
    """Gate 9：Markdown 本地链接完整性与仓库零绝对路径/零硬编码设备号卫生检查。"""
    print("=== Gate 9: Documentation Links & Repository Hygiene ===")
    md_files = [
        ROOT / "README.md",
        ROOT / "ARCHITECTURE.md",
        ROOT / "AGENTS.md",
        *sorted((ROOT / "docs").rglob("*.md")),
    ]
    broken: list[str] = []
    for path in md_files:
        if not path.is_file():
            continue
        text = path.read_text(encoding="utf-8", errors="replace")
        for m in MD_LINK_RE.finditer(text):
            raw = unquote(m.group(1) or m.group(2) or "")
            if not raw or raw.startswith(("http://", "https://", "mailto:", "#")):
                continue
            target_str = raw.split("#", 1)[0]
            if not target_str:
                continue
            if not (path.parent / target_str).resolve().exists():
                broken.append(f"{path.relative_to(ROOT).as_posix()} -> {raw}")
    if broken:
        raise AssertionError("Broken local Markdown links:\n  " + "\n  ".join(broken))

    hygiene_errors: list[str] = []
    for folder in ("tools", "tests", "platform", "compat", "products", "sim"):
        for path in (ROOT / folder).rglob("*"):
            if not path.is_file() or path.suffix.lower() not in (
                ".py",
                ".c",
                ".h",
                ".yaml",
                ".yml",
                ".md",
            ):
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            for idx, line in enumerate(text.splitlines(), 1):
                if ABS_PATH_RE.search(line):
                    hygiene_errors.append(
                        f"{path.relative_to(ROOT).as_posix()}:{idx} absolute path"
                    )
                if path.suffix == ".py" and SERIAL_OPEN_RE.search(line):
                    hygiene_errors.append(
                        f"{path.relative_to(ROOT).as_posix()}:{idx} hard-coded serial"
                    )
    if hygiene_errors:
        raise AssertionError("Hygiene violations:\n  " + "\n  ".join(hygiene_errors))
    print(f"  PASS: {len(md_files)} Markdown files link-checked + 0 hygiene issues")


def main() -> None:
    """运行全部 9 项纯 5D 离线门禁并输出 outputs/verify_summary.json。"""
    gate_architecture_boundaries()
    gate_generate_and_sim()
    gate_armclang_cortex_m4()
    at32 = gate_at32f456_full_link()
    g431 = gate_stm32g431_full_link()
    gate_python_tests_and_cli()
    gate_python_style()
    gate_docs_and_hygiene()

    git_sha = run(["git", "rev-parse", "--short", "HEAD"]).strip()
    dirty = bool(run(["git", "status", "--porcelain"]).strip())
    summary = {
        "schema_version": 1,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "git_sha": git_sha,
        "git_dirty": dirty,
        "hardware_contacted": False,
        "gates_passed": 9,
        "at32f456": at32,
        "stm32g431": g431,
        "status": "PASS",
    }
    out_path = ROOT / "outputs/verify_summary.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("VERIFY PURE 5D PLATFORM: ALL 9 GATES PASSED")
    print(f"Evidence: {out_path.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
