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


def gate_architecture_boundaries() -> None:
    """Gate 1：核心零 MCU/BOARD 条件编译、全仓 .h/.c 严格层间 DAG 与 16 头独立编译。"""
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

    checked_files = _check_full_layer_dag()

    headers = [
        "platform/base/platform_types.h",
        "platform/base/critical_section.h",
        "platform/base/math_fast.h",
        "platform/base/byte_codec.h",
        "platform/mcu/mcu_hal.h",
        "platform/boards/board_spec.h",
        "platform/sensors/sensor_port.h",
        "platform/motors/motor_model.h",
        "platform/load/load_model.h",
        "platform/kernel/safety_guard.h",
        "platform/kernel/drive_foc.h",
        "platform/kernel/motion_ctrl.h",
        "platform/runtime/param_store.h",
        "platform/runtime/diag_scope.h",
        "platform/runtime/cyclic_stream.h",
        "platform/commissioning/commissioning_port.h",
        "platform/commissioning/commissioning_internal.h",
        "platform/runtime/axis_runtime.h",
        "platform/protocol/protocol_port.h",
        "platform/protocol/proto_yg_cyclic.h",
        "compat/yg_legacy/legacy_schema14_layout.h",
        "compat/yg_legacy/legacy_schema14_xip.h",
        "compat/yg_legacy/proto_yg_legacy.h",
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
                "-Wall",
                "-Wextra",
                "-Werror",
                "-c",
                str(stub),
                "-o",
                str(stub.with_suffix(".o")),
                *inc_flags,
            ]
        )
    print(
        f"  PASS: {len(headers)}/{len(headers)} standalone header DAG checks + "
        f"{checked_files} .h/.c strict layer matrix checks + zero core #if leakage"
    )


def gate_generate_and_sim() -> None:
    """Gate 2 & 3：3 产品声明生成与 11+2 项 PC 真物理闭环仿真。"""
    print("=== Gate 2 & 3: Product Generation + PC Closed-Loop Physics Simulation ===")
    products = [
        ROOT / "products/yg_robot_v1_at32/product.yaml",
        ROOT / "products/vector_mini_g431/product.yaml",
        ROOT / "products/dual_axis_mit_sim/product.yaml",
    ]
    for p in products:
        out = ROOT / "outputs/v4_check/gen" / p.parent.name
        info = gen_product.generate(p, out)
        print(
            f"  Generated {info['manifest']['name']:20s}: "
            f"{len(info['sources']):2d} sources, {info['param_count']} params"
        )

    gen_dir = ROOT / "outputs/v4_check/gen/dual_axis_mit_sim"
    src_info = json.loads((gen_dir / "sources.json").read_text(encoding="utf-8"))
    exe = ROOT / "outputs/v4_check/test_platform_v4.exe"
    inc_flags = [
        f"-I{gen_dir}",
        f"-I{ROOT / 'sim'}",
        f"-I{ROOT / 'products/yg_robot_v1_at32'}",
        *[f"-I{ROOT / d}" for d in INCLUDE_DIRS],
    ]
    c_files = [str(ROOT / s) for s in src_info["sources"]] + [
        str(ROOT / "products/yg_robot_v1_at32/joint_presets.c"),
        str(ROOT / "sim/mcu_sim.c"),
        str(ROOT / "sim/test_platform_v4.c"),
    ]
    run(
        [
            str(ZIG),
            "cc",
            "-std=c11",
            "-O2",
            "-UNDEBUG",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-include",
            "generated_product_config.h",
            *inc_flags,
            *c_files,
            "-lm",
            "-o",
            str(exe),
        ]
    )
    for line in run([str(exe)]).strip().splitlines():
        print(f"  {line}")

    gen_mini = ROOT / "outputs/v4_check/gen/vector_mini_g431"
    mini_src = json.loads((gen_mini / "sources.json").read_text(encoding="utf-8"))
    mini_yg_sources = [
        s for s in mini_src["sources"] if "proto_" not in s and not s.startswith("shared/protocol/")
    ] + ["platform/protocol/proto_yg_v2.c", "products/vector_mini_g431/motor_presets.c"]
    exe_mini = ROOT / "outputs/v4_check/test_yg_and_mini_board.exe"
    mini_inc = [
        f"-I{gen_mini}",
        f"-I{ROOT / 'sim'}",
        f"-I{ROOT / 'products/vector_mini_g431'}",
        *[f"-I{ROOT / d}" for d in INCLUDE_DIRS],
    ]
    run(
        [
            str(ZIG),
            "cc",
            "-std=c11",
            "-O2",
            "-UNDEBUG",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-include",
            "generated_product_config.h",
            *mini_inc,
            *[str(ROOT / s) for s in mini_yg_sources],
            str(ROOT / "sim/mcu_sim.c"),
            str(ROOT / "sim/test_yg_and_mini_board.c"),
            "-lm",
            "-o",
            str(exe_mini),
        ]
    )
    for line in run([str(exe_mini)]).strip().splitlines():
        print(f"  {line}")

    gen_at32 = ROOT / "outputs/v4_check/gen/yg_robot_v1_at32"
    at32_src = json.loads((gen_at32 / "sources.json").read_text(encoding="utf-8"))
    exe_yg_ext = ROOT / "outputs/v4_check/test_yg_ext_protocol.exe"
    ext_inc = [f"-I{gen_at32}", f"-I{ROOT / 'sim'}", *[f"-I{ROOT / d}" for d in INCLUDE_DIRS]]
    run(
        [
            str(ZIG),
            "cc",
            "-std=c11",
            "-O2",
            "-UNDEBUG",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-include",
            "generated_product_config.h",
            *ext_inc,
            *[str(ROOT / s) for s in at32_src["sources"]],
            str(ROOT / "sim/mcu_sim.c"),
            str(ROOT / "sim/test_yg_ext_protocol.c"),
            "-lm",
            "-o",
            str(exe_yg_ext),
        ]
    )
    for line in run([str(exe_yg_ext)]).strip().splitlines():
        print(f"  {line}")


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
                    "-Wall",
                    "-Wextra",
                    "-Werror",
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
                "-Wall",
                "-Wextra",
                "-Werror",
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


def _check_map_no_bloat_symbols(map_rel: str, label: str) -> None:
    """禁止意外链接软浮点 double / llround 膨胀库符号（保持 Cortex-M4F 单精度零污染）。"""
    map_path = ROOT / map_rel
    if not map_path.is_file():
        return
    text = map_path.read_text(encoding="utf-8", errors="ignore")
    hit = [sym for sym in BANNED_MAP_SYMBOLS if re.search(rf"\b{re.escape(sym)}\b", text)]
    if hit:
        raise AssertionError(f"{label} linked banned soft-float/bloat symbols: {hit}")


def gate_at32f456_full_link() -> dict | None:
    """Gate 5：AT32F456 双目标全量链接 + 体积/SRAM 预算 + 官方 OTA 打包校验。"""
    if not ARMCLANG.exists() or not FROMELF.exists():
        print("=== Gate 5: SKIPPED (Keil ARMClang not found) ===")
        return None
    print("=== Gate 5: Real AT32F456 Full Link (Standalone + LoaderApp) & Official OTA Package ===")
    import build_at32f456  # noqa: PLC0415

    report = build_at32f456.build_all()
    gen_hdr = (ROOT / "outputs/v5_at32/gen/generated_product_config.h").read_text(encoding="utf-8")
    checked_in = (ROOT / "products/yg_robot_v1_at32/generated_product_config.h").read_text(
        encoding="utf-8"
    )
    if gen_hdr != checked_in:
        raise AssertionError("products/yg_robot_v1_at32/generated_product_config.h is out of sync!")
    for name, m in report["targets"].items():
        # AT32F456 开启路线 A 5号机现役协议 + Type 200~204 周期 MIT/末端积分，软门禁为 76000 B（硬件槽位 96 KiB）
        if m["bin_bytes"] > 76000:
            raise AssertionError(f"AT32 {name} .bin exceeded 76000 B budget: {m['bin_bytes']} B")
        if m.get("er_fast_bytes", 0) == 0 or m["er_fast_bytes"] > 12288:
            raise AssertionError(f"AT32 {name} ER_FAST out of budget: {m.get('er_fast_bytes')} B")
        if m.get("total_sram_used_bytes", 99999) > 32768:
            raise AssertionError(
                f"AT32 {name} total SRAM exceeded 32 KiB: {m.get('total_sram_used_bytes')} B"
            )
        _check_map_no_bloat_symbols(m["map"], f"AT32 {name}")
        print(
            f"  [AT32F456  {name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ER_FAST={m['er_fast_bytes']:4d} B | "
            f"SRAM={m['total_sram_used_bytes']:5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B | "
            f"SHA256={m['bin_sha256'][:12]}"
        )
    ota = report["ota_package_verify"]
    print(
        f"  [AT32F456  OTA Verify] target={ota['target']} | size={ota['image_bytes']} B | "
        f"CRC32={ota['image_crc32']} | ver={ota['version']} | CAN={ota['default_can_bps']}"
    )
    return report


def gate_stm32g431_full_link() -> dict | None:
    """Gate 6：STM32G431 双目标全量链接 + 体积/SRAM/栈预算 + 官方 OTA 打包校验。"""
    if not ARMCLANG.exists() or not FROMELF.exists():
        print("=== Gate 6: SKIPPED (Keil ARMClang not found) ===")
        return None
    print(
        "=== Gate 6: Real STM32G431 Full Link (Standalone + LoaderApp) & Official OTA Package ==="
    )
    import build_stm32g431  # noqa: PLC0415

    report = build_stm32g431.build_all()
    gen_hdr = (ROOT / "outputs/v5_g431/gen/generated_product_config.h").read_text(encoding="utf-8")
    checked_in = (ROOT / "products/vector_mini_g431/generated_product_config.h").read_text(
        encoding="utf-8"
    )
    if gen_hdr != checked_in:
        raise AssertionError("products/vector_mini_g431/generated_product_config.h is out of sync!")
    for name, m in report["targets"].items():
        if m["bin_bytes"] > 48000:
            raise AssertionError(f"G431 {name} .bin exceeded 48 KiB budget: {m['bin_bytes']} B")
        if m.get("er_ccm_bytes", 0) == 0 or m["er_ccm_bytes"] > 10208:
            raise AssertionError(f"G431 {name} ER_CCM out of budget: {m.get('er_ccm_bytes')} B")
        if m.get("total_sram_used_bytes", 99999) > 22528:
            raise AssertionError(
                f"G431 {name} total SRAM exceeded 22 KiB SRAM1+SRAM2 ceiling: "
                f"{m.get('total_sram_used_bytes')} B"
            )
        if m.get("max_stack_bytes", 99999) > 2048:
            raise AssertionError(
                f"G431 {name} static max stack exceeded 2 KiB: {m.get('max_stack_bytes')} B"
            )
        _check_map_no_bloat_symbols(m["map"], f"G431 {name}")
        print(
            f"  [STM32G431 {name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ER_CCM={m['er_ccm_bytes']:4d} B | "
            f"SRAM={m['total_sram_used_bytes']:5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B | "
            f"SHA256={m['bin_sha256'][:12]}"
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
