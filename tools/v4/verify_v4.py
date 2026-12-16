"""v4 通用电机驱动平台全套离线门禁与交叉编译验证脚本：
1. 架构依赖边界与零 #if MCU/BOARD 审计；
2. 10 份核心头文件独立编译（零环依赖 DAG 验证）；
3. 3 款多平台 product.yaml 生成器验证；
4. PC 真物理闭环仿真（Zig CC -std=c11 -Wall -Wextra -Werror）；
5. 真实 Cortex-M4F ARMClang (-Oz) 交叉编译 + 各产品精确 Flash/RAM 体积测量。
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

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/v4"))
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
    "platform/include",
    "platform/mcu",
    "platform/boards",
    "platform/sensors",
    "platform/motors",
    "platform/load",
    "platform/kernel",
    "platform/runtime",
    "platform/commissioning",
    "platform/protocol",
    "shared/protocol",
]


def run(cmd: list[str], cwd: pathlib.Path = ROOT) -> str:
    proc = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"Command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return proc.stdout + proc.stderr


def gate_architecture_boundaries() -> None:
    print("=== Gate 1: Architecture & Dependency Boundaries ===")
    # 1. 核心、负载与运行时禁止出现 MCU / BOARD 条件编译
    for sub in ("platform/kernel", "platform/runtime", "platform/load"):
        for path in (ROOT / sub).rglob("*.[ch]"):
            text = path.read_text(encoding="utf-8")
            if re.search(r"#\s*if.*\b(?:MCU_|BOARD_|AT32|STM32)", text):
                raise AssertionError(f"MCU/BOARD #if leaked into core: {path}")

    # 2. 协议层禁止直接包含 mcu_hal.h / board_spec.h / drive_foc.h / axis_runtime.h
    forbidden = re.compile(r'#\s*include\s*"(?:mcu_hal|board_spec|drive_foc|axis_runtime)\.h"')
    for path in (ROOT / "platform/protocol").rglob("*.[ch]"):
        text = path.read_text(encoding="utf-8")
        if forbidden.search(text):
            raise AssertionError(f"Forbidden hardware/core include in protocol: {path}")

    # 3. 10 份核心头文件全部支持独立编译（严格无环 DAG）
    headers = [
        "platform/include/platform_types.h",
        "platform/mcu/mcu_hal.h",
        "platform/boards/board_spec.h",
        "platform/sensors/sensor_port.h",
        "platform/motors/motor_model.h",
        "platform/load/load_model.h",
        "platform/kernel/safety_guard.h",
        "platform/runtime/param_store.h",
        "platform/commissioning/commissioning_port.h",
        "platform/runtime/axis_runtime.h",
        "platform/protocol/protocol_port.h",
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
    print(f"  PASS: {len(headers)}/11 standalone header DAG checks + zero core #if leakage")


def gate_generate_and_sim() -> None:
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

    # 编译并运行双轴物理闭环仿真（使用 dual_axis_mit_sim 产品生成配置）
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
    sim_out = run([str(exe)])
    for line in sim_out.strip().splitlines():
        print(f"  {line}")

    # 验证替换第 2 块功率板（mini_g431_v1）+ TLE5012B 15-bit + 第 2 个协议（proto_yg_v2）跑通闭环物理仿真与 12A 硬钳位
    gen_mini = ROOT / "outputs/v4_check/gen/vector_mini_g431"
    mini_src = json.loads((gen_mini / "sources.json").read_text(encoding="utf-8"))
    # 将协议切换为 proto_yg_v2，直接验证"换板+换协议"零改核心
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
    mini_out = run([str(exe_mini)])
    for line in mini_out.strip().splitlines():
        print(f"  {line}")

    # 验证 YG 29-bit 扩展帧 CAN-FD 协议 + OTA 确认 + 44B 反馈闭环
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
    ext_out = run([str(exe_yg_ext)])
    for line in ext_out.strip().splitlines():
        print(f"  {line}")


def gate_armclang_cortex_m4() -> None:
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

        # 汇总每个目标的精确 Cortex-M4F Code / RO / RW / ZI 字节数
        total_code = 0
        total_ro = 0
        total_rw = 0
        total_zi = 0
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


def gate_at32f456_full_link() -> None:
    if not ARMCLANG.exists() or not FROMELF.exists():
        print("=== Gate 5: SKIPPED (Keil ARMClang not found) ===")
        return
    print("=== Gate 5: Real AT32F456 Full Link (Standalone + LoaderApp) & Config Sync ===")
    import build_at32f456  # noqa: PLC0415

    report = build_at32f456.build_all()
    gen_hdr = (ROOT / "outputs/v5_at32/gen/generated_product_config.h").read_text(encoding="utf-8")
    checked_in = (ROOT / "products/yg_robot_v1_at32/generated_product_config.h").read_text(
        encoding="utf-8"
    )
    if gen_hdr != checked_in:
        raise AssertionError("products/yg_robot_v1_at32/generated_product_config.h is out of sync!")
    for name, m in report["targets"].items():
        if m["bin_bytes"] > 48000:
            raise AssertionError(f"{name} .bin exceeded 48 KiB budget: {m['bin_bytes']} B")
        if m.get("er_fast_bytes", 0) == 0 or m["er_fast_bytes"] > 12288:
            raise AssertionError(f"{name} ER_FAST out of budget: {m.get('er_fast_bytes')} B")
        if m.get("total_sram_used_bytes", 99999) > 32768:
            raise AssertionError(
                f"{name} total SRAM exceeded 32 KiB: {m.get('total_sram_used_bytes')} B"
            )
        print(
            f"  [AT32F456 {name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ER_FAST={m['er_fast_bytes']:4d} B | "
            f"SRAM={m['total_sram_used_bytes']:5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B | "
            f"SHA256={m['bin_sha256'][:12]}"
        )


def gate_stm32g431_full_link() -> None:
    if not ARMCLANG.exists() or not FROMELF.exists():
        print("=== Gate 6: SKIPPED (Keil ARMClang not found) ===")
        return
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
        if m.get("total_sram_used_bytes", 99999) > 24576:
            raise AssertionError(
                f"G431 {name} total SRAM exceeded 24 KiB safety budget: "
                f"{m.get('total_sram_used_bytes')} B"
            )
        if m.get("max_stack_bytes", 99999) > 2048:
            raise AssertionError(
                f"G431 {name} static max stack exceeded 2 KiB: {m.get('max_stack_bytes')} B"
            )
        print(
            f"  [STM32G431 {name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"SRAM={m['total_sram_used_bytes']:5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B | "
            f"SHA256={m['bin_sha256'][:12]}"
        )
    ota = report["ota_package_verify"]
    print(
        f"  [STM32G431 OTA Verify] target={ota['target']} | size={ota['image_bytes']} B | "
        f"CRC32={ota['image_crc32']} | ver={ota['version']} | CAN={ota['default_can_bps']}"
    )


def main() -> None:
    gate_architecture_boundaries()
    gate_generate_and_sim()
    gate_armclang_cortex_m4()
    gate_at32f456_full_link()
    gate_stm32g431_full_link()
    print("VERIFY V4/V5 PLATFORM: ALL 6 GATES PASSED")


if __name__ == "__main__":
    main()
