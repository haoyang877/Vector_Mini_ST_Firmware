"""STM32G431 5D 通用电机驱动平台全量交叉编译、链接与官方 Loader OTA 离线打包校验脚本。

同时构建并度量两款可直接烧录的实机固件（纯 CMSIS 寄存器驱动，零 HAL 臃肿）：
  1. ESC-V5-STM32G431-Standalone (.axf / .hex / .bin / .map)  @ 0x08000000
  2. ESC-V5-STM32G431-LoaderApp  (.axf / .hex / .bin / .map)  @ 0x08004000 (带 +0x200 描述符)
并对 LoaderApp 执行官方 package_image + UpgradePackage.load 严格离线 OTA 兼容性校验。
"""

from __future__ import annotations

import hashlib
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parents[1]
for _rel in ("tools", "tools/ota", "shared/targets"):
    _dir = str(ROOT / _rel)
    if _dir not in sys.path:
        sys.path.insert(0, _dir)

import gen_product  # noqa: E402
import package_image  # noqa: E402
from target_contract import load_target  # noqa: E402
from upgrade_client import UpgradePackage  # noqa: E402


def _find_armclang_bin() -> pathlib.Path:
    env_dir = os.environ.get("KEIL_ARMCLANG_BIN")
    if env_dir:
        return pathlib.Path(env_dir)
    found = shutil.which("armclang")
    if found:
        return pathlib.Path(found).parent
    sys_drive = os.environ.get("SystemDrive", "C:")
    return pathlib.Path(f"{sys_drive}/Keil_v5/ARM/ARMCLANG/bin")


ARM_BIN = _find_armclang_bin()
ARMCLANG = ARM_BIN / "armclang.exe"
ARMASM = ARM_BIN / "armasm.exe"
ARMLINK = ARM_BIN / "armlink.exe"
FROMELF = ARM_BIN / "fromelf.exe"

PLATFORM_INCLUDE_DIRS = [
    "platform/base",
    "platform/mcu",
    "platform/mcu/stm32g431",
    "platform/boards",
    "platform/sensors",
    "platform/motors",
    "platform/load",
    "platform/kernel",
    "platform/runtime",
    "platform/commissioning",
    "platform/protocol",
    "compat/yg_legacy",
    "products/vector_mini_g431",
]

SDK_INCLUDE_DIRS = [
    "vendor/stm32g4/cmsis/include",
    "vendor/stm32g4/cmsis/device",
    "shared/targets/vector_mini_st_g431",
    "shared/targets",
    "shared/protocol",
    "shared/boot",
    "shared/image",
    "shared/checksum",
]

# 纯 CMSIS 寄存器驱动：仅需系统时钟变量初始化文件，不链接 STM32G4xx HAL 源码
SDK_SOURCES = [
    "vendor/stm32g4/cmsis/device/system_stm32g4xx.c",
]

SHARED_SOURCES = [
    "shared/boot/device_identity.c",
    "shared/boot/image_mailbox.c",
    "shared/checksum/crc32.c",
]

PRODUCT_SOURCES = [
    "platform/mcu/stm32g431/mcu_stm32g431.c",
    "products/vector_mini_g431/motor_presets.c",
    "products/vector_mini_g431/main_stm32g431.c",
]

LOADER_DESC_SOURCE = "shared/targets/vector_mini_st_g431_app_descriptor.c"
STARTUP_ASM = "vendor/stm32g4/cmsis/startup_stm32g431xx.s"

HOT_O2_STEMS = {
    "axis_runtime",
    "drive_foc",
    "math_fast",
    "safety_guard",
    "sensor_fusion",
    "board_mini_g431_v1",
    "mcu_stm32g431",
}


def run_cmd(cmd: list[str], cwd: pathlib.Path = ROOT) -> str:
    """执行子进程命令并在失败时抛出包含 stdout/stderr 的异常。"""
    proc = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"Command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return proc.stdout + proc.stderr


def compile_c(
    src: pathlib.Path,
    obj: pathlib.Path,
    inc_flags: list[str],
    defines: list[str],
    strict_warnings: bool,
    force_include: str | None = None,
    opt_flag: str = "-Oz",
    use_lto: bool = False,
) -> None:
    """使用 ARMClang (Cortex-M4F hard-float + MicroLIB) 编译单个 C 文件。"""
    cmd = [
        str(ARMCLANG),
        "--target=arm-arm-none-eabi",
        "-mcpu=cortex-m4",
        "-mfpu=fpv4-sp-d16",
        "-mfloat-abi=hard",
        "-std=c11",
        opt_flag,
        "-fno-math-errno",
        "-fno-trapping-math",
        "-ffunction-sections",
        "-fdata-sections",
        "-D__MICROLIB",
        *defines,
    ]
    if use_lto:
        cmd.append("-flto")
    if strict_warnings:
        cmd.extend(["-Wall", "-Wextra", "-Werror"])
    else:
        cmd.extend(["-Wno-everything"])
    if force_include is not None:
        cmd.extend(["-include", force_include])
    cmd.extend([*inc_flags, "-c", str(src), "-o", str(obj)])
    run_cmd(cmd)


def assemble_startup(asm_src: pathlib.Path, obj: pathlib.Path) -> None:
    """使用 armasm 汇编 STM32G431 启动向量文件。"""
    cmd = [
        str(ARMASM),
        "--cpu=Cortex-M4.fp.sp",
        "--pd",
        "__MICROLIB SETA 1",
        f"-I{asm_src.parent}",
        str(asm_src),
        "-o",
        str(obj),
    ]
    run_cmd(cmd)


def parse_map_metrics(map_text: str, bin_path: pathlib.Path) -> dict[str, Any]:
    """从 armlink .map 解析 ROM/RW/ZI、总 SRAM 占用与静态最大栈深。"""
    metrics: dict[str, Any] = {
        "bin_bytes": bin_path.stat().st_size,
        "bin_sha256": hashlib.sha256(bin_path.read_bytes()).hexdigest(),
    }
    m_ro = re.search(r"Total RO\s+Size \(Code \+ RO Data\)\s+(\d+)", map_text)
    m_rw = re.search(r"Total RW\s+Size \(RW Data \+ ZI Data\)\s+(\d+)", map_text)
    m_rom = re.search(r"Total ROM Size \(Code \+ RO Data \+ RW Data\)\s+(\d+)", map_text)
    if m_ro:
        metrics["total_ro_bytes"] = int(m_ro.group(1))
    if m_rw:
        metrics["total_rw_bytes"] = int(m_rw.group(1))
    if m_rom:
        metrics["total_rom_bytes"] = int(m_rom.group(1))

    m_ccm = re.search(
        r"Execution Region ER_CCM\s+\((?:Exec )?Base:\s*0x[0-9a-fA-F]+,\s*Size:\s*(0x[0-9a-fA-F]+)",
        map_text,
    )
    if m_ccm:
        metrics["er_ccm_bytes"] = int(m_ccm.group(1), 16)

    m_zi = re.search(
        r"Execution Region ZI_IRAM1\s+\((?:Exec )?Base:\s*(0x[0-9a-fA-F]+),\s*Size:\s*(0x[0-9a-fA-F]+)",
        map_text,
    )
    if m_zi:
        zi_limit = int(m_zi.group(1), 16) + int(m_zi.group(2), 16)
        metrics["total_sram_used_bytes"] = zi_limit - 0x20000000

    m_stack = re.search(r"Maximum Stack Usage\s*=\s*(\d+)\s*bytes", map_text)
    if m_stack:
        metrics["max_stack_bytes"] = int(m_stack.group(1))
    return metrics


def build_target(
    target_name: str,
    scatter_file: pathlib.Path,
    objs: list[pathlib.Path],
    out_dir: pathlib.Path,
) -> dict[str, Any]:
    """链接单个目标并导出 .axf/.bin/.hex/.map/.htm 及完整指标。"""
    out_dir.mkdir(parents=True, exist_ok=True)
    axf = out_dir / f"{target_name}.axf"
    bin_file = out_dir / f"{target_name}.bin"
    hex_file = out_dir / f"{target_name}.hex"
    map_file = out_dir / f"{target_name}.map"
    htm_file = out_dir / f"{target_name}.htm"

    link_out = run_cmd(
        [
            str(ARMLINK),
            "--cpu=Cortex-M4.fp.sp",
            "--library_type=microlib",
            "--lto",
            "--strict",
            "--scatter",
            str(scatter_file),
            "--map",
            "--symbols",
            "--callgraph",
            "--callgraph_file",
            str(htm_file),
            "--info=summarysizes,totals,stack,unused",
            "--list",
            str(map_file),
            *[str(o) for o in objs],
            "-o",
            str(axf),
        ]
    )
    run_cmd([str(FROMELF), "--bin", "--output", str(bin_file), str(axf)])
    run_cmd([str(FROMELF), "--i32", "--output", str(hex_file), str(axf)])

    map_text = map_file.read_text(encoding="utf-8", errors="replace")
    metrics = parse_map_metrics(map_text, bin_file)
    if "max_stack_bytes" not in metrics and htm_file.exists():
        htm_text = htm_file.read_text(encoding="utf-8", errors="replace")
        m_htm = re.search(r"Maximum Stack Usage\s*=\s*(\d+)\s*bytes", htm_text)
        if m_htm:
            metrics["max_stack_bytes"] = int(m_htm.group(1))
    metrics["axf"] = str(axf.relative_to(ROOT))
    metrics["bin"] = str(bin_file.relative_to(ROOT))
    metrics["hex"] = str(hex_file.relative_to(ROOT))
    metrics["map"] = str(map_file.relative_to(ROOT))
    metrics["link_summary"] = link_out.strip()
    return metrics


def verify_ota_package(loader_bin: pathlib.Path, pkg_dir: pathlib.Path) -> dict[str, Any]:
    """用官方 package_image 与 UpgradePackage.load 离线验证 G431 LoaderApp 升级包兼容性。"""
    target = load_target("vector_mini_st_g431")
    image, manifest, metadata = package_image.build_package(
        loader_bin.read_bytes(), token=0x20261216, target=target
    )
    pkg_dir.mkdir(parents=True, exist_ok=True)
    (pkg_dir / "image.bin").write_bytes(image)
    (pkg_dir / "manifest.bin").write_bytes(manifest)
    (pkg_dir / "package.json").write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    # 通过官方主机端 UpgradePackage.load 复检全部描述符、向量表、对齐与双 SHA-256
    loaded = UpgradePackage.load(pkg_dir, target_selection="vector_mini_st_g431")
    return {
        "target": target["target"],
        "image_bytes": len(loaded.image),
        "image_crc32": f"0x{loaded.crc32:08X}",
        "version": f"0x{loaded.version:08X}",
        "default_can_bps": list(loaded.default_can_bps),
        "package_dir": str(pkg_dir.relative_to(ROOT)),
    }


def build_all(out_root: pathlib.Path | None = None) -> dict[str, Any]:
    """执行 STM32G431 双目标构建与官方 Loader OTA 离线打包校验。"""
    for tool in (ARMCLANG, ARMASM, ARMLINK, FROMELF):
        if not tool.exists():
            raise FileNotFoundError(f"Missing Keil AC6 tool: {tool}")

    root_out = out_root or (ROOT / "outputs/v5_g431")
    gen_dir = root_out / "gen"
    obj_dir = root_out / "obj"
    build_dir = root_out / "build"
    pkg_dir = root_out / "ota_pkg"
    obj_dir.mkdir(parents=True, exist_ok=True)

    info = gen_product.generate(ROOT / "products/vector_mini_g431/product.yaml", gen_dir)
    inc_flags = [
        f"-I{gen_dir}",
        *[f"-I{ROOT / d}" for d in PLATFORM_INCLUDE_DIRS],
        *[f"-I{ROOT / d}" for d in SDK_INCLUDE_DIRS],
    ]
    common_defs = ["-DSTM32G431xx", "-DHSE_VALUE=8000000UL"]

    common_objs: list[pathlib.Path] = []
    # 1. 启动汇编
    startup_obj = obj_dir / "startup_stm32g431xx.o"
    assemble_startup(ROOT / STARTUP_ASM, startup_obj)
    common_objs.append(startup_obj)

    # 2. 5D 通用平台 + STM32G431 纯寄存器 MCU 驱动 + 产品入口与预设（严格 -Wall -Wextra -Werror）
    strict_sources = [*info["sources"], *PRODUCT_SOURCES]
    for rel in strict_sources:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        is_hot = src.stem in HOT_O2_STEMS
        compile_c(
            src,
            obj,
            inc_flags,
            common_defs,
            strict_warnings=True,
            force_include="generated_product_config.h",
            opt_flag="-Os" if is_hot else "-Oz",
            use_lto=is_hot,
        )
        common_objs.append(obj)

    # 3. Bootloader 共享身份、邮箱与 CRC32
    for rel in SHARED_SOURCES:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        compile_c(src, obj, inc_flags, common_defs, strict_warnings=True)
        common_objs.append(obj)

    # 4. CMSIS 系统时钟初始化（仅 1 个厂商文件，0 个 HAL 驱动源码）
    for rel in SDK_SOURCES:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        compile_c(src, obj, inc_flags, common_defs, strict_warnings=False)
        common_objs.append(obj)

    # 5. 构建 Standalone 整包（0x08000000）
    standalone = build_target(
        "ESC-V5-STM32G431-Standalone",
        ROOT / "products/vector_mini_g431/stm32g431_v5_standalone.sct",
        common_objs,
        build_dir,
    )

    # 6. 编译 LoaderApp 描述符并构建 LoaderApp OTA 整包（0x08004000）
    desc_obj = obj_dir / "vector_mini_st_g431_app_descriptor.o"
    compile_c(
        ROOT / LOADER_DESC_SOURCE,
        desc_obj,
        inc_flags,
        [
            *common_defs,
            "-DYG_APP_LOADER_IMAGE=1",
            "-DYG_APP_IMAGE_VERSION=TARGET_APP_VERSION",
            "-DYG_APP_IMAGE_ROLE=1U",
        ],
        strict_warnings=True,
    )
    loader_app = build_target(
        "ESC-V5-STM32G431-LoaderApp",
        ROOT / "products/vector_mini_g431/stm32g431_v5_loader_app.sct",
        [*common_objs, desc_obj],
        build_dir,
    )

    # 7. 官方 Loader OTA 离线打包与 UpgradePackage.load 严格复检
    ota_verify = verify_ota_package(ROOT / loader_app["bin"], pkg_dir)

    report = {
        "product": info["manifest"]["name"],
        "strict_c_sources": len(strict_sources),
        "sdk_c_sources": len(SDK_SOURCES),
        "param_count": info["param_count"],
        "targets": {
            "standalone": standalone,
            "loader_app": loader_app,
        },
        "ota_package_verify": ota_verify,
    }
    (root_out / "build_summary.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return report


def main() -> None:
    """命令行构建入口。"""
    report = build_all()
    for name, m in report["targets"].items():
        print(
            f"[{name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ROM={m.get('total_rom_bytes', 0):5d} B | "
            f"ER_CCM={m.get('er_ccm_bytes', 0):4d} B | "
            f"SRAM_TOT={m.get('total_sram_used_bytes', 0):5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B"
        )
        print(f"             SHA256={m['bin_sha256'][:16]}... -> {m['bin']}")
    ota = report["ota_package_verify"]
    print(
        f"[OTA Verify] target={ota['target']} | size={ota['image_bytes']} B | "
        f"CRC32={ota['image_crc32']} | ver={ota['version']} | CAN={ota['default_can_bps']}"
    )


if __name__ == "__main__":
    main()
