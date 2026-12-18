"""AT32F456 5D 通用电机驱动平台全量交叉编译与链接构建脚本（Keil AC6 armclang/armasm/armlink/fromelf）。
同时构建并度量两款可直接烧录的实机固件：
  1. ESC-V5-AT32F456-Standalone (.axf / .hex / .bin / .map)  @ 0x08000000
  2. ESC-V5-AT32F456-LoaderApp  (.axf / .hex / .bin / .map)  @ 0x08004000 (带 +0x200 OTA 镜像描述符)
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
    "platform/mcu/at32f456",
    "platform/boards",
    "platform/sensors",
    "platform/motors",
    "platform/load",
    "platform/kernel",
    "platform/runtime",
    "platform/commissioning",
    "platform/protocol",
    "compat/yg_legacy",
    "products/yg_robot_v1_at32",
]

SDK_INCLUDE_DIRS = [
    "vendor/at32f45x/drivers/inc",
    "vendor/at32f45x/cmsis/core",
    "vendor/at32f45x/cmsis/device",
    "shared/targets/yg_esc_v1_at32f456",
    "shared/targets",
    "shared/protocol",
    "shared/boot",
    "shared/image",
    "shared/checksum",
]

SDK_SOURCES = [
    "vendor/at32f45x/cmsis/device/system_at32f45x.c",
    "vendor/at32f45x/drivers/src/at32f45x_crm.c",
    "vendor/at32f45x/drivers/src/at32f45x_gpio.c",
    "vendor/at32f45x/drivers/src/at32f45x_tmr.c",
    "vendor/at32f45x/drivers/src/at32f45x_flash.c",
    "vendor/at32f45x/drivers/src/at32f45x_pwc.c",
    "vendor/at32f45x/drivers/src/at32f45x_misc.c",
    "vendor/at32f45x/drivers/src/at32f45x_adc.c",
    "vendor/at32f45x/drivers/src/at32f45x_dma.c",
    "vendor/at32f45x/drivers/src/at32f45x_can.c",
    "vendor/at32f45x/drivers/src/at32f45x_spi.c",
]

SHARED_SOURCES = [
    "shared/boot/device_identity.c",
    "shared/boot/image_mailbox.c",
    "shared/checksum/crc32.c",
]

PRODUCT_SOURCES = [
    "platform/mcu/at32f456/mcu_at32f456.c",
    "products/yg_robot_v1_at32/joint_presets.c",
    "products/yg_robot_v1_at32/main_at32f456.c",
]

LOADER_DESC_SOURCE = "shared/targets/yg_esc_v1_at32f456_app_descriptor.c"
STARTUP_ASM = "vendor/at32f45x/cmsis/startup_at32f456_ram48.s"


def run_cmd(cmd: list[str], cwd: pathlib.Path = ROOT) -> str:
    proc = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"Command failed ({proc.returncode}): {' '.join(cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return proc.stdout + proc.stderr


HOT_O2_STEMS: set[str] = {
    "axis_runtime",
    "drive_foc",
    "sensor_fusion",
    "safety_guard",
    "board_yg_esc_v1",
    "math_fast",
    "mcu_at32f456",
}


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

    m_fast = re.search(
        r"Execution Region ER_FAST\s+\((?:Exec )?Base:\s*0x[0-9a-fA-F]+,\s*Size:\s*(0x[0-9a-fA-F]+)",
        map_text,
    )
    if m_fast:
        metrics["er_fast_bytes"] = int(m_fast.group(1), 16)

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
    # 补充解析 callgraph htm 中的最大静态栈深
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
    """用官方 package_image 与 UpgradePackage.load 离线验证 AT32F456 LoaderApp 升级包兼容性。"""
    target = load_target("yg_esc_v1_at32f456")
    image, manifest, metadata = package_image.build_package(
        loader_bin.read_bytes(), token=0x20261216, target=target
    )
    pkg_dir.mkdir(parents=True, exist_ok=True)
    (pkg_dir / "image.bin").write_bytes(image)
    (pkg_dir / "manifest.bin").write_bytes(manifest)
    (pkg_dir / "package.json").write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    loaded = UpgradePackage.load(pkg_dir, target_selection="yg_esc_v1_at32f456")
    return {
        "target": target["target"],
        "image_bytes": len(loaded.image),
        "image_crc32": f"0x{loaded.crc32:08X}",
        "version": f"0x{loaded.version:08X}",
        "default_can_bps": list(loaded.default_can_bps),
        "package_dir": str(pkg_dir.relative_to(ROOT)),
    }


def build_all(out_root: pathlib.Path | None = None) -> dict[str, Any]:
    for tool in (ARMCLANG, ARMASM, ARMLINK, FROMELF):
        if not tool.exists():
            raise FileNotFoundError(f"Missing Keil AC6 tool: {tool}")

    root_out = out_root or (ROOT / "outputs/v5_at32")
    gen_dir = root_out / "gen"
    obj_dir = root_out / "obj"
    build_dir = root_out / "build"
    pkg_dir = root_out / "ota_pkg"
    obj_dir.mkdir(parents=True, exist_ok=True)

    info = gen_product.generate(ROOT / "products/yg_robot_v1_at32/product.yaml", gen_dir)
    inc_flags = [
        f"-I{gen_dir}",
        *[f"-I{ROOT / d}" for d in PLATFORM_INCLUDE_DIRS],
        *[f"-I{ROOT / d}" for d in SDK_INCLUDE_DIRS],
    ]
    common_defs = ["-DAT32F456CCU7", "-DUSE_STDPERIPH_DRIVER"]

    common_objs: list[pathlib.Path] = []
    # 1. 启动汇编
    startup_obj = obj_dir / "startup_at32f456_ram48.o"
    assemble_startup(ROOT / STARTUP_ASM, startup_obj)
    common_objs.append(startup_obj)

    # 2. 5D 通用平台 + AT32F456 MCU 驱动 + 产品入口与 6 关节预设（严格 -Wall -Wextra -Werror）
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
            opt_flag="-O2" if is_hot else "-Oz",
            use_lto=is_hot,
        )
        common_objs.append(obj)

    # 3. Bootloader 共享校验与邮箱
    for rel in SHARED_SOURCES:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        compile_c(src, obj, inc_flags, common_defs, strict_warnings=True)
        common_objs.append(obj)

    # 4. AT32F45x 厂商外设库（仅所需 11 个文件）
    for rel in SDK_SOURCES:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        compile_c(src, obj, inc_flags, common_defs, strict_warnings=False)
        common_objs.append(obj)

    # 5. 构建 Standalone 整包（0x08000000）
    standalone = build_target(
        "ESC-V5-AT32F456-Standalone",
        ROOT / "products/yg_robot_v1_at32/at32f456_v5_standalone.sct",
        common_objs,
        build_dir,
    )

    # 6. 编译 LoaderApp 描述符并构建 LoaderApp OTA 整包（0x08004000）
    desc_obj = obj_dir / "yg_esc_v1_at32f456_app_descriptor.o"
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
        "ESC-V5-AT32F456-LoaderApp",
        ROOT / "products/yg_robot_v1_at32/at32f456_v5_loader_app.sct",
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
    report = build_all()
    for name, m in report["targets"].items():
        print(
            f"[{name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ROM={m.get('total_rom_bytes', 0):5d} B | "
            f"RW+ZI={m.get('total_rw_bytes', 0):5d} B | "
            f"ER_FAST={m.get('er_fast_bytes', 0):5d} B | "
            f"SRAM_TOT={m.get('total_sram_used_bytes', 0):5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B"
        )
        print(f"             SHA256={m['bin_sha256'][:16]}... -> {m['bin']}")


if __name__ == "__main__":
    main()
