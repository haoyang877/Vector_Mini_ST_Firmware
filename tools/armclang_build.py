"""ARMClang (Keil AC6) 多目标固件构建公共引擎。

提供 AT32F456 与 STM32G431 共用的工具链发现、C/汇编编译、armlink 链接、
.map/.htm 资源解析及官方 Loader OTA 离线打包校验逻辑，消除构建脚本重复维护。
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
from dataclasses import dataclass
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


def find_armclang_bin() -> pathlib.Path:
    """按环境变量 -> PATH -> 默认 Keil 目录定位 ARMClang 二进制目录。"""
    env_dir = os.environ.get("KEIL_ARMCLANG_BIN")
    if env_dir:
        return pathlib.Path(env_dir)
    found = shutil.which("armclang")
    if found:
        return pathlib.Path(found).parent
    sys_drive = os.environ.get("SystemDrive", "C:")
    return pathlib.Path(f"{sys_drive}/Keil_v5/ARM/ARMCLANG/bin")


ARM_BIN = find_armclang_bin()
ARMCLANG = ARM_BIN / "armclang.exe"
ARMASM = ARM_BIN / "armasm.exe"
ARMLINK = ARM_BIN / "armlink.exe"
FROMELF = ARM_BIN / "fromelf.exe"


@dataclass(frozen=True)
class ArmTargetConfig:
    """单个 MCU 产品的声明式 ARMClang 双目标（Standalone + LoaderApp）构建配置。"""

    product_yaml: str
    default_out_rel: str
    ota_target_id: str
    standalone_name: str
    standalone_sct: str
    loader_name: str
    loader_sct: str
    platform_include_dirs: tuple[str, ...]
    sdk_include_dirs: tuple[str, ...]
    sdk_sources: tuple[str, ...]
    shared_sources: tuple[str, ...]
    product_sources: tuple[str, ...]
    loader_desc_source: str
    startup_asm: str
    common_defs: tuple[str, ...]
    hot_stems: frozenset[str]
    hot_opt_flag: str
    fast_region_name: str
    fast_region_metric_key: str
    lto_cold_modules: bool = False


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
        cmd.extend(["-Wall", "-Wextra", "-Wdouble-promotion", "-Wshadow", "-Wundef", "-Werror"])
    else:
        cmd.extend(["-Wno-everything"])
    if force_include is not None:
        cmd.extend(["-include", force_include])
    cmd.extend([*inc_flags, "-c", str(src), "-o", str(obj)])
    run_cmd(cmd)


def assemble_startup(asm_src: pathlib.Path, obj: pathlib.Path) -> None:
    """使用 armasm 汇编 Cortex-M4 启动向量文件。"""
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


def parse_map_metrics(
    map_text: str,
    bin_path: pathlib.Path,
    fast_region_name: str,
    fast_region_metric_key: str,
) -> dict[str, Any]:
    """从 armlink .map 解析 ROM/RW/ZI、高速段（ER_FAST/ER_CCM）、总 SRAM 与静态最大栈深。"""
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
        rf"Execution Region {re.escape(fast_region_name)}\s+"
        r"\((?:Exec )?Base:\s*0x[0-9a-fA-F]+,\s*Size:\s*(0x[0-9a-fA-F]+)",
        map_text,
    )
    if m_fast:
        metrics[fast_region_metric_key] = int(m_fast.group(1), 16)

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
    fast_region_name: str,
    fast_region_metric_key: str,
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
    metrics = parse_map_metrics(map_text, bin_file, fast_region_name, fast_region_metric_key)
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


def verify_ota_package(
    ota_target_id: str, loader_bin: pathlib.Path, pkg_dir: pathlib.Path
) -> dict[str, Any]:
    """用官方 package_image 与 UpgradePackage.load 离线验证 LoaderApp 升级包兼容性。"""
    target = load_target(ota_target_id)
    image, manifest, metadata = package_image.build_package(
        loader_bin.read_bytes(), token=0x20261216, target=target
    )
    pkg_dir.mkdir(parents=True, exist_ok=True)
    (pkg_dir / "image.bin").write_bytes(image)
    (pkg_dir / "manifest.bin").write_bytes(manifest)
    (pkg_dir / "package.json").write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    loaded = UpgradePackage.load(pkg_dir, target_selection=ota_target_id)
    return {
        "target": target["target"],
        "image_bytes": len(loaded.image),
        "image_crc32": f"0x{loaded.crc32:08X}",
        "version": f"0x{loaded.version:08X}",
        "default_can_bps": list(loaded.default_can_bps),
        "package_dir": str(pkg_dir.relative_to(ROOT)),
    }


def build_all(cfg: ArmTargetConfig, out_root: pathlib.Path | None = None) -> dict[str, Any]:
    """执行声明式配置指定的 Standalone + LoaderApp 双目标构建与 OTA 离线校验。"""
    for tool in (ARMCLANG, ARMASM, ARMLINK, FROMELF):
        if not tool.exists():
            raise FileNotFoundError(f"Missing Keil AC6 tool: {tool}")

    root_out = out_root or (ROOT / cfg.default_out_rel)
    gen_dir = root_out / "gen"
    obj_dir = root_out / "obj"
    build_dir = root_out / "build"
    pkg_dir = root_out / "ota_pkg"
    obj_dir.mkdir(parents=True, exist_ok=True)

    info = gen_product.generate(ROOT / cfg.product_yaml, gen_dir)
    inc_flags = [
        f"-I{gen_dir}",
        *[f"-I{ROOT / d}" for d in cfg.platform_include_dirs],
        *[
            (f"-isystem{ROOT / d}" if d.startswith("vendor/") else f"-I{ROOT / d}")
            for d in cfg.sdk_include_dirs
        ],
    ]
    common_defs = list(cfg.common_defs)

    common_objs: list[pathlib.Path] = []
    startup_path = ROOT / cfg.startup_asm
    startup_obj = obj_dir / (startup_path.stem + ".o")
    assemble_startup(startup_path, startup_obj)
    common_objs.append(startup_obj)

    strict_sources = [*info["sources"], *cfg.product_sources]
    for rel in strict_sources:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        is_hot = src.stem in cfg.hot_stems
        compile_c(
            src,
            obj,
            inc_flags,
            common_defs,
            strict_warnings=True,
            force_include="generated_product_config.h",
            opt_flag=cfg.hot_opt_flag if is_hot else "-Oz",
            use_lto=is_hot or cfg.lto_cold_modules,
        )
        common_objs.append(obj)

    for rel in cfg.shared_sources:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        compile_c(src, obj, inc_flags, common_defs, strict_warnings=True)
        common_objs.append(obj)

    for rel in cfg.sdk_sources:
        src = ROOT / rel
        obj = obj_dir / (src.stem + ".o")
        compile_c(src, obj, inc_flags, common_defs, strict_warnings=False)
        common_objs.append(obj)

    standalone = build_target(
        cfg.standalone_name,
        ROOT / cfg.standalone_sct,
        common_objs,
        build_dir,
        cfg.fast_region_name,
        cfg.fast_region_metric_key,
    )

    desc_path = ROOT / cfg.loader_desc_source
    desc_obj = obj_dir / (desc_path.stem + ".o")
    compile_c(
        desc_path,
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
        cfg.loader_name,
        ROOT / cfg.loader_sct,
        [*common_objs, desc_obj],
        build_dir,
        cfg.fast_region_name,
        cfg.fast_region_metric_key,
    )

    ota_verify = verify_ota_package(cfg.ota_target_id, ROOT / loader_app["bin"], pkg_dir)
    report = {
        "product": info["manifest"]["name"],
        "strict_c_sources": len(strict_sources),
        "sdk_c_sources": len(cfg.sdk_sources),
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


def print_build_report(cfg: ArmTargetConfig, report: dict[str, Any]) -> None:
    """按统一格式打印构建产物与 OTA 包校验摘要。"""
    for name, m in report["targets"].items():
        print(
            f"[{name:10s}] .bin={m['bin_bytes']:5d} B | "
            f"ROM={m.get('total_rom_bytes', 0):5d} B | "
            f"{cfg.fast_region_name}={m.get(cfg.fast_region_metric_key, 0):5d} B | "
            f"SRAM_TOT={m.get('total_sram_used_bytes', 0):5d} B | "
            f"MaxStack={m.get('max_stack_bytes', -1):4d} B"
        )
        print(f"             SHA256={m['bin_sha256'][:16]}... -> {m['bin']}")
    ota = report["ota_package_verify"]
    print(
        f"[OTA Verify] target={ota['target']} | size={ota['image_bytes']} B | "
        f"CRC32={ota['image_crc32']} | ver={ota['version']} | CAN={ota['default_can_bps']}"
    )
