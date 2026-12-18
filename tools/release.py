"""5D 通用电机驱动平台离线发布与资源增量审计流水线（零硬件接触）。

职责：
1. 强制检查干净 Git 工作树（除非显式传入 --allow-dirty 演练）；
2. 运行 tools/verify.py（或复用刚生成的 --summary），确保 9/9 离线门禁通过；
3. 核验 AT32F456 / STM32G431 产物与官方 OTA 升级包哈希，防止元数据与真实镜像漂移；
4. 若提供 --baseline（历史 verify_summary.json 或 release_manifest.json），输出 ROM/高速RAM/SRAM/栈深增量；
5. 生成结构化发布清单 outputs/release/release_manifest.json。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import subprocess
import sys
from datetime import datetime, timezone
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parents[1]


def _run_git(args: list[str], cwd: pathlib.Path = ROOT) -> str:
    proc = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} failed: {proc.stderr.strip()}")
    return proc.stdout.strip()


def _sha256_file(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _extract_metrics_map(doc: dict[str, Any]) -> dict[str, dict[str, int]]:
    """兼容 verify_summary.json 与 release_manifest.json，提取各 MCU 各目标核心数值指标。"""
    out: dict[str, dict[str, int]] = {}
    if "targets" in doc and isinstance(doc["targets"], dict):
        for key, item in doc["targets"].items():
            if isinstance(item, dict) and "bin_bytes" in item:
                out[key] = {
                    "bin_bytes": int(item["bin_bytes"]),
                    "fast_ram_bytes": int(item.get("fast_ram_bytes", 0)),
                    "total_sram_used_bytes": int(item.get("total_sram_used_bytes", 0)),
                    "max_stack_bytes": int(item.get("max_stack_bytes", 0)),
                }
        return out

    for mcu, fast_key in (("at32f456", "er_fast_bytes"), ("stm32g431", "er_ccm_bytes")):
        section = doc.get(mcu)
        if not isinstance(section, dict):
            continue
        for tname, tdata in section.get("targets", {}).items():
            if not isinstance(tdata, dict) or "bin_bytes" not in tdata:
                continue
            out[f"{mcu}:{tname}"] = {
                "bin_bytes": int(tdata["bin_bytes"]),
                "fast_ram_bytes": int(tdata.get(fast_key, 0)),
                "total_sram_used_bytes": int(tdata.get("total_sram_used_bytes", 0)),
                "max_stack_bytes": int(tdata.get("max_stack_bytes", 0)),
            }
    return out


def compute_deltas(
    current_doc: dict[str, Any], baseline_doc: dict[str, Any]
) -> dict[str, dict[str, int]]:
    """计算当前产物相对基线在 ROM、高速 RAM、总 SRAM 与静态最大栈深上的字节增量。"""
    cur = _extract_metrics_map(current_doc)
    base = _extract_metrics_map(baseline_doc)
    deltas: dict[str, dict[str, int]] = {}
    for key, c_vals in sorted(cur.items()):
        if key not in base:
            continue
        b_vals = base[key]
        deltas[key] = {metric: c_vals[metric] - b_vals[metric] for metric in c_vals}
    return deltas


def build_release_manifest(
    summary: dict[str, Any],
    *,
    root: pathlib.Path = ROOT,
    git_sha: str,
    git_branch: str,
    git_dirty: bool,
    baseline_doc: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """根据 verify_summary 实算双芯片二进制与 OTA 包哈希并组装发布清单。"""
    if summary.get("status") != "PASS":
        raise ValueError(f"Refusing release from non-PASS summary: {summary.get('status')}")

    targets_out: dict[str, dict[str, Any]] = {}
    ota_out: dict[str, dict[str, Any]] = {}
    versions: set[str] = set()

    for mcu, fast_key in (("at32f456", "er_fast_bytes"), ("stm32g431", "er_ccm_bytes")):
        section = summary.get(mcu)
        if not isinstance(section, dict):
            continue
        for tname, tdata in section.get("targets", {}).items():
            bin_rel = str(tdata["bin"])
            bin_path = root / bin_rel
            if not bin_path.is_file():
                raise FileNotFoundError(f"Missing built firmware binary: {bin_rel}")
            actual_sha = _sha256_file(bin_path)
            if tdata.get("bin_sha256") and actual_sha != tdata["bin_sha256"]:
                raise ValueError(
                    f"SHA-256 mismatch for {bin_rel}: summary={tdata['bin_sha256']} actual={actual_sha}"
                )
            targets_out[f"{mcu}:{tname}"] = {
                "mcu": mcu,
                "target": tname,
                "bin": bin_rel,
                "bin_bytes": bin_path.stat().st_size,
                "bin_sha256": actual_sha,
                "fast_ram_key": fast_key,
                "fast_ram_bytes": int(tdata.get(fast_key, 0)),
                "total_sram_used_bytes": int(tdata.get("total_sram_used_bytes", 0)),
                "max_stack_bytes": int(tdata.get("max_stack_bytes", 0)),
            }

        ota = section.get("ota_package_verify")
        if isinstance(ota, dict):
            pkg_dir = root / str(ota["package_dir"])
            img_path = pkg_dir / "image.bin"
            man_path = pkg_dir / "manifest.bin"
            if not img_path.is_file() or not man_path.is_file():
                raise FileNotFoundError(f"Incomplete OTA package directory: {pkg_dir}")
            versions.add(str(ota["version"]))
            ota_out[mcu] = {
                "target": ota["target"],
                "version": ota["version"],
                "image_bytes": img_path.stat().st_size,
                "image_crc32": ota["image_crc32"],
                "image_sha256": _sha256_file(img_path),
                "manifest_sha256": _sha256_file(man_path),
                "default_can_bps": list(ota.get("default_can_bps", [])),
                "package_dir": ota["package_dir"],
            }

    manifest: dict[str, Any] = {
        "schema_version": 1,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "git_sha": git_sha,
        "git_branch": git_branch,
        "git_dirty": git_dirty,
        "hardware_contacted": False,
        "gates_passed": int(summary.get("gates_passed", 0)),
        "app_versions": sorted(versions),
        "targets": targets_out,
        "ota_packages": ota_out,
    }
    if baseline_doc is not None:
        manifest["deltas_vs_baseline"] = compute_deltas(manifest, baseline_doc)
    return manifest


def _format_delta(val: int) -> str:
    return f"{val:+d} B"


def print_release_summary(manifest: dict[str, Any]) -> None:
    """向终端打印简洁的发布清单与增量审计摘要。"""
    print(
        f"=== 5D Release Manifest ({manifest['git_branch']} @ {manifest['git_sha']}, "
        f"dirty={manifest['git_dirty']}, versions={manifest['app_versions']}) ==="
    )
    deltas = manifest.get("deltas_vs_baseline", {})
    for key, t in manifest["targets"].items():
        d_str = ""
        if key in deltas:
            d = deltas[key]
            d_str = (
                f" | delta: bin={_format_delta(d['bin_bytes'])}, "
                f"fast={_format_delta(d['fast_ram_bytes'])}, "
                f"sram={_format_delta(d['total_sram_used_bytes'])}, "
                f"stack={_format_delta(d['max_stack_bytes'])}"
            )
        print(
            f"  [{key:22s}] bin={t['bin_bytes']:5d} B | "
            f"{t['fast_ram_key']}={t['fast_ram_bytes']:5d} B | "
            f"SRAM={t['total_sram_used_bytes']:5d} B | "
            f"Stack={t['max_stack_bytes']:4d} B | "
            f"SHA256={t['bin_sha256'][:12]}{d_str}"
        )
    for mcu, ota in manifest["ota_packages"].items():
        print(
            f"  [OTA {mcu:18s}] target={ota['target']} | ver={ota['version']} | "
            f"size={ota['image_bytes']} B | CRC32={ota['image_crc32']} | "
            f"SHA256={ota['image_sha256'][:12]}"
        )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="5D 通用电机驱动平台离线发布与资源增量审计工具")
    parser.add_argument(
        "--skip-verify",
        action="store_true",
        help="跳过重新执行 tools/verify.py，直接消费已有 --summary",
    )
    parser.add_argument(
        "--summary",
        type=pathlib.Path,
        default=ROOT / "outputs/verify_summary.json",
        help="verify_summary.json 路径",
    )
    parser.add_argument(
        "--baseline",
        type=pathlib.Path,
        default=None,
        help="用于计算体积/SRAM/栈深增量的历史 verify_summary.json 或 release_manifest.json",
    )
    parser.add_argument(
        "--out",
        type=pathlib.Path,
        default=ROOT / "outputs/release/release_manifest.json",
        help="输出发布清单 JSON 路径",
    )
    parser.add_argument(
        "--allow-dirty",
        action="store_true",
        help="允许在未提交更改的脏工作树上执行演练（正式发布禁用）",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    dirty = bool(_run_git(["status", "--porcelain"]))
    if dirty and not args.allow_dirty:
        print(
            "ERROR: Working tree has uncommitted changes. Commit first or pass --allow-dirty.",
            file=sys.stderr,
        )
        return 2

    if not args.skip_verify:
        proc = subprocess.run([sys.executable, str(ROOT / "tools/verify.py")], cwd=ROOT)
        if proc.returncode != 0:
            return proc.returncode

    if not args.summary.is_file():
        print(f"ERROR: Verification summary not found: {args.summary}", file=sys.stderr)
        return 2

    summary = json.loads(args.summary.read_text(encoding="utf-8"))
    if summary.get("git_dirty") and not args.allow_dirty:
        print("ERROR: verify_summary.json was generated on a dirty tree.", file=sys.stderr)
        return 2

    baseline_doc = None
    if args.baseline is not None:
        if not args.baseline.is_file():
            print(f"ERROR: Baseline file not found: {args.baseline}", file=sys.stderr)
            return 2
        baseline_doc = json.loads(args.baseline.read_text(encoding="utf-8"))

    manifest = build_release_manifest(
        summary,
        root=ROOT,
        git_sha=_run_git(["rev-parse", "--short", "HEAD"]),
        git_branch=_run_git(["rev-parse", "--abbrev-ref", "HEAD"]),
        git_dirty=dirty,
        baseline_doc=baseline_doc,
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print_release_summary(manifest)
    print(f"Manifest: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
