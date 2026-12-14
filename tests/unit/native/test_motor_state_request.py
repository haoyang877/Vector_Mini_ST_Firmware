"""验证精简统一协议（v2 Lean）的参数目录映射、命令路由、三类标定与统一故障/告警编码；不访问硬件。"""

import argparse
import json
import re
import subprocess
from pathlib import Path

from run_position_servo_tests import NATIVE_INCLUDE_FLAGS, ROOT


def check_parameter_catalog() -> None:
    """核对共享参数目录与生产精简表的类型、倍率、读写权限及上限，防止偏移。"""
    catalog = json.loads(
        (ROOT / "shared/protocol/parameter_catalog_v1.json").read_text(encoding="utf-8")
    )
    rows = {entry["id"]: entry for entry in catalog["parameters"]}
    source = (ROOT / "firmware/parameters/parameter_values.c").read_text(encoding="utf-8")
    fields = source.split("static const ScalarField s_fields[] = {", 1)[1].split("};", 1)[0]
    field_ids = set()
    pattern = r"(RO|RW)_F\(\s*(0x[0-9A-Fa-f]+|[0-9]+)U,\s*[^,]+,\s*([0-9]+)U,"
    for kind, number, scale in re.findall(pattern, fields):
        parameter_id = int(number, 0)
        field_ids.add(parameter_id)
        row = rows[parameter_id]
        writable = (row["access"] & 2) != 0
        if (row["value_type"], row["scale"], writable) != (1, int(scale), kind == "RW"):
            raise RuntimeError(f"共享参数目录与生产映射不一致：{parameter_id}")
    read_cases = source.split("ParameterValue_Read(", 1)[1].split("static float speed_ceiling", 1)[
        0
    ]
    special_ids = {
        int(value, 0) for value in re.findall(r"case (0x[0-9A-Fa-f]+|[0-9]+)U:", read_cases)
    }
    if "CAN_BITRATE_PARAMETER_ID" in read_cases:
        special_ids.add(0x71)
    # ID 0 (revision) 与 0x70 (coordinate_crc) 随 v2 Lean 退役，其余参数 1:1 对齐。
    retired_ids = {0, 0x70}
    if (set(rows) - retired_ids) != (field_ids | special_ids):
        raise RuntimeError(
            f"共享参数目录与生产ID集合不一致：缺 {(set(rows) - retired_ids) - (field_ids | special_ids)}，"
            f"多 {(field_ids | special_ids) - (set(rows) - retired_ids)}"
        )
    header = (ROOT / "firmware/parameters/parameter_values.h").read_text(encoding="utf-8")
    for macro, ids in (
        ("PARAMETER_PI_KP_MAX", (11, 13, 16)),
        ("PARAMETER_CURRENT_KI_MAX", (12, 14)),
        ("PARAMETER_SPEED_KI_MAX", (17,)),
    ):
        limit = float(re.search(rf"#define {macro} ([0-9.]+)f", header)[1])
        if any(rows[parameter_id]["maximum"] != limit for parameter_id in ids):
            raise RuntimeError(f"共享目录范围与生产上限不一致：{macro}")


def main() -> None:
    """双板编译真实精简协议适配器与状态编码，校验命令分发、三类标定及 18 个故障码。"""
    check_parameter_catalog()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", required=True)
    parser.add_argument("--out", type=Path, default=ROOT / "outputs/core_parameter_tests")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    compiler = [args.cc] + (["cc"] if Path(args.cc).stem.lower() == "zig" else [])
    for board in (1, 2):
        executable = args.out / f"core_protocol_{board}.exe"
        command = (
            compiler
            + NATIVE_INCLUDE_FLAGS
            + [
                "-std=c99",
                "-O1",
                "-UNDEBUG",
                "-Wall",
                "-Wextra",
                "-Werror",
                f"-DBSP_BOARD={board}",
                str(ROOT / "tests/unit/native/core_protocol_test.c"),
                str(ROOT / "firmware/app/protocol/app_protocol.c"),
                str(ROOT / "firmware/motor/math/control_math.c"),
                str(ROOT / "shared/protocol/yg_protocol_crc.c"),
                str(ROOT / "shared/protocol/yg_protocol_frame_codec.c"),
                str(ROOT / "shared/protocol/yg_protocol_can_id.c"),
                str(ROOT / "tests/unit/yg_protocol_bsp_stubs.c"),
                str(ROOT / "tests/unit/bsp_preemption_stubs.c"),
            ]
        )
        if board == 2:
            command.append(str(ROOT / "firmware/motor/protection/motor_fault.c"))
        command += ["-lm", "-o", str(executable)]
        logs = []
        for invocation in (command, [str(executable)]):
            result = subprocess.run(invocation, capture_output=True, text=True, check=False)
            logs.append(result.stdout + result.stderr)
            (args.out / f"core_protocol_{board}.log").write_text("\n".join(logs), encoding="utf-8")
            print(logs[-1], end="")
            result.check_returncode()


if __name__ == "__main__":
    main()
