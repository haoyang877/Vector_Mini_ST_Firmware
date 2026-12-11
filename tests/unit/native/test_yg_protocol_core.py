"""验证 yg_protocol 核心接口之间的纯 C 调用关系；不访问硬件。"""

import argparse
import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))

from harness.common import zig_path
from project_paths import NATIVE_INCLUDE_FLAGS, ROOT


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default=None)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    compiler = Path(args.cc) if args.cc else zig_path()
    if compiler is None:
        parser.error("未找到 Zig 或 C 编译器，请通过 --cc 指定")
    output_dir = (args.out or ROOT / "outputs/tests/yg_protocol_core").resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    executable = output_dir / (
        "yg_protocol_core.exe" if __import__("os").name == "nt" else "yg_protocol_core"
    )
    command = [str(compiler)]
    if compiler.stem.lower() == "zig":
        command.append("cc")
    command.extend(
        NATIVE_INCLUDE_FLAGS
        + [str(ROOT / "tests/unit/bsp_preemption_stubs.c")]
        + [
            "-std=c99",
            "-UNDEBUG",
            "-Wall",
            "-Wextra",
            "-Werror",
            str(ROOT / "tests/unit/yg_protocol_core_test.c"),
            str(ROOT / "shared/protocol/yg_protocol_crc.c"),
            str(ROOT / "tests/unit/yg_protocol_bsp_stubs.c"),
            str(ROOT / "shared/protocol/yg_protocol_frame_codec.c"),
            str(ROOT / "shared/protocol/yg_protocol_can_id.c"),
            str(ROOT / "shared/protocol/yg_protocol_fragment.c"),
            "-o",
            str(executable),
        ]
    )
    subprocess.run(command, check=True)
    result = subprocess.run([str(executable)], check=True, capture_output=True, text=True)
    print(result.stdout, end="")
    vectors = json.loads(
        (ROOT / "tests/fixtures/protocol/controller_services_v1.json").read_text(encoding="utf-8")
    )
    for name in (
        "parameter_read_revision1_saved1_value1000",
        "save_success_revision1",
        "output_v1_empty",
    ):
        if f"VECTOR {name} {vectors[name]}" not in result.stdout.splitlines():
            raise RuntimeError(f"驱动服务黄金字节不匹配：{name}")
    for fixture in ("cyclic_position_v1.json", "cyclic_mit_v1.json", "cyclic_mit_terminal_v1.json"):
        cyclic = json.loads(
            (ROOT / "tests/fixtures/protocol" / fixture).read_text(encoding="utf-8")
        )
        for name, frame in cyclic["frames"].items():
            if f"CYCLIC {name} {frame}" not in result.stdout.splitlines():
                raise RuntimeError(f"周期控制完整 CAN FD 数据不匹配：{name}")


if __name__ == "__main__":
    main()
