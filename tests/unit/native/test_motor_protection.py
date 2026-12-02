"""验证 AT32 五项保护、启动零偏和电压控制的离线边界。"""

import argparse
import subprocess
from pathlib import Path

from run_position_servo_tests import NATIVE_INCLUDE_FLAGS, ROOT


def main() -> None:
    """编译并执行真实保护、采样和 FOC 的离线测试。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    executable = output / "motor_protection.exe"
    compiler = [str(args.cc)] + (["cc"] if args.cc.stem.lower() == "zig" else [])
    sources = [
        "tests/unit/native/motor_protection_test.c",
        "tests/unit/bsp_preemption_stubs.c",
        "firmware/motor/protection/motor_fault.c",
        "firmware/motor/sensing/motor_voltage.c",
        "firmware/motor/sensing/motor_current.c",
        "firmware/motor/control/foc.c",
        "firmware/motor/control/pi_controller.c",
        "firmware/motor/math/control_math.c",
    ]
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
            "-DBSP_BOARD=2",
            *[str(ROOT / source) for source in sources],
            "-lm",
            "-o",
            str(executable),
        ]
    )
    logs = []
    for invocation in (command, [str(executable)]):
        result = subprocess.run(invocation, capture_output=True, text=True, check=False)
        logs.append(result.stdout + result.stderr)
        (output / "test.log").write_text("\n".join(logs), encoding="utf-8")
        print(logs[-1], end="")
        result.check_returncode()


if __name__ == "__main__":
    main()
