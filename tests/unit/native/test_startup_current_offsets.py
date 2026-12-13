"""离线验证真实上电初始化/电流校正生产体；无硬件和持久化入口。"""

import argparse
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
from project_paths import NATIVE_INCLUDE_FLAGS, ROOT
from run_position_servo_tests import function_source


def main() -> None:
    """在两板实际采样配置下执行生产初始化、校正和快环调度。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    axis = (ROOT / "firmware/app/axis/motor_axis.c").read_text(encoding="utf-8")
    sensing = (ROOT / "firmware/motor/sensing/motor_current.c").read_text(encoding="utf-8")
    algorithm = (ROOT / "firmware/motor/control/foc.c").read_text(encoding="utf-8")
    calibration = (ROOT / "firmware/app/axis/motor_calibration.c").read_text(encoding="utf-8")
    feedback = (ROOT / "firmware/motor/feedback/encoder_feedback.c").read_text(encoding="utf-8")
    production = "#define FOC_MAX_MODULATION (0.95f * 0.866025403f)\n"
    production += function_source(feedback, "Encoder_IsOnline")
    production += (
        "\n#if MOTOR_FIVE_PROTECTIONS_ENABLED\n"
        + function_source(sensing, "startup_offset_sum_in_range")
        + "\n#endif\n"
    )
    production += function_source(sensing, "MotorCurrentOffsets_IsValid")
    production += function_source(sensing, "MotorCurrent_Update")
    for name in (
        "MotorCurrentOffsets_Init",
        "fail_current_offset_calibration",
        "MotorCurrentOffsets_Calibrate",
    ):
        production += function_source(sensing, name)
    for name in (
        "Foc_MaxVoltage",
        "Foc_ConfigureControllers",
        "Foc_UpdateCurrentLimits",
        "Foc_ResetCurrent",
        "Clarke_Transform",
    ):
        production += function_source(algorithm, name)
    for name in (
        "MotorAxis_Init",
        "MotorAxis_SampleFast",
        "MotorAxis_ControlFast",
        "update_outer_loop_encoder_feedback",
        "update_outer_telemetry",
        "MotorAxis_OuterTick",
    ):
        production += function_source(axis, name)
    production += function_source(calibration, "step_resistance")
    production += function_source(calibration, "MotorCalibration_StepFast")
    production += (
        "\n#if BSP_ENABLED_LINEAR_HALL\n"
        + function_source(calibration, "request_lut_install")
        + "\n#endif\n"
    )
    production += function_source(calibration, "MotorCalibration_PublishLutFast")
    production += function_source(calibration, "queue_lut_publication")
    production += function_source(calibration, "commit_calibration_record")
    production += function_source(calibration, "MotorCalibration_ProcessPublication")
    start = production.index("    load_axis_configuration(axis);")
    end = production.index("    MotorCurrentOffsets_Init(", start)
    production = (
        production[:start] + "    load_parameters(&axis->configuration);\n" + production[end:]
    )
    fixture = (ROOT / "tests/unit/startup_current_offsets_test.c").read_text(encoding="utf-8")
    fixture = fixture.replace(
        "/* STARTUP_CURRENT_OFFSET_PRODUCTION：脚本插入真实生产体。 */", production
    )
    source = output / "startup_current_offsets.c"
    source.write_text(fixture, encoding="utf-8")
    compiler = [args.cc] + (["cc"] if Path(args.cc).stem.lower() == "zig" else [])
    for board, shunt in ((1, 6), (2, 4)):
        executable = output / f"startup_current_offsets_{shunt}.exe"
        command = (
            compiler
            + NATIVE_INCLUDE_FLAGS
            + [str(ROOT / "tests/unit/bsp_preemption_stubs.c")]
            + [
                "-std=c99",
                "-O1",
                "-UNDEBUG",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-Wno-unused-parameter",
                f"-DBSP_BOARD={board}",
                str(source),
                str(ROOT / "firmware/motor/control/pi_controller.c"),
                str(ROOT / "firmware/motor/calibration/phase_resistance.c"),
                str(ROOT / "firmware/motor/math/control_math.c"),
                str(ROOT / "firmware/motor/feedback/linear_hall.c"),
                str(ROOT / "firmware/motor/feedback/output_encoder.c"),
                "-lm",
                "-o",
                str(executable),
            ]
        )
        for invocation in (command, [str(executable)]):
            result = subprocess.run(invocation, capture_output=True, text=True, check=False)
            print(result.stdout + result.stderr, end="")
            result.check_returncode()


if __name__ == "__main__":
    main()
