"""电机线路编码及能力黄金向量离线测试入口；编译并运行原生夹具，不访问硬件。"""

import argparse
import json
import os
import re
import struct
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))

from harness.common import zig_path
from project_paths import NATIVE_INCLUDE_FLAGS, ROOT


def feedback_vector_checks() -> str:
    """核对现行载荷字节；旧向量中的退役/保留位必须被真实编码器拒绝。"""
    fields = (
        ("result", 0, "H"),
        ("correlated_seq", 2, "H"),
        ("fault_code", 4, "I"),
        ("reference_position_mrad", 8, "i"),
        ("actual_position_mrad", 12, "i"),
        ("reference_speed_mrad_s", 16, "i"),
        ("actual_speed_mrad_s", 20, "i"),
        ("valid_bits", 24, "H"),
        ("bus_voltage_cV", 26, "h"),
        ("bus_current_mA", 28, "h"),
        ("reference_iq_mA", 30, "h"),
        ("actual_iq_mA", 32, "h"),
        ("motor_temperature_centi_c", 36, "h"),
        ("v_q_mV", 38, "h"),
        ("v_d_mV", 40, "h"),
        ("node_id", 42, "B"),
        ("motor_state", 43, "B"),
        ("control_mode", 44, "B"),
    )
    cases = ["static void test_feedback_vectors(void) {"]
    for name in (
        "at32_protection_feedback_v1",
        "at32_warning_feedback_v1",
        "at32_runtime_feedback_v1",
        "calibration_fault_feedback_v1",
        "fault_feedback_v2",
        "fault_feedback_v2_1",
        "fault_feedback_v2_2",
        "fault_feedback_v2_3",
        "fault_feedback_v2_4",
        "fault_codes_unified_v1",
    ):
        vectors = json.loads((ROOT / "tests/fixtures/protocol" / (name + ".json")).read_text())
        for vector in (
            vectors["vectors"]
            + vectors.get("legacy_vectors", [])
            + vectors.get("metadata_vectors", [])
            + vectors.get("retired_wire_vectors", [])
            + vectors.get("warning_vectors", [])
            + vectors.get("telemetry_vectors", [])
        ):
            for key in ("payload_hex", "motion_payload_hex"):
                if key not in vector:
                    continue
                payload = bytes.fromhex(vector[key])
                initializers = [
                    f".{field}={struct.unpack_from('<' + fmt, payload, offset)[0]}"
                    for field, offset, fmt in fields
                ]
                faults = struct.unpack_from("<I", payload, 4)[0]
                if faults & ~0x83FF2567:
                    cases += [
                        "{ CHECK(test_reset_protocol(1U));",
                        "s_test_motor_status=(TestMotorStatus){.faults="
                        + str(faults)
                        + ",.state=8U,.mode=1U,.sample_available=true};",
                        "yg_protocol_message_t request={.destination_node=1U,.message_type="
                        + ("108U" if key == "payload_hex" else "116U")
                        + "};",
                        "ProtocolResponse result={.length=2U,.data={0x34U,0x12U}};",
                        "CHECK(encode_feedback_reply(&endpoint,&request,PROTOCOL_RESULT_OK,&result)"
                        "==YG_PROTOCOL_INVALID_FIELD);",
                        "CHECK(result.length==2U && result.data[0]==0x34U && result.data[1]==0x12U); }",
                    ]
                    continue
                # 历史JSON保留，现行编码器必须清除退役的MCU槽/快采样、电气与NTC告警。
                payload = bytearray(payload)
                struct.pack_into(
                    "<H", payload, 24, struct.unpack_from("<H", payload, 24)[0] & ~0x7100
                )
                struct.pack_into("<h", payload, 34, -32768)
                cases += [
                    "{ ProtocolFeedback feedback={" + ",".join(initializers) + "};",
                    "const uint8_t expected[]={" + ",".join(map(str, payload)) + "};",
                    "ProtocolResponse result={0};",
                    "CHECK(encode_motor_feedback(&feedback,&result)==YG_PROTOCOL_OK);",
                    "CHECK(result.length==sizeof(expected));",
                    "CHECK(memcmp(result.data,expected,sizeof(expected))==0); }",
                ]
    cases += [
        'puts("PASS current feedback golden vectors and rejection of retired historical bits");}',
        "int main(void) { int result=original_motor_wire_main();",
        "if(result==0) { test_feedback_vectors(); } return result; }",
    ]
    return "\n".join(cases)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default=None)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    compiler = Path(args.cc) if args.cc else zig_path()
    if compiler is None:
        parser.error("未找到 Zig 或 C 编译器，请通过 --cc 指定")
    output_dir = (args.out or ROOT / "outputs/tests/yg_protocol_motor_wire").resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    executable = output_dir / (
        "yg_protocol_motor_wire.exe" if os.name == "nt" else "yg_protocol_motor_wire"
    )
    # 使用实际APP能力配置验证编码结果，防止控制入口已接通但发现页仍遗漏模式。
    startup = (ROOT / "firmware/app/app.c").read_text(encoding="utf-8")
    capabilities = re.search(
        r"ProtocolCaps capabilities = \{.*?(?=\s+uint8_t target_payload)", startup, re.DOTALL
    )
    if capabilities is None:
        raise RuntimeError("未找到APP能力配置")
    caps_source = output_dir / "application_caps.c"
    caps_source.write_text(
        '#include "yg_protocol.h"\n#include <string.h>\n'
        "bool test_application_capabilities(void) {\n"
        "struct { ProtocolEndpoint endpoint; } device={0}, *app=&device;\n"
        "for(unsigned installed=0; installed<=1; ++installed) {\n"
        "app->endpoint.hardware_check.handle = installed ? hardware_report : NULL;\n"
        + capabilities.group(0)
        + "\nuint8_t expected[16] = {0x00,0xfd,7,0x1d,0x4e,0x06,0x40,0,"
        "0x2e,0,0,0,0xf4,1,0xf4,1};\nProtocolResponse response = {0};\n"
        "if(installed){expected[2]=15;}\n"
        "if(encode_device_caps(&capabilities, &response) != YG_PROTOCOL_OK ||"
        " response.length != sizeof(expected) ||"
        " memcmp(response.data, expected, sizeof(expected)) != 0) return false;\n}return true;\n}\n",
        encoding="utf-8",
    )
    fixture = output_dir / "motor_wire_fixture.c"
    fixture.write_text(
        '#define main original_motor_wire_main\n#include "'
        + (ROOT / "tests/unit/yg_protocol_motor_wire_test.c").as_posix()
        + '"\n'
        + "#undef main\n"
        + caps_source.read_text(encoding="utf-8")
        + feedback_vector_checks(),
        encoding="utf-8",
    )
    command = [str(compiler)]
    if compiler.stem.lower() == "zig":
        command.append("cc")
    command.extend(
        NATIVE_INCLUDE_FLAGS
        + [
            "-std=c99",
            "-UNDEBUG",
            "-Wall",
            "-Wextra",
            "-Werror",
            str(fixture),
            str(ROOT / "shared/protocol/yg_protocol_crc.c"),
            str(ROOT / "shared/protocol/yg_protocol_frame_codec.c"),
            str(ROOT / "shared/protocol/yg_protocol_can_id.c"),
            str(ROOT / "tests/unit/yg_protocol_bsp_stubs.c"),
            str(ROOT / "tests/unit/bsp_preemption_stubs.c"),
            "-o",
            str(executable),
        ]
    )
    subprocess.run(command, check=True)
    result = subprocess.run([str(executable)], check=True, capture_output=True, text=True)
    print(result.stdout, end="")
    readback = json.loads(
        (ROOT / "tests/fixtures/protocol/calibration_readback_v1.json").read_text()
    )
    for name, field in (
        ("CALIBRATION_METADATA", "metadata"),
        ("CALIBRATION_BLOCK", "block"),
        ("HALL_RAW", "hall_raw"),
    ):
        if f"{name} {readback[field]}" not in result.stdout.splitlines():
            raise RuntimeError("标定回读黄金向量不匹配：" + name)
    hardware = json.loads((ROOT / "tests/fixtures/protocol/hardware_check_v2.json").read_text())
    if f"HARDWARE_REPORT {hardware['report_payload']}" not in result.stdout.splitlines():
        raise RuntimeError("Type127 生产编码与 v2 黄金报告不符")
    host_vectors = json.loads(
        (
            ROOT / "tests/fixtures/protocol/yg_protocol_host_position_session_v1_vectors.json"
        ).read_text(encoding="utf-8")
    )
    if (
        f"HOST_POSITION_START {host_vectors['host_start_payload_hex']}"
        not in result.stdout.splitlines()
    ):
        raise RuntimeError("上位机位置会话START载荷与黄金向量不符")
    vectors = json.loads(
        (ROOT / "tests/fixtures/protocol/yg_protocol_motor_state_v1_7_vectors.json").read_text(
            encoding="utf-8"
        )
    )
    vector = next(item for item in vectors["vectors"] if item["name"] == "minimal_state")
    if f"VECTOR minimal_state {vector['payload_hex']}" not in result.stdout.splitlines():
        raise RuntimeError("最小状态反馈与v1.7黄金向量不符")


if __name__ == "__main__":
    main()
