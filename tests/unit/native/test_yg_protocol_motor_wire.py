"""验证精简统一协议（v2 Lean）能力页编码、帧结构与 CAN-FD 线路映射；不访问硬件。"""

import argparse
import os
import re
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
    output_dir = (args.out or ROOT / "outputs/tests/yg_protocol_motor_wire").resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    executable = output_dir / (
        "yg_protocol_motor_wire.exe" if os.name == "nt" else "yg_protocol_motor_wire"
    )
    startup = (ROOT / "firmware/app/app.c").read_text(encoding="utf-8")
    capabilities = re.search(
        r"ProtocolCaps caps = \{.*?(?=\s+uint8_t target_payload)", startup, re.DOTALL
    )
    if capabilities is None:
        raise RuntimeError("未找到APP能力配置")
    fixture = output_dir / "motor_wire_fixture.c"
    fixture.write_text(
        r"""
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "yg_protocol.h"
#include "yg_protocol_frame_codec.h"
#include "yg_protocol_can_id.h"
#include "yg_protocol_common.h"

static ProtocolCode dummy_hw(void *ctx, uint8_t mode, ProtocolResponse *reply)
{
    (void)ctx; (void)mode; (void)reply;
    return PROTOCOL_RESULT_OK;
}

static void check_app_capabilities(void)
{
    struct {
        struct { struct { void *context; ProtocolCode (*handle)(void *, uint8_t, ProtocolResponse *); } hardware_check; } protocol;
    } device = {0}, *app = &device;
    for (unsigned installed = 0U; installed <= 1U; ++installed)
    {
        app->protocol.hardware_check.handle = installed ? dummy_hw : NULL;
"""
        + capabilities.group(0)
        + r"""
        assert(sizeof(caps) == 16U);
        uint8_t wire[16];
        memcpy(wire, &caps, sizeof(caps));
        uint32_t expected_features = PROTOCOL_FEATURE_LEAN_V2 | PROTOCOL_FEATURE_OUTPUT_COORDINATES |
                                     PROTOCOL_FEATURE_MOTOR_AXIS_SPEED |
                                     PROTOCOL_FEATURE_HOST_POSITION_SESSION |
                                     PROTOCOL_FEATURE_MOTION_LEASE |
                                     PROTOCOL_FEATURE_PARAMETER_SERVICE;
        if (installed)
        {
            expected_features |= PROTOCOL_FEATURE_HARDWARE_CHECK | PROTOCOL_FEATURE_PHASE_RESISTANCE;
        }
        assert(YgProtocol_ReadU32Le(wire) == expected_features);
        assert(YgProtocol_ReadU16Le(wire + 4U) == 0x064EU);
        assert(YgProtocol_ReadU16Le(wire + 6U) == YG_PROTOCOL_MAX_FRAME_SIZE);
        assert(YgProtocol_ReadU16Le(wire + 8U) == YG_PROTOCOL_MAX_PAYLOAD_SIZE);
        assert(YgProtocol_ReadU16Le(wire + 12U) == PROTOCOL_MOTION_LEASE_MS);
        assert(YgProtocol_ReadU16Le(wire + 14U) == PROTOCOL_MOTION_LEASE_MS);
    }
}

static void check_wire_constants(void)
{
    assert(PROTOCOL_CONTROL_SIZE == 16U);
    assert(PROTOCOL_START == 117U && PROTOCOL_CONTROL == 116U && PROTOCOL_STOP == 110U);
    assert(PROTOCOL_CLEAR_FAULT == 107U && PROTOCOL_GET_MOTOR_STATE == 108U);
    assert(PROTOCOL_READ_PARAMETER == 120U && PROTOCOL_WRITE_PARAMETER == 121U &&
           PROTOCOL_SAVE_PARAMETER == 122U && PROTOCOL_RESTORE_CONTROL_DEFAULTS == 125U);
    assert(PROTOCOL_CALIBRATION == 160U && PROTOCOL_HARDWARE_CHECK == 127U);
    assert(PROTOCOL_BOOT_ENTER == 56U && PROTOCOL_BOOT_CONFIRM == 57U);
    /* 验证 44B 反馈帧可装入单帧 64B CAN-FD（16头 + 44载荷 + 2CRC = 62 <= 64）。 */
    uint8_t fb[44] = {0};
    uint8_t frame[YG_PROTOCOL_MAX_FRAME_SIZE];
    yg_protocol_frame_view_t msg = {YG_PROTOCOL_VERSION, YG_PROTOCOL_FLAGS_RESPONSE, 3U, 2U,
                                    PROTOCOL_CONTROL, 77U, sizeof(fb), 0U, fb};
    size_t written = 0U;
    assert(yg_protocol_frame_encode(&msg, frame, sizeof(frame), &written) == YG_PROTOCOL_OK);
    assert(written == 62U && written <= 64U);
}

int main(void)
{
    check_app_capabilities();
    check_wire_constants();
    puts("PASS v2 Lean protocol capabilities and single-frame CAN-FD wire layout");
    return 0;
}
""",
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
            "-o",
            str(executable),
        ]
    )
    subprocess.run(command, check=True)
    result = subprocess.run([str(executable)], check=True, capture_output=True, text=True)
    print(result.stdout, end="")


if __name__ == "__main__":
    main()
