"""在原生平台编译 AT32 检测、独立霍尔角算法并注入 ADC/DMA 和运动事件。"""

import json

from _bsp_test_support import ROOT, arguments, production, run_c
from hardware_check import Link, encode_frames


def main():
    args = arguments(__doc__)
    _, start = encode_frames(6, 127, bytes.fromhex("0201010001000000"), 0x42)[0]
    _, poll = encode_frames(6, 127, b"", 0x43)[0]
    source = (ROOT / "tests/unit/native/hardware_check_test.c").read_text(encoding="utf-8")
    source += "\n" + production(2, "encoder_spi", "BspEncoder_FrameValid")
    _, measure = encode_frames(6, 127, bytes.fromhex("0202000002000000"), 0x44)[0]
    resistance_golden = json.loads(
        (ROOT / "tests/fixtures/protocol/phase_resistance_v1.json").read_text()
    )
    resistance_request = bytes.fromhex(resistance_golden["request_frame"])
    limits_golden = json.loads(
        (ROOT / "tests/fixtures/protocol/hardware_limits_v1.json").read_text()
    )
    for name, data in (
        ("host_start", start),
        ("host_read", poll),
        ("host_measure", measure),
        ("host_resistance", resistance_request),
        ("host_limits", bytes.fromhex(limits_golden["request_frame"])),
    ):
        source += f"\nconst uint8_t {name}[] = {{" + ",".join(map(str, data)) + "};\n"
    run_c(
        args,
        "hardware_check",
        source,
        2,
        [
            "-DFIRMWARE_TARGET_AT32_OFF",
            ROOT / "firmware/app/diagnostics/app_hardware_check.c",
            ROOT / "firmware/app/diagnostics/app_hardware_check_stages.c",
            ROOT / "firmware/motor/feedback/linear_hall.c",
            ROOT / "firmware/motor/math/control_math.c",
            ROOT / "firmware/communication/yg_protocol.c",
            ROOT / "firmware/communication/yg_protocol_motor.c",
            ROOT / "firmware/communication/yg_protocol_service.c",
            ROOT / "firmware/communication/yg_protocol_boot.c",
            ROOT / "shared/protocol/yg_protocol_crc.c",
            ROOT / "shared/protocol/yg_protocol_frame_codec.c",
            ROOT / "shared/protocol/yg_protocol_can_id.c",
            ROOT / "tests/unit/yg_protocol_bsp_stubs.c",
        ],
    )
    log = (args.out / "hardware_check.log").read_text(encoding="utf-8")
    limits_reply = next(
        line.split()[1] for line in log.splitlines() if line.startswith("CAN_LIMITS ")
    )
    assert limits_reply == limits_golden["response_frame"]
    resistance_reply = bytes.fromhex(
        next(line.split()[1] for line in log.splitlines() if line.startswith("CAN_RESISTANCE "))
    )
    assert resistance_reply.hex() == resistance_golden["response_frame"]

    class ResistanceReplay:
        def send(self, identifier, data):
            assert (identifier, data) == (0x0CEF0602, resistance_request)

        def receive(self, timeout):
            return 0x0CEF0206, resistance_reply

    resistance_link = Link(ResistanceReplay(), 6)
    resistance_link.sequence = 0x44
    parsed = resistance_link.resistance(2)
    assert parsed["result"] == 3 and parsed["low_phases"] == 4
    assert abs(parsed["phase_ohm"][2] - 0.2) < 1e-6
    response = bytes.fromhex(
        next(line.split()[1] for line in log.splitlines() if line.startswith("CAN_HW_REPORT "))
    )

    class Replay:
        def send(self, identifier, data):
            assert (identifier, data) == (0x0CEF0602, poll)

        def receive(self, timeout):
            return 0x0CEF0206, response

    result = Link(Replay(), 6).board(sequence=0x43)
    assert result == dict(
        run_id=2, stage=4, board_items=[2, 1, 1, 1, 1, 1, 1, 1, 0, 0], directions=0
    )
    values = bytes.fromhex(
        next(line.split()[1] for line in log.splitlines() if line.startswith("CAN_HW_MEASUREMENT "))
    )
    golden = json.loads(
        (ROOT / "tests/fixtures/protocol/hardware_measurements_v1.json").read_text()
    )
    assert measure.hex() == golden["request_frame"]
    assert values.hex() == golden["response_frame"]

    class MeasurementReplay:
        def send(self, identifier, data):
            assert (identifier, data) == (0x0CEF0602, measure)

        def receive(self, timeout):
            return 0x0CEF0206, values

    link = Link(MeasurementReplay(), 6)
    link.sequence = 0x43
    assert link.measurement(0, 2) == {"samples": 2000, "values": [2048, 10, None, None]}
    print(
        "PASS host to AT32 RX IRQ to physical-window detector to TX to host, including corrupt and repeated START"
    )


if __name__ == "__main__":
    main()
