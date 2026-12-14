"""在原生平台编译精简单文件 AT32 硬件自检、线性霍尔与 CAN-FD 协议链，覆盖全部 10 项物理检查与相电阻。"""

from _bsp_test_support import ROOT, arguments, production, run_c


def main() -> None:
    args = arguments(__doc__)
    source = (ROOT / "tests/unit/native/hardware_check_test.c").read_text(encoding="utf-8")
    source += "\n" + production(2, "encoder_spi", "BspEncoder_FrameValid")
    run_c(
        args,
        "hardware_check",
        source,
        2,
        [
            "-DFIRMWARE_TARGET_AT32_OFF",
            ROOT / "firmware/app/diagnostics/app_hardware_check.c",
            ROOT / "firmware/motor/feedback/linear_hall.c",
            ROOT / "firmware/motor/math/control_math.c",
            ROOT / "firmware/communication/yg_protocol.c",
            ROOT / "firmware/communication/yg_protocol_boot.c",
            ROOT / "shared/protocol/yg_protocol_crc.c",
            ROOT / "shared/protocol/yg_protocol_frame_codec.c",
            ROOT / "shared/protocol/yg_protocol_can_id.c",
            ROOT / "tests/unit/yg_protocol_bsp_stubs.c",
        ],
    )


if __name__ == "__main__":
    main()
