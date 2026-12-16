"""双实例嵌套执行实际 APP、控制、标定及协议模块，宿主侧仅替换板级设备。"""

import json
import xml.etree.ElementTree as ET
from pathlib import Path

from _bsp_test_support import ROOT, arguments, run_c


def main() -> None:
    args = arguments(__doc__)
    project = ROOT / "projects/stm32g4/MDK-ARM/ESC-APP-STM32G431.uvprojx"
    units = [
        (project.parent / Path(item.text.replace("\\", "/"))).resolve()
        for group in ET.parse(project).findall(".//Group")
        if group.findtext("GroupName")
        in {"00_App", "10_Motor", "20_Parameters", "30_Communication", "50_Shared"}
        for item in group.findall("Files/File/FilePath")
        if item.text.endswith(".c")
    ]
    fixture = Path(__file__).with_name("app_instance_test.c").read_text(encoding="utf-8")
    # 同时验证原控制路径、AT32 非轮轴和启用轮驱模块的真实入口。
    for board, wheel in ((1, False), (2, False), (2, True)):
        name = f"instances_{board}" + ("_wheel" if wheel else "")
        flags = (
            ["-DAPP_TARGET_AT32_F456=1", "-I", ROOT / "shared/targets/at32f456_bringup"]
            if board == 2
            else []
        )
        run_c(
            args,
            name,
            fixture,
            board,
            [
                *flags,
                *(
                    [
                        "-DWHEEL_DOB_PERCENT=50",
                        ROOT / "firmware/motor/control/wheel_speed_control.c",
                    ]
                    if wheel
                    else []
                ),
                *units,
                ROOT / "tests/unit/yg_protocol_bsp_stubs.c",
                ROOT / "tests/unit/bsp_preemption_stubs.c",
            ],
        )

        vector = json.loads(
            (ROOT / "tests/fixtures/protocol/controller_services_v1.json").read_text(
                encoding="utf-8"
            )
        )
        log = (args.out / f"{name}.log").read_text(encoding="utf-8")
        if f"COORDINATE_CRC {vector['coordinate_crc_v1_hex']}" not in log.splitlines():
            raise RuntimeError("坐标CRC与独立zlib黄金向量不一致")
        recovery = json.loads((ROOT / "tests/fixtures/protocol/otg_recovery_v1.json").read_text())
        if "OTG_RECOVERY " + " ".join(recovery["words_0x72_through_0x79"]) not in log.splitlines():
            raise RuntimeError("恢复计数或原始规划字段与黄金向量不一致")


if __name__ == "__main__":
    main()
