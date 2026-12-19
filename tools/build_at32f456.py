"""AT32F456 5D 通用电机驱动平台全量交叉编译与链接构建入口（复用 armclang_build.py）。"""

from __future__ import annotations

import pathlib
import sys
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

from armclang_build import ArmTargetConfig, print_build_report  # noqa: E402
from armclang_build import build_all as _build_all  # noqa: E402

AT32F456_CONFIG = ArmTargetConfig(
    product_yaml="products/yg_robot_v1_at32/product.yaml",
    default_out_rel="outputs/v5_at32",
    ota_target_id="yg_esc_v1_at32f456",
    standalone_name="ESC-V5-AT32F456-Standalone",
    standalone_sct="products/yg_robot_v1_at32/at32f456_v5_standalone.sct",
    loader_name="ESC-V5-AT32F456-LoaderApp",
    loader_sct="products/yg_robot_v1_at32/at32f456_v5_loader_app.sct",
    platform_include_dirs=(
        "platform/base",
        "platform/mcu",
        "platform/mcu/at32f456",
        "platform/boards",
        "platform/sensors",
        "platform/motors",
        "platform/load",
        "platform/kernel",
        "platform/runtime",
        "platform/commissioning",
        "platform/protocol",
        "compat/yg_legacy",
        "products/common",
        "products/yg_robot_v1_at32",
    ),
    sdk_include_dirs=(
        "vendor/at32f45x/drivers/inc",
        "vendor/at32f45x/cmsis/core",
        "vendor/at32f45x/cmsis/device",
        "shared/targets/yg_esc_v1_at32f456",
        "shared/targets",
        "shared/protocol",
        "shared/boot",
        "shared/image",
        "shared/checksum",
    ),
    sdk_sources=(
        "vendor/at32f45x/cmsis/device/system_at32f45x.c",
        "vendor/at32f45x/drivers/src/at32f45x_crm.c",
        "vendor/at32f45x/drivers/src/at32f45x_gpio.c",
        "vendor/at32f45x/drivers/src/at32f45x_tmr.c",
        "vendor/at32f45x/drivers/src/at32f45x_flash.c",
        "vendor/at32f45x/drivers/src/at32f45x_pwc.c",
        "vendor/at32f45x/drivers/src/at32f45x_misc.c",
        "vendor/at32f45x/drivers/src/at32f45x_adc.c",
        "vendor/at32f45x/drivers/src/at32f45x_dma.c",
        "vendor/at32f45x/drivers/src/at32f45x_can.c",
        "vendor/at32f45x/drivers/src/at32f45x_spi.c",
    ),
    shared_sources=(
        "shared/boot/device_identity.c",
        "shared/boot/image_mailbox.c",
        "shared/checksum/crc32.c",
    ),
    product_sources=(
        "platform/mcu/at32f456/mcu_at32f456_power.c",
        "platform/mcu/at32f456/mcu_at32f456_can.c",
        "platform/mcu/at32f456/mcu_at32f456_flash.c",
        "products/common/drive_service_bind.c",
        "products/yg_robot_v1_at32/joint_presets.c",
        "products/yg_robot_v1_at32/main_at32f456.c",
    ),
    loader_desc_source="shared/targets/yg_esc_v1_at32f456_app_descriptor.c",
    startup_asm="vendor/at32f45x/cmsis/startup_at32f456_ram48.s",
    common_defs=("-DAT32F456CCU7", "-DUSE_STDPERIPH_DRIVER"),
    hot_stems=frozenset(
        {
            "axis_fast_isr",
            "axis_runtime",
            "drive_foc",
            "foc_modulation",
            "encoder_frontend",
            "sensor_fusion",
            "safety_guard",
            "board_yg_esc_v1",
            "math_fast",
            "mcu_at32f456_power",
        }
    ),
    hot_opt_flag="-O2",
    fast_region_name="ER_FAST",
    fast_region_metric_key="er_fast_bytes",
)


def build_all(out_root: pathlib.Path | None = None) -> dict[str, Any]:
    """构建 AT32F456 Standalone + LoaderApp 双目标并离线校验官方 OTA 包。"""
    return _build_all(AT32F456_CONFIG, out_root=out_root)


def main() -> None:
    """命令行构建入口。"""
    print_build_report(AT32F456_CONFIG, build_all())


if __name__ == "__main__":
    main()
