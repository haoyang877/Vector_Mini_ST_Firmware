"""STM32G431 5D 通用电机驱动平台全量交叉编译与链接构建入口（复用 armclang_build.py）。"""

from __future__ import annotations

import pathlib
import sys
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

from armclang_build import ArmTargetConfig, print_build_report  # noqa: E402
from armclang_build import build_all as _build_all  # noqa: E402

STM32G431_CONFIG = ArmTargetConfig(
    product_yaml="products/vector_mini_g431/product.yaml",
    default_out_rel="outputs/v5_g431",
    ota_target_id="vector_mini_st_g431",
    standalone_name="ESC-V5-STM32G431-Standalone",
    standalone_sct="products/vector_mini_g431/stm32g431_v5_standalone.sct",
    loader_name="ESC-V5-STM32G431-LoaderApp",
    loader_sct="products/vector_mini_g431/stm32g431_v5_loader_app.sct",
    platform_include_dirs=(
        "platform/base",
        "platform/mcu",
        "platform/mcu/stm32g431",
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
        "products/vector_mini_g431",
    ),
    sdk_include_dirs=(
        "vendor/stm32g4/cmsis/include",
        "vendor/stm32g4/cmsis/device",
        "shared/targets/vector_mini_st_g431",
        "shared/targets",
        "shared/protocol",
        "shared/boot",
        "shared/image",
        "shared/checksum",
    ),
    sdk_sources=("vendor/stm32g4/cmsis/device/system_stm32g4xx.c",),
    shared_sources=(
        "shared/boot/device_identity.c",
        "shared/boot/image_mailbox.c",
        "shared/checksum/crc32.c",
    ),
    product_sources=(
        "platform/mcu/stm32g431/mcu_stm32g431_power.c",
        "platform/mcu/stm32g431/mcu_stm32g431_can.c",
        "platform/mcu/stm32g431/mcu_stm32g431_flash.c",
        "products/common/drive_service_bind.c",
        "products/vector_mini_g431/motor_presets.c",
        "products/vector_mini_g431/main_stm32g431.c",
    ),
    loader_desc_source="shared/targets/vector_mini_st_g431_app_descriptor.c",
    startup_asm="vendor/stm32g4/cmsis/startup_stm32g431xx.s",
    common_defs=("-DSTM32G431xx", "-DHSE_VALUE=8000000UL"),
    hot_stems=frozenset(
        {
            "axis_fast_isr",
            "axis_runtime",
            "drive_foc",
            "foc_modulation",
            "math_fast",
            "safety_guard",
            "encoder_frontend",
            "sensor_fusion",
            "board_mini_g431_v1",
            "mcu_stm32g431_power",
        }
    ),
    hot_opt_flag="-Os",
    fast_region_name="ER_CCM",
    fast_region_metric_key="er_ccm_bytes",
)


def build_all(out_root: pathlib.Path | None = None) -> dict[str, Any]:
    """构建 STM32G431 Standalone + LoaderApp 双目标并离线校验官方 OTA 包。"""
    return _build_all(STM32G431_CONFIG, out_root=out_root)


def main() -> None:
    """命令行构建入口。"""
    print_build_report(STM32G431_CONFIG, build_all())


if __name__ == "__main__":
    main()
