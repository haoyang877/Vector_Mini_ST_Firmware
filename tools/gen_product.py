"""多平台声明式配置生成器（零第三方依赖）：
读取 products/<name>/product.yaml 与 platform/runtime/params.def，自动生成：
  1. generated_product_config.h（纯能力开关与常量，核心源码零 #if MCU/BOARD）
  2. sources.json（仅包含该产品勾选积木的源文件清单，实现编译期 0 字节裁剪）
  3. params_schema.json（上位机/文档同步参数字典）
"""

from __future__ import annotations

import argparse
import json
import pathlib
import re
from typing import Any

ROOT = pathlib.Path(__file__).resolve().parents[1]

SENSOR_ENUM = {
    "none": "SENSOR_KIND_NONE",
    "spi_abs": "SENSOR_KIND_SPI_ABS",
    "abz": "SENSOR_KIND_ABZ_QUAD",
    "hall_switch": "SENSOR_KIND_HALL_SWITCH",
    "linear_hall": "SENSOR_KIND_LINEAR_HALL",
    "observer": "SENSOR_KIND_FLUX_OBSERVER",
}

FUSION_ENUM = {
    "single_rotor": "FUSION_MODE_SINGLE_ROTOR",
    "dual_multiturn": "FUSION_MODE_DUAL_MULTITURN",
    "sensorless": "FUSION_MODE_SENSORLESS",
    "hybrid_fallback": "FUSION_MODE_HYBRID_FALLBACK",
}


def parse_simple_yaml(text: str) -> dict[str, Any]:
    """解析两层缩进 YAML 清单（不依赖外部 PyYAML）。"""
    result: dict[str, Any] = {}
    current_section: dict[str, Any] | None = None
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        indent = len(line) - len(line.lstrip(" "))
        key, _, raw_val = line.strip().partition(":")
        val_str = raw_val.strip()
        if indent == 0:
            if val_str == "":
                current_section = {}
                result[key] = current_section
            else:
                current_section = None
                result[key] = _coerce_scalar(val_str)
        elif current_section is not None:
            current_section[key] = _coerce_scalar(val_str)
        else:
            raise ValueError(f"Unsupported YAML nesting: {raw_line}")
    return result


def _coerce_scalar(value: str) -> Any:
    low = value.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if re.fullmatch(r"-?\d+", value):
        return int(value)
    return value.strip("'\"")


def _split_macro_args(text: str, open_pos: int) -> tuple[list[str], int]:
    """引号和嵌套括号感知的宏实参解析。"""
    args: list[str] = []
    cur: list[str] = []
    depth = 1
    in_str = False
    i = open_pos + 1
    while i < len(text) and depth > 0:
        ch = text[i]
        if ch == '"' and (i == 0 or text[i - 1] != "\\"):
            in_str = not in_str
            cur.append(ch)
        elif not in_str and ch == "(":
            depth += 1
            cur.append(ch)
        elif not in_str and ch == ")":
            depth -= 1
            if depth == 0:
                args.append("".join(cur).strip())
                break
            cur.append(ch)
        elif not in_str and ch == "," and depth == 1:
            args.append("".join(cur).strip())
            cur = []
        else:
            cur.append(ch)
        i += 1
    return args, i + 1


def parse_params_def(def_path: pathlib.Path) -> list[dict[str, Any]]:
    text = re.sub(r"/\*.*?\*/", "", def_path.read_text(encoding="utf-8"), flags=re.S)
    entries: list[dict[str, Any]] = []
    prev_id = -1
    pos = 0
    while True:
        match = re.search(r"\bPARAM_ENTRY\s*\(", text[pos:])
        if not match:
            break
        open_idx = pos + match.end() - 1
        parts, pos = _split_macro_args(text, open_idx)
        if len(parts) != 11:
            raise ValueError(f"Invalid PARAM_ENTRY arity ({len(parts)}): {parts}")
        pid = int(parts[0].rstrip("Uu"), 0)
        if pid <= prev_id:
            raise ValueError(f"params.def must be strictly ascending by ID: 0x{pid:04X}")
        prev_id = pid
        entries.append(
            {
                "id": pid,
                "id_hex": f"0x{pid:04X}",
                "field": parts[1],
                "c_type": parts[2],
                "param_type": parts[3],
                "permission": parts[4],
                "flags": parts[5],
                "default": parts[6],
                "min": parts[7],
                "max": parts[8],
                "unit": parts[9].strip('"'),
                "description": parts[10].strip('"'),
            }
        )
    return entries


def resolve_sources(manifest: dict[str, Any]) -> list[str]:
    """根据 product.yaml 精确裁剪出参与编译的 C 源文件（未勾选积木 0 B Flash）。"""
    board = manifest["board"]
    sensors = manifest["sensors"]
    features = manifest["features"]
    protocol = manifest["protocol"]
    all_sensors = bool(features.get("all_sensors", False))
    en_lin_hall = all_sensors or sensors["output"] == "linear_hall"
    legacy_host_compat = bool(features.get("legacy_host_compat", False))
    en_cyclic_stream = bool(features.get("cyclic_stream", legacy_host_compat))
    en_legacy_s14 = bool(features.get("legacy_s14", legacy_host_compat or en_lin_hall))

    sources = [
        f"platform/boards/{board}/board_{board}.c",
        "platform/motors/motor_model.c",
        "platform/load/load_model.c",
        "platform/sensors/encoder_frontend.c",
        "platform/sensors/sensor_fusion.c",
        "platform/base/math_fast.c",
        "platform/kernel/drive_foc.c",
        "platform/kernel/foc_modulation.c",
        "platform/kernel/motion_ctrl.c",
        "platform/kernel/motion_otg.c",
        "platform/kernel/safety_guard.c",
        "platform/runtime/param_store.c",
        "platform/runtime/diag_scope.c",
        "platform/runtime/axis_fast_isr.c",
        "platform/runtime/axis_runtime.c",
        "platform/runtime/axis_service.c",
    ]
    if features.get("observer", False):
        sources.append("platform/kernel/flux_observer.c")
    if en_cyclic_stream:
        sources.extend(
            [
                "platform/kernel/cyclic_mit_ctrl.c",
                "platform/runtime/cyclic_stream.c",
            ]
        )
    if en_legacy_s14:
        sources.append("compat/yg_legacy/legacy_schema14_xip.c")
    if features.get("load_notch", False):
        sources.append("platform/load/biquad_filter.c")
    if features.get("load_dob", False):
        sources.append("platform/load/load_dob.c")
    if features.get("commissioning", False):
        sources.extend(
            [
                "platform/commissioning/commissioning_runner.c",
                "platform/commissioning/ident_plant.c",
                "platform/commissioning/calib_rotor.c",
                "platform/commissioning/calib_cogging.c",
                "platform/commissioning/calib_hw_check.c",
            ]
        )
        if en_lin_hall:
            sources.append("platform/commissioning/calib_dual_output.c")
    if protocol == "yg_v2":
        sources.append("platform/protocol/proto_yg_v2.c")
    elif protocol == "yg_ext":
        sources.extend(
            [
                "platform/protocol/proto_yg_ext.c",
                "platform/protocol/proto_yg_v5_handlers.c",
                "shared/protocol/yg_protocol_can_id.c",
                "shared/protocol/yg_protocol_crc.c",
                "shared/protocol/yg_protocol_frame_codec.c",
            ]
        )
        if en_cyclic_stream:
            sources.append("platform/protocol/proto_yg_cyclic.c")
        if legacy_host_compat:
            sources.extend(
                [
                    "compat/yg_legacy/proto_yg_legacy.c",
                    "compat/yg_legacy/proto_yg_legacy_param_job.c",
                ]
            )
    elif protocol == "mit_can":
        sources.append("platform/protocol/proto_mit_can.c")
    else:
        raise ValueError(f"Unsupported protocol: {protocol}")
    return sources


def render_header(manifest: dict[str, Any]) -> str:
    timing = manifest["timing"]
    sensors = manifest["sensors"]
    features = manifest["features"]
    pwm_hz = int(timing["pwm_freq_hz"])
    outer_hz = int(timing["outer_freq_hz"])
    if pwm_hz % outer_hz != 0:
        raise ValueError(f"pwm_freq_hz ({pwm_hz}) must be divisible by outer_freq_hz ({outer_hz})")

    all_sensors = bool(features.get("all_sensors", False))
    en_spi = 1 if (all_sensors or sensors["rotor"] == "spi_abs") else 0
    en_abz = 1 if (all_sensors or sensors["rotor"] == "abz") else 0
    en_hall_sw = 1 if (all_sensors or sensors["rotor"] == "hall_switch") else 0
    en_lin_hall = 1 if (all_sensors or sensors["output"] == "linear_hall") else 0
    legacy_host_compat = bool(features.get("legacy_host_compat", False))
    en_direct_drive_hold = 1 if bool(features.get("direct_drive_hold", legacy_host_compat)) else 0
    en_cyclic_stream = 1 if bool(features.get("cyclic_stream", legacy_host_compat)) else 0
    en_legacy_s14 = (
        1 if bool(features.get("legacy_s14", legacy_host_compat or bool(en_lin_hall))) else 0
    )

    lines = [
        "/* 自动生成文件，禁止手工修改。来源：products/<name>/product.yaml */",
        "#ifndef GENERATED_PRODUCT_CONFIG_H",
        "#define GENERATED_PRODUCT_CONFIG_H",
        "",
        f'#define PRODUCT_NAME "{manifest["name"]}"',
        f"#define PRODUCT_AXIS_COUNT {int(manifest['axes'])}U",
        f"#define PRODUCT_PWM_FREQ_HZ {pwm_hz}U",
        f"#define PRODUCT_OUTER_FREQ_HZ {outer_hz}U",
        f"#define PRODUCT_ROTOR_SENSOR {SENSOR_ENUM[sensors['rotor']]}",
        f"#define PRODUCT_OUTPUT_SENSOR {SENSOR_ENUM[sensors['output']]}",
        f"#define PRODUCT_FUSION_MODE {FUSION_ENUM[sensors['fusion']]}",
        "",
        f"#define CFG_ENABLE_SENSOR_SPI_ABS {en_spi}",
        f"#define CFG_ENABLE_SENSOR_ABZ {en_abz}",
        f"#define CFG_ENABLE_SENSOR_HALL_SWITCH {en_hall_sw}",
        f"#define CFG_ENABLE_SENSOR_LINEAR_HALL {en_lin_hall}",
        f"#define CFG_ENABLE_OBSERVER {1 if features.get('observer') else 0}",
        f"#define CFG_ENABLE_MIT_MODE {1 if features.get('mit_mode') else 0}",
        f"#define CFG_ENABLE_FIELD_WEAKENING {1 if features.get('field_weakening') else 0}",
        f"#define CFG_ENABLE_DEADTIME_COMP {1 if features.get('deadtime_comp') else 0}",
        f"#define CFG_ENABLE_LOAD_NOTCH {1 if features.get('load_notch') else 0}",
        f"#define CFG_ENABLE_LOAD_DOB {1 if features.get('load_dob') else 0}",
        f"#define CFG_ENABLE_COMMISSIONING {1 if features.get('commissioning') else 0}",
        f"#define CFG_ENABLE_FACTORY_TEST {1 if features.get('factory_test_in_app') else 0}",
        f"#define CFG_ENABLE_DIRECT_DRIVE_HOLD {en_direct_drive_hold}",
        f"#define CFG_ENABLE_CYCLIC_STREAM {en_cyclic_stream}",
        f"#define CFG_ENABLE_LEGACY_S14 {en_legacy_s14}",
        f"#define CFG_ENABLE_LEGACY_HOST_COMPAT {1 if legacy_host_compat else 0}",
        "",
        "#endif /* GENERATED_PRODUCT_CONFIG_H */",
        "",
    ]
    return "\n".join(lines)


def generate(product_yaml: pathlib.Path, out_dir: pathlib.Path) -> dict[str, Any]:
    manifest = parse_simple_yaml(product_yaml.read_text(encoding="utf-8"))
    params = parse_params_def(ROOT / "platform/runtime/params.def")
    sources = resolve_sources(manifest)

    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "generated_product_config.h").write_text(render_header(manifest), encoding="utf-8")
    (out_dir / "sources.json").write_text(
        json.dumps({"product": manifest["name"], "sources": sources}, indent=2),
        encoding="utf-8",
    )
    (out_dir / "params_schema.json").write_text(
        json.dumps(
            {"product": manifest["name"], "param_count": len(params), "params": params},
            indent=2,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )
    return {"manifest": manifest, "sources": sources, "param_count": len(params)}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--product", required=True, help="Path to product.yaml")
    parser.add_argument("--out", required=True, help="Output directory for generated files")
    args = parser.parse_args()
    info = generate(pathlib.Path(args.product), pathlib.Path(args.out))
    print(
        f"Generated {info['manifest']['name']}: "
        f"{len(info['sources'])} sources, {info['param_count']} params"
    )


if __name__ == "__main__":
    main()
