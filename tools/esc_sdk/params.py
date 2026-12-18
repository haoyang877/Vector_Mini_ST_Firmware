"""5D 参数字典加载器（单源驱动自 platform/runtime/params.def）与位编解码工具。"""

from __future__ import annotations

import dataclasses
import math
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import gen_product  # noqa: E402

PARAM_TYPE_CODE: dict[str, int] = {
    "PARAM_TYPE_U32": 0,
    "PARAM_TYPE_I32": 1,
    "PARAM_TYPE_F32": 2,
}


@dataclasses.dataclass(frozen=True)
class ParamEntry:
    """单一数据源 params.def 解析后的参数描述符。"""

    param_id: int
    field: str
    type_code: int
    permission: str
    unit: str
    description: str


class ParamCatalog:
    """从 platform/runtime/params.def 动态加载全部 5D 参数元数据。"""

    def __init__(self, def_path: Path | None = None) -> None:
        path = def_path or (ROOT / "platform/runtime/params.def")
        raw_entries = gen_product.parse_params_def(path)
        self.entries: list[ParamEntry] = []
        self.by_id: dict[int, ParamEntry] = {}
        self.by_name: dict[str, ParamEntry] = {}
        for item in raw_entries:
            entry = ParamEntry(
                param_id=int(item["id"]),
                field=str(item["field"]),
                type_code=PARAM_TYPE_CODE[str(item["param_type"])],
                permission=str(item["permission"]),
                unit=str(item["unit"]),
                description=str(item["description"]),
            )
            self.entries.append(entry)
            self.by_id[entry.param_id] = entry
            self.by_name[entry.field] = entry

    def resolve(self, key: str | int) -> ParamEntry:
        """支持十六进制/十进制 ID 或参数字段名查找。"""
        if isinstance(key, int):
            if key not in self.by_id:
                raise KeyError(f"未知参数 ID: 0x{key:04X}")
            return self.by_id[key]
        text = key.strip()
        if text in self.by_name:
            return self.by_name[text]
        try:
            pid = int(text, 0)
        except ValueError as exc:
            raise KeyError(f"未知参数名或 ID: {key}") from exc
        if pid not in self.by_id:
            raise KeyError(f"未知参数 ID: 0x{pid:04X}")
        return self.by_id[pid]


def encode_param_bits(type_code: int, value: float | int | str) -> int:
    """将 Python 数值按 5D 参数类型编码为 32-bit 原始位模式。"""
    if type_code == 0:
        iv = int(value, 0) if isinstance(value, str) else int(value)
        if not 0 <= iv <= 0xFFFFFFFF:
            raise ValueError(f"u32 参数越界: {iv}")
        return iv
    if type_code == 1:
        iv = int(value, 0) if isinstance(value, str) else int(value)
        if not -0x80000000 <= iv <= 0x7FFFFFFF:
            raise ValueError(f"i32 参数越界: {iv}")
        return struct.unpack("<I", struct.pack("<i", iv))[0]
    if type_code == 2:
        fv = float(value)
        if not math.isfinite(fv):
            raise ValueError(f"f32 参数必须为有限浮点数: {value}")
        return struct.unpack("<I", struct.pack("<f", fv))[0]
    raise ValueError(f"不支持的参数类型码: {type_code}")


def decode_param_bits(type_code: int, raw_bits: int) -> int | float:
    """将 32-bit 原始位模式按 5D 参数类型还原为 Python 数值。"""
    packed = struct.pack("<I", raw_bits & 0xFFFFFFFF)
    if type_code == 0:
        return struct.unpack("<I", packed)[0]
    if type_code == 1:
        return struct.unpack("<i", packed)[0]
    if type_code == 2:
        return struct.unpack("<f", packed)[0]
    raise ValueError(f"不支持的参数类型码: {type_code}")
