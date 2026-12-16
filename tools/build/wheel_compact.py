"""用 Arm Compiler 6 缩小前台模块，与 AC5 快环一起链接到原车 APP 分区。"""

import argparse
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path


def build(project: Path, uv4: Path) -> None:
    target = ET.parse(project).find("./Targets/Target")
    common = target.find("TargetOption/TargetCommonOption")
    controls = target.find("TargetOption/TargetArmAds/Cads/VariousControls")
    group = target.find("Groups/Group[GroupName='Wheel compact']")
    if group is None:
        raise ValueError("missing compact APP source group")
    base = project.resolve().parent
    output = (base / common.findtext("OutputDirectory")).resolve()
    output.mkdir(parents=True, exist_ok=True)
    tools = uv4.resolve().parents[1] / "ARM/ARMCLANG/bin"
    sources = [base / f.text for f in group.findall("Files/File/FilePath") if f.text.endswith(".c")]
    definitions = controls.findtext("Define").split(",")
    includes = controls.findtext("IncludePath").split(";")
    flags = [
        "--target=arm-arm-none-eabi",
        "-mcpu=cortex-m4",
        "-mfloat-abi=hard",
        "-mfpu=fpv4-sp-d16",
        "-fshort-enums",
        "-fshort-wchar",
        "-ffp-contract=off",
        "-ffunction-sections",
        "-fdata-sections",
        "-Oz",
        "-g",
        "-std=c99",
        "-Werror",
        "-DFIRMWARE_TARGET_AT32_OFF",
        "-include",
        "../../../firmware/config/board_config.h",
        *["-D" + item for item in definitions if item],
        *["-I" + item for item in includes if item],
    ]
    # 只在全部对象成功时替换库。相对路径兼容含中文的工作目录。
    with tempfile.TemporaryDirectory(dir=output) as temporary:
        work = Path(common.findtext("OutputDirectory")) / Path(temporary).name
        objects = []
        for src in sources:
            obj = work / (src.stem + ".o")
            subprocess.run(
                [tools / "armclang", *flags, "-c", src.relative_to(base), "-o", obj],
                cwd=base,
                check=True,
            )
            objects.append(obj)
        archive = work / "wheel_compact.lib"
        subprocess.run([tools / "armar", "--create", "-r", archive, *objects], cwd=base, check=True)
        (base / archive).replace(output / archive.name)
    print(f"Wheel APP: {len(sources)} modules built with Arm Compiler 6")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project", type=Path)
    parser.add_argument("uv4", type=Path)
    args = parser.parse_args()
    try:
        build(args.project, args.uv4)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        print(error, file=sys.stderr)
        raise SystemExit(3) from error
