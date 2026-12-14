"""核算 AT32 / STM32G4 APP 静态栈及中断嵌套预算，不连接硬件。"""

import argparse
import json
import re
from pathlib import Path


def check(callgraph: Path, memory_map: Path, board: str = "at32") -> dict:
    """读取当前 ARMCC 产物，结合已审计的前台回调及三级 IRQ 嵌套保守计算。"""
    html = callgraph.read_text(errors="replace")
    functions = {}
    callbacks = []
    fg_leaf_margin = 128 if board == "g431" else 64
    for block in re.split(r"(?=<P><STRONG>)", html):
        name = re.search(r"</a>([^<]+)</STRONG>", block)
        own = re.search(r"Stack size (\d+) bytes", block)
        depth = re.search(r"Max Depth = (\d+)", block)
        if name and own:
            functions[name[1]] = (int(own[1]), int(depth[1]) if depth else int(own[1]))
            if "[Address Reference Count" in block and "IRQHandler" not in name[1]:
                if name[1] not in {"main", "PendSV_Handler"}:
                    if name[1].startswith("Bsp"):
                        limit = fg_leaf_margin if name[1].startswith("BspFlash_") else 64
                        if functions[name[1]][1] > limit:
                            raise ValueError(
                                f"BSP函数指针叶调用超过{limit}B（{name[1]}），需重新审计栈预算"
                            )
                    callbacks.append(functions[name[1]][1])
    if board == "at32":
        # CAN/SysTick同优先级3，PendSV/监督拍同优先级2，ADC优先级0。
        resources = (
            Path(__file__).resolve().parents[2]
            / "firmware/platform/bsp/mcu/at32f456/mcu_resources.h"
        )
        source = resources.read_text(encoding="utf-8")
        expected = {"ADC": 0, "CONTROL": 2, "CAN": 3, "SYSTICK": 3}
        for name, priority in expected.items():
            match = re.search(rf"#define MCU_{name}_IRQ_PRIORITY (\d+)U", source)
            if match is None or int(match[1]) != priority:
                raise ValueError("IRQ优先级变化，需要重新审计嵌套预算")
        interrupts = [
            max(functions["CAN1_RX_IRQHandler"][1], functions["SysTick_Handler"][1]),
            max(functions["PendSV_Handler"][1], functions["TMR6_DAC_GLOBAL_IRQHandler"][1]),
            functions["ADC1_2_IRQHandler"][1],
        ]
    else:
        # STM32G431：CAN/SysTick 最低优先级，TIM7 监督/外环中优先级，ADC1_2 最高优先级。
        interrupts = [
            max(functions["FDCAN1_IT0_IRQHandler"][1], functions["SysTick_Handler"][1]),
            functions["TIM7_IRQHandler"][1],
            functions["ADC1_2_IRQHandler"][1],
        ]
    # 协议分发经 app_handler 进入应用命令，必要时再经二级回调进入硬件自检；另预留叶函数指针余量。
    dispatch = functions.get("handle_command", functions["Protocol_Process"])[1]
    protocol = sum(functions[name][0] for name in ("main", "App_Process")) + dispatch
    secondary = (
        functions["AppHardwareCheck_Handle"][1] if "AppHardwareCheck_Handle" in functions else 0
    )
    foreground = max(functions["main"][1], protocol + max(callbacks) + secondary + fg_leaf_margin)
    # 每层额外64B覆盖功率等叶级指针调用；每层112B含FP扩展硬件帧和对齐。
    # 另留256B覆盖汇编运行库及终止故障入口，不能将链接器Unknown项解释为零。
    required = foreground + sum(interrupts) + 3 * (64 + 112) + 256
    text = memory_map.read_text(errors="replace")
    allocated = re.search(
        r"(?:Stack_Mem\s+0x[0-9a-f]+\s+Data|STACK\s+0x[0-9a-f]+\s+Section)\s+(\d+)", text
    )
    if allocated is None:
        raise ValueError("MAP缺少APP栈边界")
    capacity = int(allocated[1])
    result = dict(
        board=board,
        foreground=foreground,
        interrupt_depths=interrupts,
        exception_frames=336,
        indirect_leaves=192,
        assembly_fault_margin=256,
        required=required,
        allocated=capacity,
        margin=capacity - required,
        hardware_measured=False,
    )
    if required > capacity:
        raise ValueError(f"APP栈预算超限：{result}")
    return result


def main() -> int:
    """拒绝无法满足既定中断/回调预算的构建，并保留可复查证据。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=("at32", "g431"), default="at32")
    parser.add_argument("--callgraph", type=Path, required=True)
    parser.add_argument("--map", dest="memory_map", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = check(args.callgraph, args.memory_map, args.board)
    args.out.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(
        f"APP stack ({args.board}): {result['required']} / {result['allocated']} B; "
        f"margin {result['margin']} B"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
