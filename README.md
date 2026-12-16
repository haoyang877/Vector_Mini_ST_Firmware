# YG-ESC v5 — 5D 通用电机驱动平台

<img src="./docs/assets/project/logo.png" width="600"/>

面向永磁同步电机（PMSM）与机器人关节/直线模组的 **5D 正交通用电机驱动平台**，核心源码（控制、负载动力学、传感融合、参数分仓、自辨识标定与可插拔协议）零 `#if MCU/BOARD` 条件编译，已原生支持 **AT32F456** 与 **STM32G431** 双芯片。

## 顶层目录结构

```text
YG-ESC-V5.uvmpw      # 统一 Keil MDK 多工程工作区（含 AT32F456 与 STM32G431）
platform/            # 5D 正交核心：boards / mcu / motors / sensors / load / kernel / runtime / commissioning / protocol
products/            # 声明式产品装配（product.yaml、预设、链接脚本、Keil AC6 双目标工程、main）
shared/              # 跨 APP/Loader/主机共享契约：CAN-FD 帧/CRC、身份页、OTA 邮箱、目标布局
vendor/              # 最小厂商 CMSIS/外设源码与启动汇编（AT32F45x 11 驱动；STM32G4 纯 CMSIS 0 HAL）
sim/                 # PC 真物理 PMSM 闭环仿真（11+2 项全平台回归）
tools/               # 生成器、双芯片构建器、一站式 9 项门禁 verify.py、产线 CLI 与 CAN-FD OTA 工具
tests/               # 离线 Python 单元测试
docs/                # 5D 架构契约、产线 CLI 手册与硬件原理图/电机曲线
outputs/             # git 忽略目录：构建产物、OTA 升级包与验收报告
```

## 快速入口

### Keil MDK 工程（AC6 `-Oz` + MicroLIB）

直接打开根目录工作区 **[YG-ESC-V5.uvmpw](YG-ESC-V5.uvmpw)**，或单独打开对应产品工程：

| 芯片 / 产品 | 工程入口 | 链接目标 | 链接基址 |
| --- | --- | --- | --- |
| AT32F456 · 机器人关节 | [ESC-V5-AT32F456.uvprojx](products/yg_robot_v1_at32/ESC-V5-AT32F456.uvprojx) | `Standalone` / `LoaderApp` | `0x08000000` / `0x08004000` |
| STM32G431 · Vector Mini | [ESC-V5-STM32G431.uvprojx](products/vector_mini_g431/ESC-V5-STM32G431.uvprojx) | `Standalone` / `LoaderApp` | `0x08000000` / `0x08004000` |

### 命令行一键构建与 9 项离线验证

```powershell
# 运行全部 9 项离线门禁（架构边界/11头DAG/生成器/PC仿真/ARMClang/AT32+G431双芯片构建与OTA校验/单测/Ruff/文档）
uv run python tools/verify.py

# 单独构建 AT32F456 或 STM32G431 双目标并验证官方 Loader OTA 包
uv run python tools/build_at32f456.py
uv run python tools/build_stm32g431.py

# 离线查看 65 项 5D 参数字典与产线 CLI 仿真自检
uv run python tools/commission_cli.py params list
uv run python tools/commission_cli.py check-offline
```

## 文档导航

- 架构与模块边界：[ARCHITECTURE.md](ARCHITECTURE.md) · [5D 通用平台架构设计](docs/architecture/motor_platform_v5.md)
- 构建与产线一键标定 CLI：[5D 产线 CLI 指南](docs/guides/commission_cli.md)
- 硬件原理图与电机参数：[硬件设计输入](docs/hardware/README.md)
- 编程规范与协作入口：[STYLE.md](STYLE.md) · [AGENTS.md](AGENTS.md)
