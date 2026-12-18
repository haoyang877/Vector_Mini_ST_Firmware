# YG-ESC v5 — 5D 通用电机驱动平台

<img src="./docs/assets/project/logo.png" width="600"/>

面向永磁同步电机（PMSM）与机器人关节/直线模组的 **5D 正交通用电机驱动平台**（当前版本 **`v2.0.2`**）。核心源码采用严格 **5 层无环 DAG + 历史兼容隔离层** 设计，核心控制与运行时零 `#if MCU/BOARD`、零 `CFG_ENABLE_LEGACY_*` 侵入，已原生支持 **AT32F456** 与 **STM32G431** 双芯片。

## 顶层目录结构

```text
YG-ESC-V5.uvmpw      # 统一 Keil MDK 多工程工作区（含 AT32F456 与 STM32G431）
platform/            # 5 层无环通用核心：base / mcu / boards / motors / sensors / load / kernel / commissioning / runtime / protocol
compat/              # 历史兼容隔离层：compat/yg_legacy（schema14/OEN3 只读 XIP 与 5 号机 Route A 协议，未勾选产品 0 B 编译）
products/            # 声明式产品装配（product.yaml 含预算、common 通用绑定、预设、链接脚本、Keil AC6 工程、main）
shared/              # 跨 APP/Loader/主机共享契约：CAN-FD 帧/CRC/黄金向量、身份页、OTA 邮箱、目标布局
vendor/              # 最小厂商 CMSIS/外设源码与启动汇编（AT32F45x 11 驱动；STM32G4 纯 CMSIS 0 HAL）
sim/                 # PC 真物理 PMSM 闭环仿真（22 项全平台 + Mini G431 + 7 段 YG 扩展 CAN-FD，含 UBSan/ASan）
tools/               # 生成器、公共构建引擎、双芯片构建、9 项门禁 verify.py、发布流水线 release.py、esc_sdk/、CLI 与 Servo Studio
tests/               # 离线 Python 单元测试（25 项，含黄金向量与发布清单单测）
docs/                # 5D 架构契约、产线 CLI 手册与硬件原理图/电机曲线
outputs/             # git 忽略目录：构建产物、OTA 升级包与验收报告
```

## 快速入口

### Keil MDK 工程（AC6 `-Oz` + 热路径 `-O2/-Os` + MicroLIB）

直接打开根目录工作区 **[YG-ESC-V5.uvmpw](YG-ESC-V5.uvmpw)**，或单独打开对应产品工程：

| 芯片 / 产品 | 工程入口 | 链接目标 | 链接基址 |
| --- | --- | --- | --- |
| AT32F456 · 机器人关节 | [ESC-V5-AT32F456.uvprojx](products/yg_robot_v1_at32/ESC-V5-AT32F456.uvprojx) | `Standalone` / `LoaderApp` | `0x08000000` / `0x08004000` |
| STM32G431 · Vector Mini | [ESC-V5-STM32G431.uvprojx](products/vector_mini_g431/ESC-V5-STM32G431.uvprojx) | `Standalone` / `LoaderApp` | `0x08000000` / `0x08004000` |

### 命令行一键构建与 9 项离线验证

```powershell
# 运行全部 9 项离线门禁（5层DAG/27头严苛警告/8核心主路径零#if/工程与契约同步/22项UBSan仿真/双MCU声明式预算与OTA/25单测/Ruff/文档）
python tools/verify.py

# 干净工作树生成离线发布清单与基线增量审计（支持 --baseline <旧清单>）
python tools/release.py

# 单独构建 AT32F456 或 STM32G431 双目标并验证官方 Loader OTA 包
python tools/build_at32f456.py
python tools/build_stm32g431.py

# 离线查看 71 项 5D 参数字典与产线 CLI 仿真自检
python tools/commission_cli.py params list
python tools/commission_cli.py check-offline
```

## 文档导航

- 架构与分层边界：[ARCHITECTURE.md](ARCHITECTURE.md) · [5D 通用平台架构设计](docs/architecture/motor_platform_v5.md)
- 构建与产线一键标定 CLI：[5D 产线 CLI 指南](docs/guides/commission_cli.md)
- 硬件原理图与电机参数：[硬件设计输入](docs/hardware/README.md)
- 编程规范与协作入口：[STYLE.md](STYLE.md) · [AGENTS.md](AGENTS.md)
