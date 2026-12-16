# YG-ESC v5 Agent Guide

本文件定义纯 5D 通用电机驱动平台工作入口与执行流程，编程细则见 [STYLE.md](STYLE.md)，架构边界见 [ARCHITECTURE.md](ARCHITECTURE.md)。

## 规则与文档入口

- [README.md](README.md)：目录地图、Keil 工作区（`YG-ESC-V5.uvmpw`）与常用命令。
- [ARCHITECTURE.md](ARCHITECTURE.md)：目录职责、依赖铁律与三域实时边界。
- [5D 平台架构设计](docs/architecture/motor_platform_v5.md)：参数分仓、标定算法、齿槽补偿与协议契约。
- [5D 产线 CLI 指南](docs/guides/commission_cli.md)：离线构建、门禁与实机标定/验收安全规范。
- [STYLE.md](STYLE.md)：命名、格式、中文注释与拆分规范。

## 执行流程

1. 先确认当前分支、工作树状态与受影响模块边界，不修改 `vendor/` 第三方源码。
2. 修改 `product.yaml` 后必须运行 `tools/gen_product.py` 同步对应产品的 `generated_product_config.h`。
3. 变更完成后运行一键全量离线门禁：`python tools/verify.py`（全 9 项检查，零硬件接触，证据输出至 `outputs/verify_summary.json`）。
4. 涉及 Keil 工程、链接脚本或芯片 HAL 时，额外执行 `UV4.exe` 验证目标 `0 Error(s), 0 Warning(s)`。
5. 跟踪文件绝不写入绝对工作站路径、COM 端口号、探针序列号或凭据；所有编译与实机报告归 `outputs/`。
6. 任何会令电机转动的台架命令必须显式确认安全并传入 `--confirm-motion-safe`；测试结束确保关波断电。
