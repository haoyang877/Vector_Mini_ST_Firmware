# 架构边界（5D 通用电机驱动平台 v5）

核对日期：2026-12-16。本文件定义纯 5D 通用电机驱动平台的稳定职责、依赖方向、数据所有权与实时边界；完整技术契约见[5D 通用电机驱动平台架构设计](docs/architecture/motor_platform_v5.md)，编程规范见 [STYLE.md](STYLE.md)。

## 目录职责

| 目录 | 职责 |
| --- | --- |
| `platform/` | 五维正交可复用核心（`boards / mcu / motors / sensors / load / kernel / runtime / commissioning / protocol / include`） |
| `products/` | 声明式产品清单 `product.yaml`、产品级电机/关节预设、链接脚本、Keil 工程与板级 `main` 接线 |
| `shared/` | 与现役 Bootloader 及上位机共用的 CAN-FD 帧/CRC、生产身份页、OTA 邮箱与目标布局契约 |
| `vendor/` | 最小厂商 CMSIS/外设源码与启动汇编（禁止修改为业务代码） |
| `sim/` | PC 真物理 PMSM 闭环仿真与自动化回归（实现与实机相同的 `mcu_hal.h` 符号） |
| `tools/`、`tests/` | 产品代码生成、双芯片交叉构建、9 项离线门禁、产线一键标定 CLI 与单元测试 |
| `docs/` | 架构契约、产线 CLI 指南与硬件原理图/电机曲线 |
| `outputs/` | 忽略的构建、仿真与实机验证证据目录 |

## 依赖铁律（由 `tools/verify.py` Gate 1 强制拦截）

1. **核心零平台宏**：`platform/kernel/`、`platform/runtime/`、`platform/load/` 禁止出现任何 `MCU_`、`BOARD_`、`AT32`、`STM32` 条件编译。
2. **协议完全解耦**：`platform/protocol/` 仅通过 `DriveService` 门面交互，禁止包含 `mcu_hal.h`、`board_spec.h`、`drive_foc.h` 或 `axis_runtime.h`。
3. **严格无环 DAG**：11 份核心契约头全部支持 `-std=c11 -Wall -Wextra -Werror` 独立编译。
4. **单一数据源**：全部 65 项在线参数统一声明于 [params.def](platform/runtime/params.def)，同时驱动固件 `.rodata` 二分表与上位机 CLI。
5. **零堆分配**：全平台静态内存分配，标定/自辨识独占复用 6 KiB `ServiceScratch` 联合体，Page A 标定三表经 Flash XIP 原地查表（0 B RAM）。

## 实时执行域与所有权

- **`FAST_ISR`（20 kHz，优先级 0）**：同步采样 → 传感融合 → 安全硬判 → 齿槽前馈（零除法）→ FOC / 标定激励 → PWM 输出。
- **`CTRL_ISR`（4 kHz `PendSV`，优先级 2）**：唯一推进五态主状态机（`OFF / RUN / CALIBRATE / FAULT / BOOTLOAD`）、广义负载空间速度/OTG/MIT 闭环、双 Notch、4 kHz DOB 碰撞/堵转判定与只读遥测发布。
- **`SERVICE`（主循环，优先级 3）**：关波后标定拟合与 Flash Page A/B 事务、CAN-FD 协议收发、Bus-Off 恢复与看门狗喂狗。
- **Flash 分仓硬边界**：`Page A (0x0801C000, 6 KiB)` 存出厂标定三表（兼容现役 `schema14/OEN3` 只读 XIP）；`Page B1/B2 (0x0801D800 / 0x0801E000)` 存 8B-TLV 用户参数双页；绝不触碰 `0x0801F800` 生产身份页。
