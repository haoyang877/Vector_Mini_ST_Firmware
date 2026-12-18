# 架构边界（5D 通用电机驱动平台 v5）

核对日期：2026-12-18。本文件定义纯 5D 通用电机驱动平台的稳定分层、依赖方向、数据所有权与实时边界；完整技术契约见[5D 通用电机驱动平台架构设计](docs/architecture/motor_platform_v5.md)，编程规范见 [STYLE.md](STYLE.md)。

## 严格 5 层目录架构与兼容隔离层

| 层级 | 目录 | 职责 |
| --- | --- | --- |
| **Layer 0 · 基础原语** | `platform/base/` | 零上层依赖的通用类型与编译期特性开关集中定义（`platform_config.h`）、编译器段属性宏（`PLAT_FAST_FUNC`/`PLAT_COLD_FUNC`）、临界区宏（`critical_section.h`）、无表快速数学/CRC/饱和函数（`math_fast`）与零拷贝小端字节编解码器（`byte_codec.h`） |
| **Layer 1 · 硬件与功率板** | `platform/mcu/`、`platform/boards/` | 芯片级外设 HAL 按实时功率、CAN-FD 与 Flash 对称三拆（`at32f456` / `stm32g431` 均为 `mcu_<chip>_{power,can,flash}.c`，仅 `power` 进热路径优化）与功率板物理硬限/采样换算（`yg_esc_v1` / `mini_g431_v1`） |
| **Layer 2 · 物理与控制核心** | `platform/motors/`、`platform/load/`、`platform/sensors/`、`platform/kernel/`、`platform/commissioning/` | 电机模型、广义负载与 Notch/DOB、多传感融合与 XIP LUT、拆分为纯 FOC 电流环（`drive_foc`）+ 独立磁链观测器与 I/F 启停（`flux_observer`）+ 通用运动控制（`motion_ctrl`）+ 周期 MIT 控制器（`cyclic_mit_ctrl`）+ 安全保护（`safety_guard`）的控制内核，以及按算法域六拆并由互斥任务联合体隔离状态的离线整定引擎（`commissioning_runner` / `ident_plant` / `calib_rotor` / `calib_dual_output` / `calib_cogging` / `calib_hw_check`，单编产品 0 B 裁剪双编标定）；**全部零 `AxisRuntime` 反向依赖** |
| **Layer 3 · 运行时编排** | `platform/runtime/` | 三域单写者轴状态机按热/冷域拆分为 `axis_runtime`（20 kHz/4 kHz 热路径）与 `axis_service`（`-Oz` 初始化/持久化/标定提交服务域）、单一数据源参数分仓（`params.def` + `param_store`）、片上录波与自动故障黑匣子（`diag_scope`）、4 kHz 周期同步流（`cyclic_stream`） |
| **Layer 4 · 协议、兼容与装配** | `platform/protocol/`、`compat/yg_legacy/`、`products/` | 仅通过 `DriveService` 门面交互的协议层（`proto_yg_ext` / `proto_yg_cyclic` / `proto_yg_v2` / `proto_mit_can`）；历史兼容隔离层（`legacy_schema14_layout.h` / `legacy_schema14_xip` / `proto_yg_legacy` + `proto_yg_legacy_param_job`，未启用产品 0 B 编译）；公共轴服务绑定（`products/common/drive_service_bind`）、声明式产品装配与预算 `product.yaml`、关节预设、链接脚本、Keil 工程与 `main` |
| **共享、厂商与验证** | `shared/`、`vendor/`、`sim/`、`tools/`、`tests/`、`.github/` | Bootloader/主机共享 CAN-FD 帧/CRC/黄金向量（`golden_vectors.json`）/身份页/邮箱契约；最小厂商 CMSIS/外设源码；PC 真物理闭环仿真（UBSan/ASan）；`armclang_build.py`、`esc_sdk/` 公共上位机 SDK、9 项门禁 `verify.py`、发布流水线 `release.py`、GitHub CI 与单元测试 |

## 依赖铁律（由 `tools/verify.py` Gate 1/5/6 强制拦截）

1. **核心零平台宏**：`platform/base/`、`platform/kernel/`、`platform/runtime/`、`platform/load/` 禁止出现任何 `MCU_`、`BOARD_`、`AT32`、`STM32` 条件编译。
2. **平台核心零历史兼容宏**：整个 `platform/` 全部目录禁止出现 `CFG_ENABLE_LEGACY_*`；控制能力均以语义化开关（如 `CFG_ENABLE_DIRECT_DRIVE_HOLD`、`CFG_ENABLE_CYCLIC_STREAM`）裁剪，历史格式与旧主机兼容彻底隔离在 `compat/yg_legacy/`（未勾选时由头文件零字节 `static inline` 空桩折叠）。
3. **协议完全解耦与结果码隔离**：`platform/protocol/` 仅通过 `DriveService` 门面交互，禁止包含 `mcu_hal.h`、`board_spec.h`、`drive_foc.h` 或 `axis_runtime.h`；运行层严禁硬编码协议线结果码，须返回语义枚举（如 `CyclicCtrlResult`）由协议层统一映射。
4. **全仓严格无环 DAG、核心零 `#if`、严苛警告与工程同步**：Gate 1 扫描全仓 `.h/.c`（当前 81 份源文件）强制执行严格层间依赖矩阵（0 反向依赖、0 循环依赖）、全仓 110 文件零 `goto` 与 **8 条核心控制主路径函数零 `#if` 条件编译**（统一通过 `platform_config.h` 常量与头文件零字节空桩折叠），校验 2 份 `shared/targets/*.{h,json}` 目标契约与 4 个 Keil `.uvprojx` 目标（源码/头路径/热路径优化）100% 同步，并对 27 份核心契约头文件逐一执行 `-std=c11 -Wall -Wextra -Wdouble-promotion -Wshadow -Wundef -Werror` 独立编译；Gate 3 启用 UBSan（Linux CI 启用 ASan+UBSan）杜绝未定义行为。
5. **零软浮点膨胀污染与声明式预算**：Gate 5/6 从各产品 `product.yaml` 读取 `budgets:` 强制校验 ROM、高速 RAM、SRAM 与静态最大栈深，并检查链接 `.map` 严禁意外链接 `__aeabi_dadd` / `__aeabi_dmul` / `__aeabi_ddiv` / `llround` / `lroundf`。
6. **单一数据源（SSOT）**：全部 **71 项**在线参数统一声明于 [params.def](platform/runtime/params.def)（自动派生 `ParamId` 枚举），现役 `schema14/OEN3` 字节偏移统一声明于 [legacy_schema14_layout.h](compat/yg_legacy/legacy_schema14_layout.h)，跨语言 CAN-FD 黄金向量统一声明于 [golden_vectors.json](shared/protocol/golden_vectors.json)。
7. **零堆分配**：全平台静态内存分配，标定/自辨识与片上高速示波器互斥独占复用 6 KiB `ServiceScratch` 联合体，Page A 标定三表经 Flash XIP 原地查表（0 B RAM）。

## 实时执行域与所有权

- **`FAST_ISR`（默认 20 kHz，支持配置至 30 kHz，优先级 0）**：波峰居中 14-bit 同步采样与三下桥抛弃相排除 KCL 重构 → 关波静止态零偏温漂慢追踪 → 全 21-bit 无漂移多圈追踪与 20 kHz 模型辅助三阶 ESO / 二阶巴特沃斯 PLL 统一传感融合 → 安全硬判 → 齿槽前馈（零除法）→ FOC（P/I 同源 0.25 拍在途电压 Smith 预测、离散复矢量 PI、比例缩放电压圆防饱和、瞬时 `Vbus` 纹波解耦、超前同步帧死区补偿、混合 SVPWM→平底 `DPWM_MIN` 保相位过调制、无泄放两级母线泵升钳位）或标定激励 → 原子预装载 PWM 输出与下一拍 SPI+DMA 异步预触发。
- **`CTRL_ISR`（4 kHz / 5 kHz `PendSV`，优先级 2）**：唯一推进五态主状态机（`OFF / RUN / CALIBRATE / FAULT / BOOTLOAD`）、4 kHz 周期同步点队列（`CyclicStream`）、广义负载空间速度（条件积分防饱和）/OTG/MIT 闭环、双 Notch、4 kHz DOB 碰撞/堵转判定、只读遥测发布与上电自动武装的故障前触发黑匣子（`SCOPE_TRIG_ON_FAULT`，自动冻结故障前 32 ms 波形）。
- **`SERVICE`（主循环，优先级 3）**：关波后标定拟合与 Flash Page A/B 事务、CAN-FD 协议收发（含单 PTB 防丢包软件 TX 队列）、Bus-Off 恢复与看门狗喂狗。
- **Flash 分仓硬边界**：`Page A (0x0801C000, 6 KiB)` 存出厂标定三表（兼容现役 `schema14/OEN3` 只读 XIP）；`Page B1/B2 (0x0801D800 / 0x0801E000)` 存 8B-TLV 用户参数双页；绝不触碰 `0x0801F800` 生产身份页。
