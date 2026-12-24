# 5D 通用电机驱动平台架构设计（v5 · `v2.0.2` 基线）

核对日期：2026-12-21。本页维护 `platform/`、`compat/`、`products/`、`sim/` 与 `tools/` 的 5D 通用电机驱动平台稳定架构契约。

## 严格 5 层单向无环 DAG 与历史兼容隔离

平台在五维正交领域模型（功率板 / 芯片 / 电机本体 / 多传感 / 机械负载）的基础上，强制执行 **Layer 0 → Layer 4 严格无环分层 + `compat/` 独立历史兼容隔离层**。所有跨层 `#include`、8 条核心控制主路径零 `#if`、目标契约同步、Keil `.uvprojx` 同步及 20 kHz 热点反汇编自动门禁（`HotAudit`）均由 [verify.py](../../tools/verify.py) Gate 1/5/6 与 32 份核心头严苛编译实时护航：

```mermaid
flowchart TD
    PROD["Layer 4: products 产品装配与预设"] --> RT["Layer 3: platform/runtime 轴运行时 / 参数 / 录波 / 周期流"]
    PROD --> PROTO["Layer 4: platform/protocol 可插拔协议与周期编解码"]
    PROD --> MCU["Layer 1: platform/mcu 芯片级 HAL"]
    PROTO --> SVC["DriveService 门面契约"]
    PROTO --> COMPAT["Compat: compat/yg_legacy 历史协议与 schema14 XIP"]
    COMPAT --> SVC
    COMPAT --> RT
    SVC --> RT
    RT --> COMPAT
    RT --> KERN["Layer 2: platform/kernel FOC / 运动控制 / 安全保护"]
    RT --> COMM["Layer 2: platform/commissioning 调度 / 辨识 / 标定"]
    RT --> LOAD["Layer 2: platform/load 负载模型 / Notch / DOB"]
    RT --> SENS["Layer 2: platform/sensors 多传感融合与 XIP LUT"]
    RT --> MOT["Layer 2: platform/motors 电机本体模型"]
    RT --> BRD["Layer 1: platform/boards 功率板物理换算"]
    RT --> MCU
    KERN --> LOAD
    KERN --> SENS
    KERN --> MOT
    KERN --> BRD
    COMM --> LOAD
    COMM --> SENS
    COMM --> MOT
    SENS --> MCU
    BRD --> MCU
    KERN --> BASE["Layer 0: platform/base 类型 / 临界区 / MathFast / ByteCodec"]
    COMM --> BASE
    RT --> BASE
    PROTO --> BASE
    MCU --> BASE
```

| 层级 / 目录 | 核心模块与职责 | 严禁拥有的职责 |
| --- | --- | --- |
| **Layer 0** `platform/base/` | `platform_config.h`（编译期特性开关集中定义，供核心主路径常规 `if` 死代码消除替代散落 `#if`）、`platform_types.h`（统一 `PLAT_FAST_FUNC`/`PLAT_COLD_FUNC`/`PLAT_MINSIZE_FUNC` 段属性）、`critical_section.h`、`math_fast.{h,c}`（内联零分支 `MathFast_ClampFast`/`MathFast_ClampSymFast`、定周期 `Atan2`/`SinCosQ15`/`Crc32`/`SatI16/U16`）、`byte_codec.h`（C11 小端 `memcpy` 快速路径零开销读写游标） | 任何上层业务、MCU 寄存器或产品配置依赖 |
| **Layer 1** `platform/mcu/` | 芯片级 HAL 按职责对称三拆（`at32f456` 与 `stm32g431` 均分为 `mcu_<chip>_power.c` 功率/定时/ADC/SPI 热路径，含波峰对称居中采样窗、AT32F456 `ADC1+ADC2` 同源并行抢占 4x 过采样（`Ia/Ib` 零时刻差 + 三相窗 `3.33 µs` + 输出霍尔 4x 降噪）、STM32G431 `ADC2` 4x 14-bit 完整精度过采样与 `UDIS`/`ovfen` 原子预装载四舍五入三相 PWM 更新；`mcu_<chip>_can.c` CAN-FD 驱动；`mcu_<chip>_flash.c` Flash/复位/UID/邮箱冷路径） | 物理单位换算、控制算法与业务状态 |
| **Layer 1** `platform/boards/` | 功率板物理硬顶（电流/电压/温度红线）、采样换算（含三下桥高占空比抛弃相踩轨排除 + 零取模 KCL 精确重构）、零偏采集与热保护映射（`yg_esc_v1`、`mini_g431_v1`） | 控制律、状态机、协议与 MCU 寄存器细节 |
| **Layer 2** `platform/motors/` | 电机电磁本体（极对数、Rs/Ld/Lq、磁链、反电势常数、电感倒数预计算与自动整定电流环 PI） | 减速机/负载参数与功率板硬件细节 |
| **Layer 2** `platform/sensors/` | 按硬件前端与纯数学观测器两拆（内部契约 `sensor_internal.h`）：`encoder_frontend.c`（SPI 绝对编 `MT6835` 全 21-bit CRC-8 `0x07` + `TLE5012B` 4 字节 `AVAL+SafetyWord` SAE-J1850 CRC-8 `0x1D` 与 `STAT_ERR/ACC/ANG` 活性低校验，双 16 B SRAM 半字节表零等待 / ABZ+Z / 120° 霍尔 / 线性霍尔帧解析与 XIP 三表插值）；`sensor_fusion.c`（纯数学 32-bit 零漂多圈追踪、零 `memset` 快环、零分支统一 20 kHz 模型辅助三阶 ESO / 二阶巴特沃斯 PLL 测速与双编锁定监护） | 功率输出、协议解包与 Flash 擦写 |
| **Layer 2** `platform/load/` | 广义传动（旋转 `rad/N·m` 或直线 `m/N`）、等效惯量/阻尼/库仑摩擦/重力前馈、统一双二阶 Notch/LPF（`biquad_filter`）与统一负载扰动/碰撞/堵转模块（`load_dob`，支持 4 kHz Luenberger DOB 或 20 kHz ESO-LADRC 扰动加速度前馈补偿） | 电流环与硬件采样 |
| **Layer 2** `platform/kernel/` | FOC 按主核与调制/包络两拆（内部契约 `foc_internal.h`）：`drive_foc.c`（全文件零 `#if` 纯电流环主核：预计算 `DriveFoc_Configure`、Clarke/Park、0.25 拍 Smith 预测复矢量 PI、1.5 拍+延迟超前旋转与单步 Newton-Raphson 零除法母线归一化）与 `foc_modulation.c`（混合 SVPWM/平底 `DPWM_MIN`/保相位过调制、超前同步帧死区补偿、比例缩放电压圆防饱和、IPM MTPA/弱磁、无泄放母线泵升钳位与标定双相发波）；运动控制按规划器与控制器两拆（内部契约 `motion_internal.h`）：`motion_otg.c`（纯数学三阶 S 曲线轨迹规划与缺流制动）与 `motion_ctrl.c`（广义出力上限、统一单点 2-DOF 速度 PI/IP（`0x0415` 零高速积分偏置前置参考滤波）、位置串级/直驱 HOLD/MIT 阻抗与逆传动滤波链）；独立无感磁链观测器与 I/F 启停 `flux_observer`；4 kHz 周期 MIT 控制器 `cyclic_mit_ctrl`（`0.095°` 稳态死区，电流输出经 `LoadFilterBank` 共享负载陷波器无缝承接 `mode=3`，未启用 0 B 裁剪）；`safety_guard` 与 64 B 首因黑匣子 | 反向依赖 `axis_runtime.h`、MCU/板级分支、通信协议或 `CFG_ENABLE_LEGACY_*` |
| **Layer 2** `platform/commissioning/` | 离线整定引擎按职责六拆并采用互斥任务 `union` 隔离状态：`commissioning_runner.c`（统一 4 寄存器 `CommissioningFastInput` 调度与共用原语）、`ident_plant.c`（`ID_RL`/`ID_FLUX_PP`/无偏工具变量回归 `ID_LOAD`）、`calib_rotor.c`（电零位与无感转子 LUT）、`calib_dual_output.c`（双编输出 LUT，单编产品 0 B 裁剪）、`calib_cogging.c`（512 点齿槽 LUT）、`calib_hw_check.c`（首板自检） | 直接操作 PWM/Flash 寄存器、跨任务借用临时字段或反向依赖 `axis_runtime.h` |
| **Layer 3** `platform/runtime/` | 三域物理隔离：`axis_fast_isr.c`（纯 20 kHz 硬实时 ISR，零 `#if`、`pwm_hw_enabled` 缓存、只读命令快照与零拷贝齿槽前馈）、`axis_runtime.c`（4 kHz 控制外环与唯一五态机，`-Oz` 驻留 Flash 零占 `ER_FAST`/`ER_CCM`）、`axis_service.c`（前台冷服务域：初始化、参数/预设装载、标定后处理与 Flash 提交）；`param_store` + `params.def`（单一数据源 72 项参数与 Flash A/B 分仓）；`diag_scope`（DWT 周期诊断、片上录波与自动故障黑匣子）；`cyclic_stream`（4 kHz 周期同步点队列与 15 ms 缺流保护） | 具体协议帧格式、产品预设数值与 `CFG_ENABLE_LEGACY_*` 宏 |
| **Layer 4** `platform/protocol/` | 仅经 `DriveService` 门面交互的可插拔总线协议：`proto_yg_ext.c`（CAN-FD 非阻塞 TX 队列、线协议映射与总路由）、`proto_yg_v5_handlers.c`（v5 原生 5D 信息/运动/参数/诊断/示波器/标定单层路由处理器）、`proto_yg_cyclic.c`（Type 200~204 4 kHz 周期同步流编解码）、`proto_yg_v2.c`、`proto_mit_can.c` | 直接包含 `mcu_hal.h`、`board_spec.h`、`drive_foc.h` 或 `axis_runtime.h` |
| **Compat** `compat/yg_legacy/` | 历史产品兼容隔离区：`legacy_schema14_layout.h`（现役 4,372 B 偏移单一真相源）、`legacy_schema14_xip.{h,c}`（只读 XIP 标定/种子/坐标 CRC32 导入）、`proto_yg_legacy.{h,c}`（5 号机现役 Route A 运动租约/20B 控制/45B 反馈）与 `proto_yg_legacy_param_job.c`（参数目录 v1 `120~125` 与标定票据 `160~162`）；未勾选产品经头文件空桩实现 0 B 编译裁剪 | 反向污染 `platform/kernel/`、`platform/commissioning/` 或强行写入老设备 Page A |
| **Layer 4** `products/` | 公共 `DriveService_BindAxes` 装配器（`products/common/`）、声明式清单与资源预算 `product.yaml`、产品级关节/电机预设、链接脚本 `.sct`、Keil AC6 工程与板级 `main` 装配 | 重复实现平台算法、`svc_*` 胶水或参数校验 |

## 执行上下文、五态机与双芯片资源预算（`v2.0.2`）

- **三类执行上下文**：
  1. **快环 `FAST_ISR`（20 kHz，`ADC1_2_IRQHandler`，优先级 0）**：波峰对称居中同步采集 14-bit 相电流/母线/编码器 → 三下桥高占空比抛弃相排除与 KCL 重构 → 关波静止态运放零偏温漂慢追踪 → 观测器与 `SensorFusion` → `Safety_EvalFast` → 齿槽前馈叠加与 `DriveFoc_StepFast`（离散复矢量 PI + 饱和跨轴防积分饱和、瞬时限幅 `Vbus` 前馈、超前同步帧死区补偿、混合 SVPWM→平底 `DPWM_MIN` 保相位过调制、无泄放两级母线泵升钳位）或 `Commissioning_StepFast` → 先写占空比再开桥臂的原子预装载 PWM 输出，并异步预触发下一拍 SPI+DMA；全程 O(1) 零除法，热路径函数驻留零等待高速 SRAM。
  2. **外环 `CTRL_ISR`（4 kHz，`PendSV_Handler`，优先级 2）**：原子切换五维参数快照、推进唯一五态主状态机（`OFF / RUN / CALIBRATE / FAULT / BOOTLOAD`）、执行 `CyclicStream` 4 kHz 同步点队列插值/缺流保护与广义负载空间速度/OTG/MIT 控制律、双 Notch 陷波与 DOB 扰动/碰撞/堵转判定，发布只读 `AxisTelemetry` 快照并推进默认武装的 `SCOPE_TRIG_ON_FAULT` 故障前触发黑匣子。
  3. **前台 `SERVICE`（主循环，CAN/SysTick 优先级 3）**：运行 `Axis_ServicePoll`（关波后标定拟合与 Flash Page A/B 落盘、OTA 邮箱交接）、`Protocol_Poll`（含软件 TX 队列防 AT32 单 PTB 丢包）与 CAN Bus-Off 恢复。
- **双芯片公共构建引擎**：[armclang_build.py](../../tools/armclang_build.py) 统一封装 Keil AC6 编译、链接、`.map/.htm` 解析与官方 Loader OTA 离线打包校验，[build_at32f456.py](../../tools/build_at32f456.py) 与 [build_stm32g431.py](../../tools/build_stm32g431.py) 仅为声明式目标配置。仅 20 kHz 热路径相关模块（`mcu_*_power`、`board_*`、`math_fast`、`encoder_frontend`、`sensor_fusion`、`drive_foc`、`foc_modulation`、`safety_guard`、`axis_fast_isr` 及带 `-Oz` 函数属性的 `axis_runtime`）按 `-O2/-Os -flto` 链接，且仅 `PLAT_FAST_FUNC` 函数进入 `ER_FAST`/`ER_CCM`；4 kHz 外环与冷服务、CAN/Flash 驱动、标定、协议与兼容模块驻留 Flash 压缩 ROM 并保持静态最大栈深精确可审计。
- **AT32F456 `yg_robot_v1_at32` 实测预算（`v2.0.2 / 0x00020002`，`CRC32=0xA770EB17`，预算声明于 [product.yaml](../../products/yg_robot_v1_at32/product.yaml)）**：
  - `Standalone`（`0x08000000`）与 `LoaderApp`（`0x08004000`，物理槽位 96 KiB，软门禁 `<= 76,000 B`）：实测 **`75,568 B / 75,712 B`**（软门禁余 `288 B`，物理槽余 `22,592 B`）；
  - 高速 SRAM `ER_FAST`（仅保留 20 kHz 硬实时快环，`Axis_ControlTickOuter` 与 4 kHz 周期流已迁回 Flash）：实测 **`8,464 B <= 12,288 B`**（空余 **`3,824 B`**）；
  - 总 SRAM：**`23,824 B <= 32,768 B`**；静态最大栈深：**`1,624 B <= 2,048 B`**；`HotAudit` 通过（零 `BL MathFast_Clamp` / 零 Flash `memclr/memcpy` / 零软浮点）；
  - 实机 180 MHz DWT（5 号机 Yaw 40:1 真实头载）：20 kHz 快环均值 **`16.95~17.12 µs`**（较重构前 `19.86~20.14 µs` 提速 **`-14.7%~-15.0%`**，每拍省 `543` 周期），峰值 **`22.68 µs (45.4%)`**，4 kHz 外环 `22.49 µs / 0 overrun`；
  - 6 关节产品预设位于 [joint_presets.c](../../products/yg_robot_v1_at32/joint_presets.c)：`0x03/0x04` 左右轮（HT8115-4 直驱）、`0x05` Roll（HT8115-4 直驱，90 Hz 巴特沃斯 PLL + 直驱 HOLD 积分冻结）、`0x06/0x07` Pitch/Yaw（YQ-5708 40:1 双编，600 Hz PLL）、`0x08` Lift（YQ-5708 40:1 ±30° 行程软限位）。
- **STM32G431 `vector_mini_g431` 实测预算（`v2.0.2 / 0x00020002`，`CRC32=0x2CC1FC27`，纯 CMSIS 寄存器驱动，预算声明于 [product.yaml](../../products/vector_mini_g431/product.yaml)）**：
  - 时钟 170 MHz（8 MHz HSE），`TIM1` 默认 20 kHz（板级支持配置至 30 kHz）中心对齐互补 PWM，`ADC2` 4x 硬件 14-bit 无右移过采样（`0..16380`）且 `TIM1->CCR4` 严格波峰对称居中触发，`SPI2` 支持 TLE5012B 15-bit 3 线半双工 4 字节 `AVAL+SafetyWord`（利用 32-bit 硬件 TX/RX FIFO 零额外阻塞重叠读回）与通用 4 线磁编（含 `MT6835` 全 21-bit）DMA1/DMAMUX1 异步重叠，`FDCAN1` 支持 `500K/2M` 与 `1M/5M`；
  - `Standalone`（`0x08000000`）与 `LoaderApp`（`0x08004000`，物理槽位 96 KiB，邮箱 `0x20007FE0`，全功能参考板软门禁 **`<= 65,536 B (64 KiB)`**）：实测 **`48,300 B / 48,416 B`**（软门禁余 `17,120 B`，物理槽余 `49,888 B`）；
  - 零等待 `ER_CCM`（严格止于 `0x100027E0`，绝不触碰 `0x20007FE0` 邮箱）：实测 **`7,540 B <= 10,208 B`**（空余 `2,668 B`）；
  - 总 SRAM：**`13,864 B <= 22,528 B`**；静态最大栈深：**`1,456 B <= 2,048 B`**；`HotAudit` 通过；
  - 实机 170 MHz DWT（HT8115-4 + TLE5012B）：20 kHz 快环实测 **`15.83 µs`**（`0 overrun`，较重构前 `18.26 µs` 提速 **`-13.3%`**）；
  - 硬件触发与持久化契约：`TIM1->CR2.MMS = 111`（`OC4REF -> TIM1_TRGO`）不依赖 `BDTR.MOE` 在关波与运行态稳定触发 `ADC2`（`JQDIS = 1`），`Mcu_FlashErasePage` 按 `Page A = 6 KiB` 三页完整擦除并刷新 `FLASH_ACR_DCRST`。注：20 kHz 默认载波下 `Axis_FastTick20kHz`（`16.07 µs`）在 `25 µs` 波谷前完成写入，实测真实传输延迟仅 `0.38` 拍（`19 µs`）且 `5.36 µs` 4x ADC 采样窗在 `89%` 占空比内零踩轨；若选配 30 kHz 载波，受 `16.67 µs` 半周期与 `5.36 µs` 4x 采样窗限制，线性低调制区实测 `-3 dB` 达 `3.4~3.8 kHz`（`tr = 66~87 µs`、`overrun = 0`），高调制 `duty >= 0.84` 需搭配 2x 过采样或更快采样窗避免踩轨。
  - 产品预设见 [motor_presets.c](../../products/vector_mini_g431/motor_presets.c)，板级模拟链路（`6 mΩ × 10x`，14-bit `0..16380`，Vbus `10k/1k`，相电流 12 A 硬红线）见 [board_mini_g431_v1.c](../../platform/boards/mini_g431_v1/board_mini_g431_v1.c)。
- **声明式零字节最小裁剪验证（`minimal_foc_prune`）**：关闭高阶特性与标定后仅链接 17 个 `.o`，ARMClang `-Oz` 实测 **`24,873 B < 26,000 B`**（专项看守小容量低成本 MCU 裁剪底线）。

## 参数分仓、四级覆盖链与 Flash 布局

单一数据源 [params.def](../../platform/runtime/params.def) 定义全部 **72 项**按 ID 升序排列的 5D 参数，固件内以只读 `.rodata` 二分查找（0 B RAM 元数据），并由 [gen_product.py](../../tools/gen_product.py) 同步导出上位机 Schema：

| 分组 | 范围 | 条目数 | 覆盖内容 | 典型权限 |
| --- | --- | ---: | --- | --- |
| 系统与通信 | `0x0101..0x0104` | 4 | CAN 节点号、仲裁/数据波特率、关节预设编号 | `RW_IDLE` |
| 电机电磁本体 | `0x0201..0x0206` | 6 | 极对数、Rs/Ld/Lq、永磁磁链、齿槽前馈增益 `cogging_comp_gain` | `RW_IDLE`（`0x0206` 支持 `RW_LIVE`） |
| 传感与限位 | `0x0301..0x0307` | 7 | 融合模式、PLL 带宽、广义软限位、持久化关节机械零位 `joint_zero_offset_rad`、ABZ 每转计数 `abz_cpr` | `RW_IDLE` / `RW_LIVE` |
| 控制环整定 | `0x0401..0x0415` | 21 | 电流环带宽与 PI、速度环 PI/2-DOF 参考权重（`0x0415 speed_ref_weight`）与目标带宽自整定（`0x0408 speed_bandwidth_hz`）、位置/OTG/MIT 增益与上限、观测器增益、死区补偿、弱磁负 `id` 与过调制上限 | 多数支持 `RW_LIVE` 无扰热调 |
| 电流热与看门狗 | `0x0501..0x0509` | 9 | 运行/额定/峰值电流、I²t 热常数、过温阈值、通信看门狗（默认 500 ms + 低侧高阻尼制动）、高摩擦轴标定拖动电流上限（`0x0509 calib_current_a`） | 电流上限强制受板级硬钳位 |
| 负载与保护 | `0x0601..0x0619` | 25 | 运动形态、传动比与正反驱效率、惯量/阻尼/库仑摩擦/偏置/重力、双 Notch、电流指令 LPF、DOB、碰撞与堵转 | 动力学与滤波器支持 `RW_LIVE` |

启动装载严格遵守四级覆盖链：**平台通用默认 → 产品关节预设（或现役 `schema14` 只读种子） → Flash Page B 用户 TLV → 三重硬钳位**（`min(用户参数, 电机额定/峰值, 功率板物理极限)`）。

AT32F456（4 B 写粒度）与 STM32G431（8 B 双字写粒度）共用同一套片上 Flash 5D 分仓地址，严格限定在 `0x0801C000..0x0801E7FF`，绝不触碰 `0x0801F800` 生产身份页（分别定义于 [at32f456_pins.h](../../platform/mcu/at32f456/at32f456_pins.h) 与 [stm32g431_pins.h](../../platform/mcu/stm32g431/stm32g431_pins.h)）：

| 分区 | 起始地址 | 容量 | 格式与不变量 |
| --- | --- | --- | --- |
| `Page A` 出厂标定区 | `0x0801C000` | `6 KiB`（3 扇区） | `FactoryCalibBlobHeader`（`56 B`, `"FCAL"` v1, 8 B 对齐）后依次紧接可选三张 Flash XIP 只读表：1024 点转子 LUT（`2,048 B`）+ 1024 点输出轴 LUT（`2,048 B`）+ 512 点齿槽转矩前馈表（`1,024 B`，单位 mA），上限 `5,176 B <= 6,144 B`，运行期 0 B RAM。若 `Page A` 为现役 `schema14/OEN3` 记录，由 `compat/yg_legacy/legacy_schema14_xip.c` 自动只读 XIP 映射，绝不覆写原厂标定。 |
| `Page B1 / B2` 用户参数双页 | `0x0801D800` / `0x0801E000` | 各 `2 KiB`（1 扇区） | `UserParamPageHeader`（`"UPKV"` + 递增序号 + CRC32）+ 8 B 定长 `ParamKvRecord` 数组，乒乓交替写入实现任意断电回滚；调参或恢复默认值绝不擦写 `Page A`。 |

## 双级自辨识、标定与齿槽前馈

所有标定与辨识任务经 [commissioning_port.h](../../platform/commissioning/commissioning_port.h) 统一调度（使用 4 寄存器 `CommissioningFastInput` 传递快环快照），仅在 `OFF/CALIBRATE` 态独占借用 `6,144 B` `ServiceScratch` 联合体，后处理在关波后的 `SERVICE` 主循环执行：

| `task_id` | 任务名 | 实现模块 | 核心算法与落盘目标 |
| ---: | --- | --- | --- |
| `1` | `ID_RL` | `ident_plant.c` | 死区自抵消两段直流注入测 `Rs` + 单极性方波梯形积分测 `Ld/Lq`，自动重整定电流环 PI，写入 `Page B` |
| `2` | `ID_FLUX_PP` | `ident_plant.c` | 两档恒流同步拖转（15 Hz / 35 Hz）识别极对数与死区自抵消永磁磁链 `Flux`（双速滑差互检 + 向量幅值消去负载角），写入 `Page B` 并自动重算 `Kt` |
| `3` | `ID_LOAD` | `ident_plant.c` | 四档恒速稳态回归 + 对称交替方波力矩激励离线辨识等效惯量 `J_eq`、阻尼 `B`、库仑摩擦与静偏置，写入 `Page B` |
| `4` | `CALIB_ROTOR_LUT` | `calib_rotor.c` | 无感磁链观测器闭环标定 1024 点转子线性化表与无静摩擦电零位：在线学习并冻结直流偏置 `b_hat`、整电周期几何修正抑制 `1p/2p/6p` 干扰且精确保留编码器真实 `p` 阶误差，写入 `Page A` |
| `5` | `CALIB_ELEC_ZERO` | `calib_rotor.c` | d 轴对齐 + 单电周期自动判向平均电角度零位，写入 `Page A` |
| `6` | `CALIB_DUAL_OUTPUT` | `calib_dual_output.c` | CW/CCW 双向越迟滞 1.05 圈采集输出轴线性霍尔正余弦幅值/偏置、多圈相位对齐与 1024 点中心平均输出 LUT，写入 `Page A`（单编产品 0 B 裁剪） |
| `7` | `SET_JOINT_ZERO` | `axis_runtime.c` + `sensor_fusion.c` + `axis_service.c` | 经 `SensorFusion_SetJointZero()` 原子更新零位与多圈锚点，持久化 `joint_zero_offset_rad`（`0x0306`）至 `Page B`，不擦写 `Page A` |
| `8` | `FACTORY_HW_CHECK` | `calib_hw_check.c` | 首板安全自检（100 ms 关波 Vbus/ADC 零偏噪声/编码器有效率与静止抖动 + 0°/120°/240° 三相微脉冲极性与 KCL 平衡），不写 Flash |
| `9` | `CALIB_COGGING` | `calib_cogging.c` | `0.25 rev/s` 正反各 2 圈闭环扫圈双向均值抵消摩擦，生成 512 点零均值齿槽前馈表（`int16_t mA`），写入 `Page A` |

20 kHz 齿槽前馈补偿在 [axis_fast_isr.c](../../platform/runtime/axis_fast_isr.c)、[axis_service.c](../../platform/runtime/axis_service.c) 与 [encoder_frontend.c](../../platform/sensors/encoder_frontend.c) 中执行：
- 冷路径按第一性原理拆解物理延迟：`tau_cur = 1.5 * dt_fast + Lq / Kp_q`（自动/手动 PI 通用，供 ESO/DOB 1 阶滞后对齐 `cog_lag_alpha = dt / (tau_cur + dt)`，严格传感无关），`tau_lead = tau_sensor + tau_cur`（仅 `SPI_ABS` 计入单源共享的 `0.85 * dt_fast` 异步预取 + 芯片固有采样延迟 `sensor_latency_s`）；
- 冷路径直接对电机自身 `Page A` XIP 512 点齿槽表按 Parseval 能量谱推导有效谐波阶次 `N_eff = (N / 2pi) * sqrt(sum(dx^2) / sum(x^2))`（零极对数假设、0 ISR 周期），按无量纲总相移裕量 `0.15 rad` 自动导出渐出起始角速度 `w_start = 0.15 / (N_eff * tau_lead)`；
- 20 kHz 快环仅在有感转子在线且 `cogging_comp_gain > 0` 时以无分支 `taper = clamp(2 - |w_r| / w_start, 0, 1)` 与 `tau_lead` 相位超前查表输出 `iq_ff_a`；ESO 与外环 DOB 统一剥离经 `cog_lag_alpha` 对齐后的等效齿槽电流 `iq_cog_lag_a`，防止齿槽补偿被误判为外扰或碰撞。

## 5D 在线 CAN-FD 协议与双模兼容

协议层按职责拆分为四块，均复用现役 29-bit 扩展 CAN ID、`0xA55A` 帧头与 CRC8/CRC16 编解码，与现役 Bootloader 及官方 `UpgradeClient` 完全兼容：
- **核心传输队列与总路由**：[proto_yg_ext.c](../../platform/protocol/proto_yg_ext.c)
- **v5 原生 5D 业务消息处理器**：[proto_yg_v5_handlers.c](../../platform/protocol/proto_yg_v5_handlers.c)
- **4 kHz 周期位置 / MIT 同步流（Type 200~204）**：[proto_yg_cyclic.c](../../platform/protocol/proto_yg_cyclic.c)
- **5 号机现役 Route A 兼容（Type 101~162）**：[proto_yg_legacy.c](../../compat/yg_legacy/proto_yg_legacy.c)（运动租约/20B 控制/45B 反馈）与 [proto_yg_legacy_param_job.c](../../compat/yg_legacy/proto_yg_legacy_param_job.c)（参数目录 v1 与标定票据，未启用产品 0 B 编译）

| CMD | 名称 | 载荷与语义 |
| ---: | --- | --- |
| `1 / 2 / 3` | `GET_INFO / GET_CAPS / GET_STATUS` | 3 页完整 32 B 身份与目标布局表、16 B 能力表（向日葵关节 `node 5..7` 声明 `CAPS bit29/30/31`）、16 B 启动状态 |
| `56 / 57` | `BOOT_ENTER / BOOT_CONFIRM` | 运行态先关波回 `ACCEPTED+PENDING`，关波后写邮箱进 Loader；试运行镜像确认 |
| `101 / 107 / 108 / 110 / 117 / 118` | `ENABLE / CLEAR_FAULT / GET_STATE / STOP / START / RENEW_LEASE` | 兼容现役 45 B 遥测（空载荷/`0x01` 电机轴）与 v5 44 B 5D 遥测（`0x80`），运动租约续租与 0.5 s 超时高阻尼制动 |
| `116 / 124 / 126` | `CONTROL / CONTROL_FB / OUTPUT_FB` | 支持 v5 16 B（力矩/速度/OTG/MIT 阻抗）与现役 20 B 黄金向量（回复 4 B + 背靠背 45 B 124 反馈）、32 B 输出轴反馈 |
| `120 / 121 / 122 / 123 / 125` | `READ / WRITE / SAVE / READ_SAVED / RESTORE_PARAM` | 支持 2 B 原生 5D 参数 ID、现役版本冲突校验与已存回读、`0x70` 坐标指纹 CRC32、`0x71` 波特率配置 |
| `128` | `READ_FREEZE_FRAME` | 有故障快照时直出裸 64 B `FaultFreezeFrame`（魔数 `"FF01"`）；无快照回 4 B 失败码 |
| `129` | `GET_DIAGNOSTICS` | `op=0/1` 返回 44 B DWT 20 kHz/4 kHz 耗时审计（含 `fast_sensor_cycles`）与 `self-test` 报告；`op=2` 返回 32 B 双编高精度计量快照 |
| `130` | `SCOPE` | 零额外常驻 RAM 片上高速示波器（复用 6 KiB `ServiceScratch`，`384 × 16 B` = 8 通道）；上电默认武装 `SCOPE_TRIG_ON_FAULT` 故障前黑匣子，支持 `IMMEDIATE/ON_RUN/ON_IQ_REF/ON_FAULT` 与 `op=2` 每帧导出 2 样本（38 B） |
| `160 / 161 / 162` | `CALIBRATION / JOB_STATUS` | 支持 v5 2 B `[op, task_id]` 与现役 4 B 票据标定设零流程 |
| `200 / 201 / 202 / 203 / 204` | `CYCLIC_CONTROL / SYNC / POS_POINT / MIT_POINT / MIT_FEEDBACK` | 影子/主动/4 kHz MIT + 末端积分会话、`15 ms` 断流 OTG 刹停无缝交还普通位置环、Roll/Pitch/Yaw `0/250/500 us` 错峰上行 16 B 反馈 |

## 当前已验证范围与待实现边界

- **已实现并验证**：
  - **一站式 9 项离线门禁（[verify.py](../../tools/verify.py)）与 GitHub CI（[ci.yml](../../.github/workflows/ci.yml)）**：全绿通过，包含 5 层全仓 89 文件严格 DAG 矩阵 + 32 份核心头文件严苛警告独立编译（`-Wdouble-promotion -Wshadow -Wundef -Werror`）+ 118 文件零 `goto` + 8 条核心控制主路径零 `#if` 校验 + 2 份目标契约与 4 个 Keil `.uvprojx` 目标双向同步校验 + 全 `platform/` 零 MCU/BOARD/LEGACY 宏扫描、自动发现产品代码生成、**26/26 全平台真物理闭环仿真（含 Test 21 21-bit 磁编+20 kHz ESO、Test 22 0.25 拍 Smith 预测+比例缩放防饱和+30 kHz FOC、Test 23 2-DOF 速度环 PI/IP 零高速饱和+20 kHz ESO-LADRC 突加负载抑制、Test 24 多极槽 Parseval N_eff 与传感/带宽/载波延迟拆解反例、Test 25 I²t 物理热记忆防清故障抹热与 `0.75` 自然冷却复归回差、Test 26 TLE5012B 4 字节 Safety Word CRC-8 `0x1D`/全0/全F/无磁/POR/混合热备与转子传感故障防误清，启用 UBSan，Linux CI 启用 ASan+UBSan）** + Mini G431 TLE5012B 15-bit + 7 段 YG 扩展 CAN-FD 双模回归（含 H4.5 周期 MIT `0.095°` 稳态死区与 `8 Hz` Notch `> 30 dB` / 直流 `< 5 mA` 校验）、ARMClang `-Oz` 审计与最小零字节裁剪、AT32F456 & STM32G431 双目标声明式预算与物理槽位强校验 + 低余量预警 + 零软浮点膨胀符号校验 + 官方 Loader OTA 离线复检、**30 项 Python 单元测试（含 [golden_vectors.json](../../shared/protocol/golden_vectors.json)、[release.py](../../tools/release.py) 与一键桌面 HIL 回归套件 `test_hil_bench.py`）**与产线 CLI 离线自检、Ruff 静态检查及文档链接与仓库卫生校验；
  - **Keil MDK 双芯片工程**：[ESC-V5-AT32F456.uvprojx](../../products/yg_robot_v1_at32/ESC-V5-AT32F456.uvprojx) 与 [ESC-V5-STM32G431.uvprojx](../../products/vector_mini_g431/ESC-V5-STM32G431.uvprojx) 同步挂载于 [YG-ESC-V5.uvmpw](../../YG-ESC-V5.uvmpw)，与 `gen_product.py` 源文件清单及头文件路径保持一致；
  - **5 号机向日葵全三轴实机验收（AT32F456 `v2.0.2` 双 ADC + 三阶段核心升级 `CRC32=0xB9AD3BCD`，M3 Roll `node 5` / M4 Pitch `node 6` / M5 Yaw `node 7`，固定现役 `motord v0.126.3`）**：
    - **开机审计与兼容性**：三轴无损只读保留原厂 `Page A` `schema14 + OEN3` 标定，`ram_diffs={}`、`fault=0`、零位（`1.908 / 0.228 / 5.224 rad`）零漂移；AT32F456 (180 MHz) DWT 实测快环 `19.88 µs avg / 25.38 µs max (50.8%)`、外环 `18.43 µs avg`、`0 overrun`；
    - **M5 Yaw（40:1 真实头载）单轴 20 kHz & ESO A/B 实测**：`120 Hz` 观测器稳速 `1.2 rad/s` 下 20 kHz ESO（`J=0.045`）相对 Pure PLL 转速抖动 `0.346 → 0.059 rad/s (-83.1%)`、同步 `Iq` 纹波 `1,705.2 → 145.0 mA (-91.5% / 降 11.8x)`；20 kHz 电流环 `2.2 A @ 2400 Hz` 阶跃超调 `3.23% → 0.77% (-76.2%)`，默认 `1.0 A @ 1800 Hz` `-3 dB` `1083.7 → 1123.3 Hz`；
    - **SF-M59（全量 8 组 / 59 段，328 s，`--strict PASS`）**：ESC `rx=436,565 / mis=0 / rej=0 / late=0 µs`，7 次组间 mode=3 交接 `0.69~3.64 s`；头部 IMU 停稳 ≤ ±0.05° 首次达成 **`59/59 (100%)`**（`v1.14.12` / `v2.0.2` 均为 `57/59`），`p95 = ±0.035°`、最差段 `±0.041°`（较 `v1.14.12` `0.066°` 降 `38.3%`），Roll 终点过冲 `0.000°`；Roll 500 Hz `dv_rms -49.7%`（较 `v2.0.2` `-45.5%`）、`Iq RMS 2.375 → 2.111 A (-11.1%)`、电流跟踪误差 `25.2 → 9.7 mA (-61.5%)`；Pitch/Yaw 速度误差 `-24.3% / -18.0%`、失速占比 `-34.4% / -64.2%`；
    - **0x82BB30DD（`0.095°` 周期 MIT 死区 + 负载陷波链路）5 号机实机回归（固定现役 `motord v0.126.3`）**：
      - **SF-R01 同机三点陷波 A/B（`Notch OFF` vs `7.5 Hz / Q=3.5` vs `8.0 Hz / Q=6.0`）**：`8.0 Hz / Q=6.0` 下三轴 500 Hz 峰值误差刷新至 **`[0.483°, 0.325°, 0.596°]`**（Yaw 首次低于 `0.60°`），Pitch `dv_rms` 降至 `0.378`、`Roll dv_rms` `0.224`、`Iq` 跟踪误差 `9.3 / 8.6 / 10.2 mA`；`Stop #1/#2/#3/#5` IMU 抖动降至 **`[±0.0144°, ±0.0436°, ±0.0202°, ±0.0213°]`**（其中 `Stop #2` 由无陷波 `0.0514°` 压降至 **`0.0436°` PASS**，优于原厂 `0.0487°` `-10.5%`；`tail 8 Hz` 悬臂 DFT 由 `1.038 → 0.865`，`7.5 Hz / Q=3.5` 更低至 `0.756` / `tail_0_0.5s = 0.0265°`）；仅 0.50 s 短窗急停 `Stop #4`（`133.42 s`）因主机轨迹跃度激励 40:1 减速箱外侧自由余振停在 `±0.0523°`（无陷波 `±0.0491°`）；
      - **SF-M59（全量 8 组 / 59 段，Pitch `8.0 Hz / Q=6.0`，`pass_case = True`）**：ESC `rx=432,353 / missing=0 / rejected=0 / max_late_us=0 / cpu=13.06%`；稳态死区收紧至 `0.095°` 后三轴最大终点误差由 `e0a39f71` 的 `[0.1299°, 0.1505°, 0.1184°]` 降至 **`[0.1299°, 0.1221°, 0.1146°]`**（Pitch 最差段 `-18.9%`、`r01-PVT-01` `-38.1%` 降至 `0.0932°`，全三轴大幅低于 `0.15°` 门限），头部 IMU 停稳 `≤ ±0.05°` 达 **`58/59`**（`p95 = ±0.0388°`），Pitch 跟踪峰值 `0.5052°` / `dv_rms = 0.403` 均刷新历史最优（单段 `base/r01-PVY-02` 因外部线束 `+58°..+66°` 挂拽引发 `0.2337°` 过冲，其余 58/59 段及同向重复段 `rapid/r01-PVY-02` Yaw 过冲均 `≤ 0.0075°`）；
  - **AT32F456 单轴台架实机验证（40:1 关节样机）**：CAN-FD OTA、8/8 首板自检、分段 DWT 审计、20 kHz 片上示波器、4 kHz 双音 Notch 陷波 `-31.5 dB`、3-LUT 断电 XIP 复载、`ID_LOAD` 与 `verify-motion`（OTG/MIT/DOB/碰撞急停 + 64 B 黑匣子）；
  - **STM32G431 `vector_mini_g431` 实机验证（HT8115-4 21 极对直驱 + TLE5012B 15-bit）**：冷救砖与热邮箱 `0x20007FE0` CAN-FD OTA、`CCM-SRAM` 提速、全套 7 项标定、速度环 20 kHz ESO 同固件 A/B 实测（90 Hz 观测器 70 Hz 滞后 `-76.6° → -24.6°`，3 rad/s 稳速抖动 `-76.2%` / `iq` 噪声 `-75.6%`，`6→8 rad/s` 阶跃上升时间 `14.25 → 2.00 ms` 提速 `7.1x`、尾振 `-98.2%`，300 Hz / 80 Hz 带宽下由 PLL 失稳变为 `0.028 rad/s` 稳定运行）、2-DOF 速度环与 80 Hz 物理闭环 Bode 实测（`CRC32=0x3EBF1AE4`，匹配真实惯量 `J=0.001478 kg·m²`：`55/80 Hz` 带宽 `6→8 rad/s` 阶跃 `beta=0.35` 超调由 `25.50%/23.50% → 4.65%/4.25%` 降 `-81.8%/-81.9%`、峰值电流降 `-56.5%/-45.2%`，`beta=0.0` `18.033 rad/s @ 0.293 A` 零积分饱和；`80 Hz` 闭环物理 Bode `beta=1.0` `10..95 Hz` 平坦（`-0.63 dB @ 80 Hz`，真实速度带宽 `> 95 Hz`）、`beta=0.35` 全程峰值 `-0.05 dB` 零谐振峰；DWT `fast_avg = 15.83 µs / 0 overrun`）、电流环 0.25 拍 Smith + 比例缩放防饱和实测（20 kHz `2 A @ 2400 Hz` 消除反算抽负塌陷，`-3 dB` 从 `1081.5 → 1648.2 Hz (+52.4%)`、`tr 288.4 → 191.9 µs (-33.5%)`、`2800 Hz` 达 `1749.0 Hz`；`1 A @ 2800 Hz` 超调 `11.37% → 3.72% (-67.3%)`；30 kHz 线性区 `1 A` 实测 `-3 dB` 达 `3429~3825 Hz`、`tr = 66~87 µs`、`overrun = 0`）、`verify-motion` 直驱全过、程控电源 UV/OV/看门狗安全边界与纯无感 I/F→Ortega 起动；
  - 产线一键 CLI 工具见 [5D 产线标定与验收 CLI 指南](../guides/commission_cli.md)。
- **尚未覆盖实机验证与后续方向（明确标识）**：
  - 5 号机 `SF-R01` 0.50 s 短窗急停 `Stop #4`（`±0.0523°`）属主机轨迹跃度激励的 40:1 减速箱外侧 8 Hz 自由余振，需后续在主控 OTG 端协同指令整形（Input Shaping / ZV）或 IMU 主动阻尼闭环根治；同时推进量产机 `ID_LOAD` 惯量标定与 20 kHz ESO 启用流固化；
  - 带载大电流极限工况下的长期热保护、I²t 降额、硬件刹车 `BKIN` 实机压测与定时器硬件触发 SPI DMA 零抖动化；
  - 双轴或多轴单板产品（`axes > 1`）的真机并发调度与多节点 `proto_mit_can` 高负载压测。
