# 5D 通用电机驱动平台架构设计（v5）

核对日期：2026-12-17。本页维护 `platform/`、`products/`、`sim/` 与 `tools/` 的 5D 通用电机驱动平台稳定架构契约。

## 五维正交边界与依赖

平台以五个相互正交的可替换维度拆分，核心控制与运行时代码零 `#if MCU/BOARD` 条件编译，头文件满足严格无环 DAG：

```mermaid
flowchart TD
    PROD[products 产品装配与预设] --> RT[platform/runtime 轴运行时与参数分仓]
    PROD --> PROTO[platform/protocol 可插拔协议适配]
    PROD --> MCU[platform/mcu 芯片级 HAL]
    PROTO --> SVC[DriveService 门面契约]
    SVC --> RT
    RT --> KERN[platform/kernel FOC / 运动 / 安全黑匣子]
    RT --> LOAD[platform/load 负载模型 / Notch / DOB]
    RT --> SENS[platform/sensors 多传感融合与 XIP LUT]
    RT --> COMM[platform/commissioning 双级自辨识与标定]
    RT --> MOT[platform/motors 电机本体模型]
    RT --> BRD[platform/boards 功率板物理换算]
    RT --> MCU
    SENS --> MCU
    BRD --> MCU
```

| 维度 / 目录 | 所有者与职责 | 不拥有的职责 |
| --- | --- | --- |
| 维 1 `platform/boards/` | 功率板物理极限（电流/电压/温度硬顶）、采样换算与热保护映射（`yg_esc_v1`、`mini_g431_v1`） | 控制律、状态机、协议与 MCU 寄存器细节 |
| 维 2 `platform/mcu/` | 芯片时钟、互补 PWM、同步 ADC、SPI/DMA、CAN-FD 与 Flash 擦写（`at32f456` 与 `stm32g431` 均已实现真实芯片 HAL） | 物理单位换算、控制算法与业务状态 |
| 维 3 `platform/motors/` | 电机电磁本体（极对数、Rs/Ld/Lq、磁链、反电势常数与自动整定 PI） | 减速机/负载参数与功率板硬件细节 |
| 维 4 `platform/sensors/` | 多传感原始适配与统一融合（SPI 绝对编、线性霍尔、观测器、双编多圈、XIP 三表插值） | 功率输出、协议解包与 Flash 擦写 |
| 维 5 `platform/load/` | 广义传动（旋转 `rad/N·m` 或直线 `m/N`）、等效惯量/阻尼/库仑摩擦/重力前馈、双二阶陷波与 4 kHz DOB 碰撞/堵转 | 电流环与硬件采样 |
| `platform/kernel/` | 20 kHz `DriveFoc`、4 kHz `MotionCtrl`（力矩/速度/OTG 位置/MIT 阻抗）、`SafetyGuard` 与 64 B 首因黑匣子、`MathFast` | MCU/板级分支与通信协议 |
| `platform/runtime/` | `AxisRuntime` 五态机、单向命令队列与遥测快照、单一数据源 `params.def` 与 Flash A/B 分仓 | 具体协议帧格式与产品预设数值 |
| `platform/commissioning/` | 离线自辨识与标定状态机，仅输出 3 原语驱动请求并独占借用 6 KiB `ServiceScratch` | 直接操作 PWM 寄存器或 Flash |
| `platform/protocol/` | 仅经 `DriveService` 门面交互的可插拔通信协议（`proto_yg_ext`、`proto_yg_v2`、`proto_mit_can`） | 直接包含 `mcu_hal.h`、`board_spec.h`、`drive_foc.h` 或 `axis_runtime.h` |
| `products/` | 声明式清单 `product.yaml`、产品级关节预设、链接脚本与板级 `main` 装配 | 重复实现平台算法或参数校验 |

## 执行上下文、五态机与 AT32F456 预算

- **三类执行上下文**：
  1. **快环 `FAST_ISR`（20 kHz，`ADC1_2_IRQHandler`，优先级 0）**：同步采集相电流/母线/编码器 → `SensorFusion` → `Safety_EvalFast` → 齿槽前馈叠加与 `DriveFoc_StepFast`（或 `Commissioning_StepFast`）；全程 O(1) 零除法，热路径函数放进 `ER_FAST` SRAM 消除 Flash 等待。
  2. **外环 `CTRL_ISR`（4 kHz，`PendSV_Handler`，优先级 2）**：消费前台单向命令、唯一推进五态主状态机（`OFF / RUN / CALIBRATE / FAULT / BOOTLOAD`）、执行广义负载空间速度/位置 OTG/MIT 控制律、双 Notch 陷波与 DOB 扰动/碰撞/堵转判定，并发布只读 `AxisTelemetry` 快照。
  3. **前台 `SERVICE`（主循环，CAN/SysTick 优先级 3）**：运行 `Axis_ServicePoll`（关波后标定后处理与 Flash 落盘、OTA 邮箱交接）、`Protocol_Poll` 与 CAN 异常恢复。
- **AT32F456 `yg_robot_v1_at32` 构建与资源约束**（Keil AC6 全局 `-Oz` + MicroLIB，7 个 20 kHz 快环热路径文件同步 `-O2` 并放进 `ER_FAST` SRAM，冷路径标记 `minsize`，按 `product.yaml` 声明式零字节裁剪未启用传感器）：
  - `Standalone`（`0x08000000`）与 `LoaderApp`（`0x08004000`，含 `+0x200` OTA 描述符与 8 B 对齐尾段，槽位 96 KiB）镜像门禁 `< 56,000 B`（含 1.5 拍+延迟超前、死区、弱磁/过调制/MTPA 与 `MathFast_Atan2` 全功能实测 `53,952 / 54,088 B`、`ER_FAST = 8,448 B <= 12,288 B`、总 SRAM `22,696 B <= 32,768 B`）；
  - 6 关节产品预设集中在 [joint_presets.c](../../products/yg_robot_v1_at32/joint_presets.c)：`0x03/0x04` 左右轮（HT8115-4 直驱）、`0x05` Roll（HT8115-4 直驱）、`0x06/0x07` Pitch/Yaw（YQ-5708 40:1 双编，已校准空载动力学基线 `J_eq=0.018 / B=0.30 / Fc=0.25`）、`0x08` Lift（YQ-5708 40:1 ±30° 行程软限位）。
- **STM32G431 `vector_mini_g431` 构建与资源约束**（纯 CMSIS 寄存器驱动，零 HAL `.c` 链接开销，7 个 20 kHz 热路径文件 `-O2` 并放进 10 KiB 零等待 `CCM-SRAM (0x10000000)`，冷路径标记 `minsize`，声明式按需裁剪单编外无关传感器与双编标定）：
  - 时钟 170 MHz（8 MHz HSE），`TIM1` 20 kHz 中心对齐互补 PWM，`ADC2` 4x 硬件过采样右移 2 位直出 12-bit 均值，`SPI2` 支持 TLE5012B 15-bit 3 线半双工重叠采样与通用 4 线磁编 DMA1/DMAMUX1 零阻塞异步重叠，`FDCAN1` 支持 `500K/2M`（G431 Loader 默认）与 `1M/5M`；
  - `Standalone`（`0x08000000`）与 `LoaderApp`（`0x08004000`，兼容 `vector_mini_st_g431` Bootloader，邮箱 `0x20007FE0`）门禁 `< 48,000 B`、`ER_CCM <= 10,208 B`（严格止于 `0x100027E0`，绝不触碰 `0x20007FE0` 物理别名邮箱）、主 SRAM `<= 22,528 B`（严格留在 SRAM1+SRAM2 `0x20000000..0x200057FF`）、静态最大栈 `<= 2,048 B`（含高阶 FOC 全功能双目标实测 **`45,196 / 45,304 B`**、`ER_CCM = 8,632 B`、SRAM `13,216 B`、最大栈 `1,520 B`）；
  - 硬件触发与持久化关键契约：`TIM1->CR2.MMS = 111`（`OC4REF -> TIM1_TRGO`）不依赖 `BDTR.MOE` 在关波与运行态稳定 20 kHz 触发 `ADC2`（`JQDIS = 1` 静态注入序列），`Mcu_FlashErasePage` 按 `Page A = 6 KiB` 三页完整擦除并刷新 `FLASH_ACR_DCRST` 数据缓存；
  - 产品预设见 [motor_presets.c](../../products/vector_mini_g431/motor_presets.c)，板级模拟链路（`6 mΩ × 10x`，Vbus `10k/1k`，相电流 12 A 硬红线）见 [board_mini_g431_v1.c](../../platform/boards/mini_g431_v1/board_mini_g431_v1.c)。

## 参数分仓、四级覆盖链与 Flash 布局

单一数据源 [params.def](../../platform/runtime/params.def) 定义全部 69 项按 ID 升序排列的 5D 参数，固件内以只读 `.rodata` 二分查找（0 B RAM 元数据），并由 [gen_product.py](../../tools/gen_product.py) 同步导出上位机 Schema：

| 分组 | 范围 | 覆盖内容 | 典型权限 |
| --- | --- | --- | --- |
| 系统与通信 | `0x0101..0x0104` | CAN 节点号、仲裁/数据波特率、关节预设编号 | `RW_IDLE` |
| 电机电磁本体 | `0x0201..0x0206` | 极对数、Rs/Ld/Lq、永磁磁链、齿槽前馈增益 `cogging_comp_gain` | `RW_IDLE`（`0x0206` 支持 `RW_LIVE`） |
| 传感与限位 | `0x0301..0x0307` | 融合模式、PLL 带宽、广义软限位、持久化关节机械零位 `joint_zero_offset_rad`、ABZ 每转计数 `abz_cpr` | `RW_IDLE` / `RW_LIVE` |
| 控制环整定 | `0x0401..0x0414` | 电流环带宽与 PI、速度/位置/OTG/MIT 增益与上限、观测器增益、死区电压补偿 `deadtime_comp_gain`、弱磁最大负 `id` (`fw_max_id_a`) 与过调制上限 (`overmod_max_ratio`) | 多数支持 `RW_LIVE` 无扰热调 |
| 电流热与看门狗 | `0x0501..0x0508` | 电流上限、额定/峰值电流、I²t 热常数、过温阈值、通信看门狗 | 电流上限强制受板级硬钳位 |
| 负载与保护 | `0x0601..0x0619` | 运动形态、传动比与正反驱效率、惯量/阻尼/库仑摩擦/偏置/重力、双 Notch、DOB、碰撞与堵转 | 动力学与滤波器支持 `RW_LIVE` |

启动装载严格遵守四级覆盖链：**平台通用默认 → 产品关节预设 → Flash Page B 用户 TLV → 三重硬钳位**（`min(用户参数, 电机额定/峰值, 功率板物理极限)`）。

AT32F456（4 B 写粒度）与 STM32G431（8 B 双字写粒度）共用同一套片上 Flash 5D 分仓地址，严格限定在 `0x0801C000..0x0801E7FF`，绝不触碰 `0x0801F800` 生产身份页（分别定义于 [at32f456_pins.h](../../platform/mcu/at32f456/at32f456_pins.h) 与 [stm32g431_pins.h](../../platform/mcu/stm32g431/stm32g431_pins.h)）：

| 分区 | 起始地址 | 容量 | 格式与不变量 |
| --- | --- | --- | --- |
| `Page A` 出厂标定区 | `0x0801C000` | `6 KiB`（3 扇区） | `FactoryCalibBlobHeader`（`56 B`, `"FCAL"` v1, 8 B 对齐）后依次紧接可选三张 Flash XIP 只读表：1024 点转子 LUT（`2,048 B`）+ 1024 点输出轴 LUT（`2,048 B`）+ 512 点齿槽转矩前馈表（`1,024 B`，单位 mA），上限 `5,176 B <= 6,144 B`，运行期 0 B RAM。若 `Page A` 为现役 `schema14/OEN3` 记录，自动只读 XIP 兼容映射，不覆写用户标定。 |
| `Page B1 / B2` 用户参数双页 | `0x0801D800` / `0x0801E000` | 各 `2 KiB`（1 扇区） | `UserParamPageHeader`（`"UPKV"` + 递增序号 + CRC32）+ 8 B 定长 `ParamKvRecord` 数组，乒乓交替写入实现任意断电回滚；调参或恢复默认值绝不擦写 `Page A`。 |

## 双级自辨识、标定与齿槽前馈

所有标定任务经 [commissioning_port.h](../../platform/commissioning/commissioning_port.h) 统一调度，仅在 `OFF/CALIBRATE` 态独占借用 `6,144 B` `ServiceScratch` 联合体，后处理在关波后的 `SERVICE` 主循环执行：

| `task_id` | 任务名 | 核心算法与落盘目标 |
| ---: | --- | --- |
| `1` | `ID_RL` | 无死区单极性两段直流注入测 `Rs` + 阶跃斜率测 `Ld/Lq`，自动重整定电流环 PI，写入 `Page B` |
| `2` | `ID_FLUX_PP` | 两档恒流同步拖转（15 Hz / 自适应 35 Hz）识别极对数与死区自抵消永磁磁链 `Flux`（双速滑差互检 + 向量幅值消去负载角），写入 `Page B` 并自动重算 `Kt` |
| `3` | `ID_LOAD` | 正反四档稳态 + 正弦加速离线安全辨识等效惯量 `J_eq`、阻尼 `B`、库仑摩擦与静偏置，写入 `Page B` |
| `4` | `CALIB_ROTOR_LUT` | 双向扫圈分桶并通过 1~8 次环形谐波低通重建 1024 点转子偏心校正表（滤除 24/40/48 次齿槽与齿轮扰动），写入 `Page A` |
| `5` | `CALIB_ELEC_ZERO` | d 轴对齐平均电角度零位与编码器旋向，写入 `Page A` |
| `6` | `CALIB_DUAL_OUTPUT` | 1.05 圈分桶采集输出轴线性霍尔正余弦幅值/偏置、多圈相位对齐与 1024 点首尾平滑输出 LUT，写入 `Page A` |
| `7` | `SET_JOINT_ZERO` | 将当前机械位置写入持久化 `joint_zero_offset_rad`（`0x0306`）并更新 `Page B` |
| `8` | `FACTORY_HW_CHECK` | 首板安全自检（100 ms 关波 Vbus/ADC 零偏噪声/编码器有效率与静止抖动 + 3 ms 低压 0°/120°/240° 三相微脉冲极性与 KCL 平衡），不写 Flash |
| `9` | `CALIB_COGGING` | `0.25 rev/s` 正反各 2 圈闭环扫圈双向均值抵消库仑/粘性摩擦，生成 512 点零均值齿槽前馈表（`int16_t mA`），写入 `Page A` |

20 kHz 齿槽前馈补偿在 [axis_runtime.c](../../platform/runtime/axis_runtime.c) 与 [sensor_fusion.c](../../platform/sensors/sensor_fusion.c) 中执行：
- 仅在有感转子在线且 `cogging_comp_gain > 0` 时，按预计算的带宽自适应相位超前（`tau_lead = 1.5 * dt_fast + 1 / (2*pi*bw)`，零 ISR 除法）插值查询 `Page A` XIP 512 点表并随高速线性渐退，直接叠加到 `iq_ref`；
- 外环 DOB 在计算扰动估计前显式剥离 `iq_cog_ff_a`，防止齿槽补偿电流被误判为外部碰撞。

## 5D 在线 CAN-FD 协议（`proto_yg_ext`）

[proto_yg_ext.c](../../platform/protocol/proto_yg_ext.c) 复用现役 29-bit 扩展 CAN ID、`0xA55A` 帧头与 CRC8/CRC16 编解码，与现役 Bootloader 及官方 `UpgradeClient` 完全兼容：

| CMD | 名称 | 载荷与语义 |
| ---: | --- | --- |
| `1 / 2 / 3` | `GET_INFO / GET_CAPS / GET_STATUS` | 3 页完整 32 B 身份与目标布局表、16 B 能力表、16 B 启动状态 |
| `56 / 57` | `BOOT_ENTER / BOOT_CONFIRM` | 运行态先关波回 `ACCEPTED+PENDING`，关波后写邮箱进 Loader；试运行镜像确认 |
| `107 / 108 / 110 / 117` | `CLEAR_FAULT / GET_STATE / STOP / START` | 清故障、44 B 5D 状态遥测（含广义位置/速度/力矩/DOB 扰动/`sensor_health`）、停机关波 |
| `116` | `CONTROL` | 16 B 控制帧：`mode=1` 力矩、`2` 速度、`3` 位置 OTG、`4` MIT 阻抗（`pos/vel/kp/kd/tff`），回复 44 B 遥测 |
| `120 / 121 / 122 / 125` | `READ / WRITE / SAVE / RESTORE_PARAM` | 支持 2 B 原生 5D 参数 ID（2 B 读 / 7 B 写，兼顾 6 项 1 B 旧快捷号）、Page B 保存与保留 Page A 恢复默认 |
| `128` | `READ_FREEZE_FRAME` | 有故障快照时直出裸 64 B `FaultFreezeFrame`（魔数 `"FF01"`）；无快照回 4 B 失败码 |
| `129` | `GET_DIAGNOSTICS` | 0 B 只读或 1 B `op=1` 读并重置 DWT 峰值，返回 44 B DWT 20 kHz/4 kHz 耗时审计（偏移 `42..43` 输出 `fast_sensor_cycles` 实现传感/控制两段剖析）与最近一次 `self-test` 8 项测量报告 |
| `130` | `SCOPE` | 零额外常驻 RAM 片上高速示波器（与标定互斥复用 6 KiB `ServiceScratch`，`384 × 16 B` = 8 通道 `iq_ref/iq_meas/id_meas/iq_cog/vel/pos/trq/dist`）：`op=0` 查状态、`op=1` 武装（`IMMEDIATE/ON_RUN/ON_IQ_REF` + 降采样 `decim`）、`op=2` 每帧导出 2 样本（38 B）、`op=3` 停止复位 |
| `160` | `CALIBRATION` | 2 B 请求 `[op, task_id]`（`op=0` 查询、`1` 启动、`2` 取消），6 B 回复含状态码、活跃任务与百分比进度 |

## 当前已验证范围与待实现边界

- **已实现并验证**：
  - 离线门禁（[verify.py](../../tools/verify.py)）：9 项门禁全部通过，包含架构边界与 11 头 DAG、3 产品生成、17 项全平台闭环仿真（涵盖 `Test 13` 未知电机 `id-flux`、`Test 14` 纯无感 I/F→Ortega 起动与热降级、`Test 15` 定周期 `MathFast_Atan2` + 1.5 拍+传感延迟超前 + 死区补偿、`Test 16` 凸极 IPM MTPA + 过调制 + 弱磁拓速 `+50%`、`Test 17` ABZ+Z 相锁存与 120° 开关霍尔 6 扇区插值闭环）+ Mini G431 TLE5012B 15-bit + YG 扩展 CAN-FD 协议仿真、ARMClang 体积审计及声明式零字节最小裁剪验证（`minimal_foc_prune` 仅 `21,437 B`）、AT32F456/STM32G431 双目标全量链接与官方 Bootloader OTA 打包复检、14 项 Python 单元测试（含减速关节与直驱自适应 `verify-motion` 及 `bode` 扫频/Notch 自整定）、Ruff 静态检查及文档链接与仓库卫生校验；
  - Keil MDK 双芯片工程（[ESC-V5-AT32F456.uvprojx](../../products/yg_robot_v1_at32/ESC-V5-AT32F456.uvprojx) 与 [ESC-V5-STM32G431.uvprojx](../../products/vector_mini_g431/ESC-V5-STM32G431.uvprojx)）挂载于顶层工作区 [YG-ESC-V5.uvmpw](../../YG-ESC-V5.uvmpw)，四目标全部通过 `UV4.exe` `0 Error(s), 0 Warning(s)` 编译；
  - AT32F456 `yg_robot_v1_at32` 实机验证（空载 40:1 关节样机）：官方 `UpgradeClient` CAN-FD OTA 升级与确认、多停角 8/8 首板安全自检（`task_id=8`）、分段 DWT 耗时审计与 SRAM vs Flash 对照验证（`-O2 + ER_FAST` 实测 20 kHz 快环 IDLE `14.23 us` / LIVE RUN `18.47 us` avg `18.81 us` max，其中传感 `9.16 us` + 控制 `9.55 us`；4 kHz 外环 `20.61 us` avg、`overrun=0`）、20 kHz 片上高速示波器实测阶跃上升 `0.55 ms`、4 kHz Biquad Notch 实测双音 75 Hz 相电流抑制 `-31.5 dB`（15 Hz 通带偏差 `-0.31 dB`）与 24 槽物理谐波 `-9.4 dB`、全套角度/双编/持久化零位/2 圈齿槽标定与 3-LUT 断电 XIP 复载、`ID_LOAD` 负载自辨识，以及正式 CLI `verify-motion` 全链路闭环验收（OTG 超调 `0.00%` / 静差 `0.0000 rad`、MIT 正弦 RMS `0.0065 rad` / `kp=45` `0.0050 rad`、DOB 抗扰静差 `-81.6%`、无传感碰撞 `37.7 ms` 急停 + 64 B 黑匣子解码恢复）；
  - STM32G431 `vector_mini_g431` 实机验证（空载 HT8115-4 21 极对直驱 + 板载 TLE5012B 15-bit 3 线半双工，CAN-FD `500K/2M` 通道 1 + 现役 `0xA55A` G431 Bootloader v2.2.0）：
    - **CAN-FD OTA 闭环**：冷救砖 OTA（`4.04 s`）与多次运行态热切入 `0x20007FE0` 邮箱复位 OTA（`4.10~4.38 s`）均一次完成 `Type 57 CONFIRM`（最新 `45,304 B`, `CRC32=0x67946EA1`, `role=1, boot_state=1`），冷复位自动进 APP 且 `Page A/B` XIP 无损；
    - **`CCM-SRAM (0x10000000)` + 定周期 `MathFast_Atan2` + 4-FMA 超前实机提速**：`Fast20k` IDLE `19.36 → 13.03 µs`（`-32.7%`），有感带全套高阶 FOC 闭环 `24.26 → 16.99 µs`（`-30.0%`，`34.0%` 预算，抖动 `0.03 µs`）；纯无感模式跳过空闲 SPI + 替换 `libm atan2f` 后，快环从 `17.21 µs avg / 20.58 µs max`（抖动 `3.37 µs`）骤降至 **`12.324 µs avg / 12.329 µs max`（`-40.1%` 峰值，抖动 `0.005 µs`）**；
    - **全套 7 项 5D 标定与自检**：8/8 首板安全自检（`mask=0x00FF`）、`id-rl`、`id-flux`（`3.64 s` 自动识别 `pp=21 / flux=0.018191 Wb` 并冷复位持久化）、`elec-zero`、`1024` 点转子 LUT、`512` 点齿槽表（42 阶抑制 `13.9 dB (-79.9%) / RMS -32.9%`）、`id-load` 与 `set-zero`；
    - **高阶 FOC、Bode 扫频与跨机型自适应 `verify-motion`**：18 V 母线实机弱磁 + 过调制（`26.18 → 27.19 rad/s`, `id -0.245 → -0.000 A` 零锁死退饱和）、低速死区补偿验证、CLI `bode` 实测 20 kHz 电流环宽带 `-3 dB` 带宽 **`919.2 Hz`**（`peaking +0.77 dB`）与 `5..80 Hz` 机械刚体 `-20 dB/dec` 频响（`notches=[]` 无误报）；`verify-motion` 自动匹配 `direct_drive` 一次全过（OTG `0.55%` 超调 / `0.01 rad`、MIT RMS `0.0058 rad`、DOB `-78.7%`、碰撞 `31.4 ms` 急停 + 黑匣子恢复）；
    - **安全保护边界与纯无感闭环**：程控电源实测欠压 UV（`8.99 V` 跳闸 `0x00000008` + 活跃期拒清 + 恢复）、过压 OV（`34.50 V` 跳闸 `0x00000004` + 恢复）、通信看门狗断连（`250 ms` 锁存 `0x00000400` + 低侧阻尼刹停 + 恢复）；纯无感 `FUSION_MODE_SENSORLESS=2` 零速 I/F 起动无扰切入 Ortega 闭环（`10.004 rad/s`, 0 故障）；
  - 产线一键 CLI 工具见[5D 产线标定与验收 CLI 指南](../guides/commission_cli.md)。
- **尚未覆盖实机验证与后续方向（明确标识）**：
  - AT32F456 同步升级新固件实机回归及运行中断编热降级实机验证；
  - 带载大电流工况下的热保护、I²t 降额、硬件刹车 `BKIN` 与长期温升实机验收；
  - 双轴或多轴产品（`axes > 1`）的真机并发调度与多节点 `proto_mit_can` 高负载压测。
