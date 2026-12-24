# 5D 通用平台构建与产线标定 CLI 指南

核对日期：2026-12-24。本页说明 `tools/` 下 5D 通用电机驱动平台的离线门禁、交叉构建、一键桌面 HIL 回归及产线标定/验收 CLI 使用契约。架构细节见[5D 通用电机驱动平台架构设计](../architecture/motor_platform_v5.md)。

## 工具清单

| 脚本 | 职责 | 是否接触硬件 |
| --- | --- | --- |
| [gen_product.py](../../tools/gen_product.py) | 读取 `products/<name>/product.yaml` 与 `params.def`，生成产品配置头、编译清单与 72 项参数字典 JSON | 否 |
| [armclang_build.py](../../tools/armclang_build.py) | Keil AC6 公共交叉编译、链接、`.map/.htm` 解析与官方 Loader OTA 离线打包校验引擎 | 否 |
| [build_at32f456.py](../../tools/build_at32f456.py) | 声明式 AT32F456 双目标构建入口（复用 `armclang_build.py`） | 否 |
| [build_stm32g431.py](../../tools/build_stm32g431.py) | 声明式 STM32G431 双目标构建入口（复用 `armclang_build.py`） | 否 |
| [verify.py](../../tools/verify.py) | 执行 9 项离线门禁（89 文件 5 层 DAG、32 头严苛警告、`.uvprojx`/契约同步、25/25 UBSan 仿真、声明式预算双 MCU 构建 + OTA + 低余量预警、30 单测、Ruff、文档卫生） | 否 |
| [release.py](../../tools/release.py) | 干净工作树发布流水线：自动核验 9/9 门禁、双 MCU `.bin`/OTA 包 SHA-256 及相对基线的体积/SRAM/栈深增量并输出 `release_manifest.json` | 否 |
| [esc_sdk](../../tools/esc_sdk/__init__.py) | 公共 Python 上位机 SDK（拆分 `params` / `protocol` / `client` / `analysis` / `motion` / `hil` / `mock_transport`，供 CLI 与 Servo Studio 共用） | 否（按注入总线而定） |
| [commission_cli.py](../../tools/commission_cli.py) | 5D 产线一键巡检、参数管理、标定编排、齿槽对比、一键桌面 HIL 回归（`hil-bench`）与 CAN-FD OTA 升级（复用 `esc_sdk`） | 仅显式传入 `--dll` 的实机子命令 |
| [servo_studio.py](../../tools/servo_studio.py) | 零依赖本地 Web 可视化调试台（5D Servo Studio，直接依赖 `esc_sdk` 与 [studio_ui.html](../../tools/studio_ui.html)） | 仅用户在网页点击实机「连接」后 |

## 离线构建与自检

在配置好锁定的 Python 环境（含 `ziglang` 与 `ruff`）后，以下命令全程离线执行，不触碰任何硬件：

```powershell
# 1. 运行 5D 平台 9 项离线门禁与 AT32F456 / STM32G431 双芯片构建校验
python tools/verify.py

# 2. 离线列出全部 5D 参数字典（直接解析 platform/runtime/params.def）
python tools/commission_cli.py params list

# 3. 离线运行内置仿真节点全流程自检（身份、6 项标定、齿槽频谱验收与 JSON 报告）
python tools/commission_cli.py check-offline --out outputs/commission_cli_offline_check.json

# 4. 零硬件离线演练一键桌面 HIL 回归套件并生成 JSON + 单页 HTML 体检单
python tools/commission_cli.py hil-bench --mock --node 7 --profile yaw_40to1 `
  --out outputs/hil/mock_report.json --html outputs/hil/mock_report.html

# 5. 在干净工作树上执行离线发布校验与相对基线增量审计
python tools/release.py --out outputs/release/release_manifest.json
```

## 实机命令与安全前置条件

所有在线命令共享统一 CAN-FD 总线参数（默认仲裁 1 Mbps / 数据 5 Mbps、通道 0；连接 STM32G431 原板时显式传入 `--arb-bps 500000 --data-bps 2000000`，OTA 升级传入 `--target vector_mini_st_g431`），不硬编码任何工作站绝对路径或设备序号：

- 必须显式传入 `--dll <ControlCANFD.dll 路径>` 与 `--node <1..127>`；
- 推荐传入 `--expected-uid <24 位十六进制 12B UID>` 防止总线误操作邻近节点；
- 凡会令电机旋转或输出微激励的命令（含转动任务的 `calibrate`、`verify-cogging`、`verify-motion` 与 `scope --pulse-torque-nm`），**必须显式传入 `--confirm-motion-safe`** 确认机械无干涉；
- 执行过程中遇到设备故障、通信超时或人为 `Ctrl+C` 中断时，CLI 会在 `finally` 中自动发送 `Type 160 op=2` 取消标定与 `Type 110 STOP` 关波，并在闭环验收结束后自动恢复临时修改的 Page B 参数。

### 常用产线命令示例

```powershell
# 1. 只读巡检（3 页身份、能力位、44B 遥测、关键 5D 参数及可选 64B 故障黑匣子）
python tools/commission_cli.py inspect `
  --dll <ControlCANFD.dll> --node 7 --freeze-frame `
  --out outputs/inspect_node7.json

# 2. 在线读写单个 5D 参数（支持字段名或 0x01xx..0x06xx 十六进制 ID）
python tools/commission_cli.py params get cogging_comp_gain --dll <ControlCANFD.dll> --node 7
python tools/commission_cli.py params set 0x0206 1.0 --save --dll <ControlCANFD.dll> --node 7

# 3. 一键执行双编关节全流程标定并持久化机械零位
python tools/commission_cli.py calibrate `
  --dll <ControlCANFD.dll> --node 7 --suite dual-joint --set-zero `
  --confirm-motion-safe --out outputs/calib_node7.json

# 4. 齿槽补偿 OFF/ON 恒速闭环对比验收（默认 0.25 rad/s、24 槽阶次、主频 >= 12 dB 且 RMS >= 30%）
python tools/commission_cli.py verify-cogging `
  --dll <ControlCANFD.dll> --node 7 --speed 0.25 --cogging-order 24 `
  --confirm-motion-safe --out outputs/cogging_verify_node7.json

# 5. 首板安全自检（母线/噪声/编码器/三相 3ms 微脉冲极性与 KCL 平衡，不写 Flash）
python tools/commission_cli.py self-test `
  --dll <ControlCANFD.dll> --node 7 --out outputs/self_test_node7.json

# 6. 读取 20 kHz / 4 kHz DWT 实时耗时审计（含 sensor/ctrl 两段剖析，可加 --reset-peaks）
python tools/commission_cli.py diag `
  --dll <ControlCANFD.dll> --node 7 --reset-peaks --out outputs/diag_node7.json

# 7. 片上零额外 RAM 高速示波器（Type 130）：只读触发或短时力矩脉冲阶跃录波并导出交互式 HTML 频谱
python tools/commission_cli.py scope `
  --dll <ControlCANFD.dll> --node 7 --decim 1 --count 384 `
  --pulse-torque-nm 2.8 --pulse-ms 25 --confirm-motion-safe `
  --out outputs/scope_20k.json --html outputs/scope_20k.html

# 8. 依托 Type 130 示波器执行电流环 20 kHz 宽带阶跃 Bode 或机械 5..80 Hz 步进正弦 Bode 与 Notch 自动推荐
python tools/commission_cli.py bode `
  --dll <ControlCANFD.dll> --node 1 --channel 1 --arb-bps 500000 --data-bps 2000000 `
  --loop current --repeats 3 --confirm-motion-safe `
  --out outputs/bode_current.json --html outputs/bode_current.html
python tools/commission_cli.py bode `
  --dll <ControlCANFD.dll> --node 1 --channel 1 --arb-bps 500000 --data-bps 2000000 `
  --loop plant --f-min 5 --f-max 80 --points 10 --confirm-motion-safe `
  --out outputs/bode_plant.json --html outputs/bode_plant.html

# 9. 高阶运动闭环全链路验收（按传动比与负载动力学自动适配减速关节/直驱电机，OTG + MIT + 4 kHz DOB 抗扰 + 无传感碰撞/64B 黑匣子/清错恢复，自动还原参数）
python tools/commission_cli.py verify-motion `
  --dll <ControlCANFD.dll> --node 7 --clear-fault --confirm-motion-safe `
  --out outputs/verify_motion_node7.json

# 10. 通过现役 Bootloader 协议执行 CAN-FD OTA 升级并核对 CRC32 与 boot_state=1
python tools/commission_cli.py ota `
  --dll <ControlCANFD.dll> --node 7 --package <upgrade_package_dir> `
  --out outputs/ota_node7.json

# 11. 一键桌面 HIL 自动化回归（6 段闭环：可选热 OTA -> self-test/DWT -> 电流环阶跃 Bode -> 多速齿槽 A/B -> OTG/MIT/DOB -> 黑匣子与基线 Diff）
python tools/commission_cli.py hil-bench `
  --dll <ControlCANFD.dll> --node 7 --profile yaw_40to1 --confirm-motion-safe `
  --ota-pkg outputs/v5_at32/ota_pkg --baseline outputs/hil/baseline_yaw.json `
  --out outputs/hil/latest_yaw.json --html outputs/hil/latest_yaw.html
```

> `hil-bench` 内置 `yaw_40to1` / `direct_drive` / `wheel` 三套构型预设，并支持通过 `--config <custom.json>` 覆盖任意电机的测试速度档、齿槽阶次与基线退化拦截门槛；当任一阶段失败或相对 `--baseline` 出现退化（如 DWT 耗时上升 >10%、电流环带宽下降 >15%、齿槽 ON 稳速 RMS 恶化 >20% 或 `outer_overrun > 0`）时自动返回退出码 `1`。

### 预置标定套件（`--suite`）

| 套件名 | 串行任务序列 | 适用对象 |
| --- | --- | --- |
| `quick-angle` | `elec-zero -> rotor-lut` | 直驱单编轴快速角度标定 |
| `dual-joint` | `id-rl -> elec-zero -> rotor-lut -> dual-output -> cogging` | 减速双编关节标准出厂标定 |
| `direct-drive` | `id-rl -> id-flux -> elec-zero -> rotor-lut -> cogging -> id-load` | 未知直驱电机全自动出厂标定 |
| `cogging-only` | `cogging` | 已完成角度标定的轴单独更新 512 点齿槽表 |
| `full` | `id-rl -> id-flux -> elec-zero -> rotor-lut -> dual-output -> cogging -> id-load` | 完整电机 + 传感 + 齿槽 + 负载参数辨识 |

也可通过 `--tasks id-rl,elec-zero,cogging` 自定义顺序，全部可用任务名与固件 `CommissioningTaskId` 一一对应：`id-rl (1)`、`id-flux (2)`、`id-load (3)`、`rotor-lut (4)`、`elec-zero (5)`、`dual-output (6)`、`set-zero (7)`、`self-test (8)`、`cogging (9)`。

## 本地可视化 Web 调试台（5D Servo Studio）

`tools/servo_studio.py` 与 `tools/studio_ui.html` 构成零第三方依赖的本地可视化伺服调试台，完全复用 `commission_cli.py` 协议栈，默认仅监听 `127.0.0.1:8765` 且启动时保持未连接：

```powershell
# 1. 启动本地调试台并自动打开浏览器（支持实机一键切换 G431 直驱 / AT32 Yaw 关节预设）
python tools/servo_studio.py --open

# 2. 零硬件离线仿真启动（内置 40:1 双编关节仿真，可直接体验全部 6 个功能页）
python tools/servo_studio.py --mock --open
```

- **桌面级 `100vh` 三栏工作台**：极简单行顶栏 + 左侧图标导航栏 + 中央主工作区 + 右侧常驻轴姿态表盘/实时滑块/周期波形激励器 + 底部可展开实时同步波形与通信事件日志（切换调参或标定页不丢曲线）；
- **连接配置与总线扫描弹窗**：内置 `G431 直驱 (ch1 · 500K/2M · N1)`、`AT32 Yaw 关节 (ch0 · 1M/5M · N7)` 与 `离线仿真 Mock (40:1)` 三张预设卡片，支持一键扫描 CAN-FD 在线节点（`1..16`）并自动探测 `ControlCANFD.dll` 与 `outputs/**/ota_pkg`；
- **6 大核心功能页**：双屏独立物理 Y 轴专业示波器（目标 `Ref` 虚线 vs 实测 `Meas` 实线、十字准星读数、缩放平移与 CSV/PNG 导出）+ DWT/8 项自检、工程化 5D 参数中心（Quick Tune 调参卡片 + 72 项参数表 + 中文枚举下拉 + 未写入/未落盘高亮与批量写参）、产线标定与闭环验收、20 kHz 片上高速示波器与 DFT、Bode 扫频与一键 Notch、64B 黑匣子与 CAN-FD OTA；
- **强安全门禁**：所有运动控制、方波/正弦激励、扫频与运动标定均需手动打开顶部「允许运动」开关；全局红色「急停」按钮（快捷键 `Space`）及 `Ctrl+C` 退出服务时自动中止一切在途任务并下发 `Type 110` 关波停机。

## 诊断与双编计量扩展（`Type 129`）

- `op=0 / op=1`：读取 DWT 内/外环周期统计（含传感器读取耗时拆分）与 8 项首板安全自检报告（`op=1` 同步清零峰值）；
- `op=2`（`Platform5dClient.get_dual_metrology()`）：零破坏扩展 32 B 单精度浮点双编计量快照，返回转子累计角 `rotor_pos_rad`、折算关节角 `joint_pos_rad`、输出端线性霍尔绝对角 `output_abs_rad`、双编实时角差 `dual_diff_rad`（及 `arcmin/mrad`）、`iq_a` 与霍尔原始 ADC 值，供齿轮背隙与双编精度体检直接调用；
- `UpgradeClient` 在旧产线 Bootloader 因 Page A 迁至 5D `FCAL` 格式回落救援节点 `Node 1` 时，仅在**96-bit MCU UID 与 `role=2` 双重严格匹配**时自动完成救援交接，升级重启后自动切回原 APP 节点核对 `CRC32` 与 `boot_state=1`。

## JSON 证据报告契约

传入 `--out <path.json>` 后，所有子命令均落盘结构化 UTF-8 JSON 报告，包含 `mode`、`timestamp_utc`、`node`/`uid_hex`、逐项执行记录与顶层 `passed` 布尔判定。`verify-cogging` 额外记录 OFF/ON 两段稳态样本数、平均速度、去均值 RMS、非均匀时间戳精准 DFT 计算的 `target_freq_hz` 单边幅值、主频抑制 `tone_suppression_db` 及 RMS 降幅百分比。生成报告归入被忽略的 `outputs/` 目录，不提交至源码树。
