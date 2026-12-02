# YG 电机工装 v1.5.0（Windows x64）

核对日期：2026-12-02。本页只对应独立命令行工装；当前Qt生产界面见[操作指南](../architecture/qt_production_design_v1.md)。
工具版本取自 `commission_motor.py`，参数规则仍为v1.3.0；随包固件由打包时所选bundle决定。
使用前须核对本包manifest和设备回读，文件名不代替实际版本。

解压整个 ZIP 到可写目录，双击 `YG-Motor-Commission-v1.5.0.exe`。随包提供 AT32F456 的 Loader + APP、参数生成器、USB-CAN FD 接口库和运行库。工位需要 SEGGER J-Link 软件及 USB 驱动、USBCANFD-200U 适配器驱动。退出占用同一适配器或探针的调试软件，连接 SWD 和 CAN FD（默认物理通道 1，1 Mbit/s / 5 Mbit/s）。

## 交付文件

| 项目 | 文件名或位置 |
|---|---|
| Windows 烧录工具 | `YG-Motor-Commission-v1.5.0.exe`，文件属性和 `--version` 均显示工具版本 |
| 固件大包 | `firmware/*FULL*.hex`，由所选bundle提供 |
| 六轴同向初装预设 | `parameters/` 下每轴一份，文件名含轴名、型号、节点和参数版本，如 `YG-Params-PITCH-YQ-5740-0x06-v1.3.0-preset.bin` |

参数 v1.3.0 保留 Lift（0x08），其运行、标定和行程参数与 PITCH 相同。原整车地址表也将 0x08 分配给 BMS，两者共用 CAN 总线时需使用不同地址。PITCH 和 Lift 的默认运行限速为输出轴 30 rad/s，Flash 记录格式为 schema14。默认设置直接使用随包预设，自定义限速时，工装按同一版本规则生成本机记录。六轴使用各型号产品预设的普通电流限值；热模型与热参数输入已删除。标定前备份和标定后读回文件名中的版本标识工装采用的参数规则，具体样机和本次内容由 UID 目录及运行记录标识。

## 初装一台电机

1. 将可连续旋转的电机接到对应的 AT32F456 空板，接通工装供电。选择 **1 烧录 + 配参 + 标定**。
2. 选择实际轴。左轮、右轮、ROLL 对应 HT8115-4；PITCH 和 Lift（0x08）对应 YQ-5740，YAW 对应 YQ-5708，三个减速轴均为 40:1。工装要求电机正转时原始编码器增加（同向），编码器反向位固定为 0。输入输出轴限速（rad/s）。PITCH 和 Lift 默认运行上限为输出轴 30 rad/s，对应 40:1 电机轴 1200 rad/s。六轴标定期间均按输出轴双向 40 rad/s 检查编码器测速，超限立即关相并报告本次标定失败。扫圈目标为左轮、右轮、ROLL 各 15 rad/s，PITCH 和 Lift 各 0.6 rad/s，YAW 0.75 rad/s（均为输出轴）。
3. 工装按所选轴生成配套参数，普通电流限值使用所选型号预设。调整输出轴限速时同样自动配参，不再接受 `--thermal` 或 `--bench-thermal`。
4. 输入 Y 后开始。工装核对大包、绑定板卡 UID、烧录并回读 Flash、核对 APP 的活动型号和参数，再通过 CAN 发起角度标定。PITCH、Lift 和 YAW 运行编码器与输出 Hall 联合标定，直驱轴依次执行编码器 LUT 和电气零位。看到标定结果、曲线文件和记录路径后可换下一台。

选择 **2 仅烧录配参** 可以分工位操作。选择 **3 已配板重新标定** 先检查板上已确认的型号和编码器方向，反向记录在发起标定前被拒绝，适用于同一装配、同一版本的 APP。初装对空板及同一中断安装计划开放；已有其他固件或参数时保留原板内容。机械零位需有已知的机械参考位置，工装只标定电气零位。

Windows 多层解压目录支持长路径。若需沿用其他目录的安装备份，可用 `--out` 指向原来的 `records` 目录。

每次完成后，窗口显示板卡 UID、电气零位、方向、参数 CRC32、停机状态和补偿曲线峰峰值。`records/<UID>/<时间>/` 下保存结果 `result.json`、标定前后两份带版本的参数 BIN、角度曲线 `angle-calibration.png` 和 1,024 点数据 `angle-calibration.csv`。曲线取自本次 Flash 回读，纵轴为原始角减校正角（°）。直驱轴绘制电机编码器曲线，PITCH、Lift 和 YAW 另绘输出轴 Hall 曲线。初装中断后保留整个 records 目录，以原包、原配置重试。初装已成功、CAN 标定失败时，排除故障后选择 3 即可。结果须同时满足本次标定票据已保存、回读的标定标志有效、控制器空闲无故障和六路关断。

## 命令行

在解压目录的 PowerShell 中运行：

```powershell
.\YG-Motor-Commission-v1.5.0.exe --check
.\YG-Motor-Commission-v1.5.0.exe --operation full --axis pitch --speed 30
.\YG-Motor-Commission-v1.5.0.exe --operation calibrate --axis pitch
.\YG-Motor-Commission-v1.5.0.exe --export-curves "上一次标定目录\result.json"
```

第二条示例适用于同向的 PITCH 台架样机。`--channel 2` 切换到 CAN 第二物理通道，`--probe` 可选择探针序号。`--check` 完全离线，校验大包与 AXF 并实际生成六轴的同向记录并与包内参数逐字节比较。其余选项见 `--help`。

实际版本、固件来源及构建状态以本包firmware/summary.json为准。manifest.json 列出交付文件的 SHA-256。

参数规则 v1.3.0 对应 AT32 APP 1.12.0 / STM32 APP 1.8.0 起的热功能退役契约：记录旧热参数区 2240–2267 字节写零且读时忽略。CAN Type190/191 尺寸不变，分别保留 16–43 / 12–39 字节为零；旧非零热参数写入会被拒绝。新客户端只对已识别的新版本准备型号配置，旧版本仍可读取。降级旧固件前应恢复旧版备份，不可复用新零槽记录。旧 v1.0.0–v1.2.0 标定报告仍可导出曲线。
