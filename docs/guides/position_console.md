# 单轴手动位置控制台

[`position_console.py`](../../tools/bench/position_console.py) 使用 CAN 执行单轴手动位置目标。
它不是自动回零程序，不搜索限位或机械端点，也不会改写机械零位。连接后保持原状态，只有
`start` 命令发起普通位置模式并保持当前实测位置；不使用主机不限位启动标志。

## 坐标与配置

控制台核对台架 UID、APP 身份、位置模式及 CAPS bit26。该能力表示 Type108 默认反馈及
Type116 位置目标均为**输出轴**坐标，详见[输出坐标协议](../protocols/README.md#输出坐标反馈-v2)。
未声明该能力的旧固件直接拒绝，不根据版本号猜测坐标。

台架 JSON 的必要字段如下。UID、SDK 路径和行程必须由本次台架实际确认，不能照抄占位值。

```json
{
  "node": 6,
  "uid": "本次板卡的24位十六进制UID",
  "can_dll": "本机适配器SDK路径",
  "zero_output_mrad": 0,
  "max_output_deg": 5.0
}
```

`zero_output_mrad` 是在当前设备输出坐标中确认的台架零点，单位 mrad，须为有效 i32 整数。
`move` 的参数是相对这个台架零点的输出角度（度）。控制台发送
`zero_output_mrad + round(radians(angle) × 1000)`，不再乘减速比；显示实测角度时也不除减速比。
例如零点 100 mrad、输入 `move 1` 时发送 117 mrad，即约 1° 的输出位移，线路分辨率为 1 mrad。

含旧 `zero_motor_mrad` 的配置会明确拒绝，即使同时包含新字段也不接受。迁移时重新确认当前
输出坐标中的零位，删除旧字段后填写 `zero_output_mrad`；不要只将旧值除减速比或改字段名，
因为安装方向和输出原点也参与换算。旧配置的 `ratio` 不再参与控制计算。
设备零位、安装关系或标定改变后须重新确认；软件零位的绑定要求见[坐标指纹](../protocols/README.md#坐标指纹-v1)。

## 操作与边界

在已经确认电机、供电、机械行程和固件的台架运行：

```powershell
python tools/bench/position_console.py --bench outputs/bench/position.json
```

命令依次为 `start`、`move <角度>`、`status`、`stop`、`quit`。启动前检查 IDLE、NONE、零故障和
有效位置，且实测输出角度必须在 `±max_output_deg` 内。目标也必须在这个区间内；非法值不发送。
运行时每次续发目标后检查状态、模式和故障，通信应答期限为 220 ms，空闲输入轮询间隔为 80 ms。
退出或异常时沿用 STOP 加状态回读，只有确认 IDLE/FAULT 且模式 NONE 才报告已停止。

该工具没有独立速度数值阈值、运行中实际行程监控、堵转判断或自动回零任务超时；上述目标范围
不是机械无过冲保证。五项保护和设备租约仍由固件执行。只有告警及其对应缺值不会让已有会话
自动 STOP；首次 START 仍需要有效位置。不要把持续续发目标当成回零任务已经取得进展。

## 故障记录

`status` 和状态/模式/故障/有效位变化时，标准输出新增一行 JSON 诊断记录，包含主机单调时间、
UID、节点、APP 版本、硬件版本、`fault_bits`、`valid_bits`、`warning_bits`、中文描述及完整
`raw_feedback_hex`。可将终端输出另存为本次台架记录；正常重复反馈不逐帧打印。

必须区分字段：`fault_bits=0x00001000` 是 offset4 的通用故障组，不能仅据此断定唯一内部首因；
offset24 高四位中的 bit12 会解码成 `warning_bits=0x1`，表示快采样停更，可能同时有
`fault_bits=0x00000000`。bit16 的母线过流/旧绕组热兼容名称根据实读 APP 版本和硬件版本区分。
日志保留原始45字节，未改变协议 ABI，也不会自动清除故障或复位设备。

离线回归入口为 [`test_position_console.py`](../../tests/unit/test_position_console.py)，不打开 CAN 或调试器。
