# 双板编码器链路与职责

核对日期为 2026-12-02。公开契约见[bsp_encoder.h](../../firmware/platform/bsp/include/bsp_encoder.h)，
当前边界

```c
void BspEncoder_Begin(void);
uint32_t BspEncoder_ReadAngle(BspEncoderResolution resolution);
```

工程选择本板MCU的encoder_spi.c，直接定义上述角度函数和初始化函数；AT32还提供下述已完成帧诊断读取。
初始化、SPI/DMA读写、片选和启停全部归MCU。BSP仅保留公开声明，没有通用逻辑或转发文件。
应用统一先Begin，再ReadAngle；方向、LUT、零位、速度和多圈计算保留在motor层。
读取时选择`BSP_ENCODER_16BIT`或`BSP_ENCODER_21BIT`，分别使用65536或2097152计数表示一圈。
现有控制算法显式选择16位；不能把21位结果直接截断成16位使用。

| 项目 | AT32F456 + MT6835 | STM32G4 + TLE5012B |
| --- | --- | --- |
| 传输 | SPI2模式3、16位、32分频，DMA2三个半字 | SPI2模式1、16位、32分频；读回前释放MOSI，完成恢复 |
| 命令 | 0xA003 | 0x8021 |
| 角度 | 16位返回ANGLE[20:5]；21位拼合ANGLE[20:0] | 原15位左移1位或6位，不增加真实精度 |
| 对外单位 | 由参数选择16位或21位单圈计数 | 由参数选择16位或21位单圈计数 |
| 失败处理 | DMA/SPI 超时、芯片状态非零或 CRC 不匹配时返回 `BSP_ENCODER_ANGLE_INVALID` | 沿用设备原始角度读取流程 |

AT32 使用 180 MHz APB1，SPI2 SCK 为 5.625 MHz，三个半字的线上时间约 8.53 µs。
驱动从发起传输起使用两倍线时（3072 个 DWT 周期，约 17.07 µs）限制等待，超时后释放片选并清理 DMA/SPI，再允许下一拍重新读取。
BSP 以角度及状态三个字节计算 CRC-8（多项式 0x07、初值 0）。

AT32的收发缓冲使用`Mt6835TxFrame`/`Mt6835RxFrame`描述，每帧6字节。
DMA直接访问结构体地址，以三个16位字传输，不经过额外拷贝。

| 字序号 | 发送字段 | 接收字段 |
| --- | --- | --- |
| 0 | `command`：0xA，`address`：0x003 | `ignored`：命令阶段，不使用 |
| 1 | `dummy[0]`：0 | `angle_high`：ANGLE[20:5] |
| 2 | `dummy[1]`：0 | `angle_low`：[15:11]，`status`：[10:8]，`crc`：[7:0] |

命令、地址、角度低位、状态和CRC均可直接按字段访问；位域按AT32小端16位存储布局定义。
结构大小和非位域字段偏移由编译期检查约束，位域映射另用本机测试与ARMCC常量字节核对。
AT32 校验通过后，16 位模式返回 `angle_high`，21 位模式返回 `(angle_high << 5) | angle_low`。
芯片原始角度为21位；寄存器定义见
[MT6835手册第26、32页](https://www.magntek.com.cn/upload/pdf/202407/MT6835_Rev.1.3.pdf)。

位宽选择示例（每次读取均需与Begin配对）：

```c
BspEncoder_Begin();
uint32_t angle21 = BspEncoder_ReadAngle(BSP_ENCODER_21BIT);
if (angle21 != BSP_ENCODER_ANGLE_INVALID)
{
    float degrees = (float)angle21 * (360.0f / 2097152.0f);
    use_angle(degrees);
}
```

该值为传感器单圈角度，未做方向、零位或LUT修正。

## AT32 已完成帧与诊断

`BspEncoder_ReadCompletedFrame()` 在同一次 ReadAngle 完成后、下一次 Begin 前读取已完成DMA帧。
返回值的bit31～11为21位角度，bit10～8为3位状态，bit7～0为CRC8。
板级快拍保存诊断帧。校验失败时仍保留已接收的原始帧，传输超时返回 `UINT32_MAX` 代表该拍没有完整诊断帧。
AT32 的无效角度撤销本拍 `Encoder_IsOnline` 资格并保留最后可信数值和多圈基准。下个有效帧恢复角度并重启速度估计。
声明见[生产头](../../firmware/platform/bsp/include/bsp_encoder.h)，消费见
[AT32板级入口](../../projects/at32f456/application/main.c)。
