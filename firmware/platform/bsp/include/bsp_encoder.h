/**
 * @file bsp_encoder.h
 * @brief 两板共用的编码器采样接口，可选择16位或21位单圈计数。
 */
#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_ENCODER_ANGLE_INVALID UINT32_MAX

#ifdef __cplusplus
extern "C"
{
#endif

    /** @brief 角度输出的计数位宽；不改变SPI帧或传感器的真实分辨率。 */
    typedef enum
    {
        BSP_ENCODER_16BIT = 16, /**< 0..65535对应一圈，现有控制环使用此格式。 */
        BSP_ENCODER_21BIT = 21  /**< 0..2097151对应一圈。 */
    } BspEncoderResolution;

    /**
     * @brief 发起本拍角度读取，返回时读回传输已经启动。
     * @note 与 ReadAngle 成对调用，不屏蔽中断。AT32 从本次事务启动开始计时。
     */
    void BspEncoder_Begin(void);

    /**
     * @brief 等待已发起的传输完成，释放片选并直接返回角度。
     * @param resolution 选择BSP_ENCODER_16BIT或BSP_ENCODER_21BIT输出计数格式。
     * @return 16位时为0..65535，21位时为0..2097151。AT32 传输超时、状态异常或
     *         CRC 不匹配时返回 BSP_ENCODER_ANGLE_INVALID。
     * @note 必须先 Begin。STM32G4 沿用原传输流程。
     *       MT6835提供真实21位；TLE5012B的15位原始值按所选格式左移补零。
     *       不做方向、零位或LUT修正；现有控制算法应显式选择16位。
     */
    uint32_t BspEncoder_ReadAngle(BspEncoderResolution resolution);
#if defined(FIRMWARE_TARGET_AT32_OFF)
    /**
     * @brief AT32 快拍读取同一次 ReadAngle 的原始 MT6835 帧。
     * @return 完整帧含角度、状态和 CRC；未完成时返回 UINT32_MAX。
     */
    uint32_t BspEncoder_ReadCompletedFrame(void);

    /**
     * @brief 校验一帧 MT6835 原始数据的状态与 CRC。
     * @param frame 包含角度、三位状态与 CRC 的 32 位原始帧。
     * @return 状态为零且 CRC 匹配时返回 true。
     */
    bool BspEncoder_FrameValid(uint32_t frame);
#endif

#ifdef __cplusplus
}
#endif

#endif /* BSP_ENCODER_H */
