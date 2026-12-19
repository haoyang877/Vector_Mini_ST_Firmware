#ifndef PLATFORM_SENSORS_SENSOR_INTERNAL_H
#define PLATFORM_SENSORS_SENSOR_INTERNAL_H

#include "sensor_port.h"

/*
 * platform/sensors 内部前端与观测器解耦契约：
 * - encoder_frontend.c：负责硬件编码器帧解析（SPI 绝对磁编 / ABZ / 120° 霍尔 / 线性霍尔）与 XIP LUT 线性化；
 * - sensor_fusion.c：负责纯数学 32-bit 零漂多圈追踪、20 kHz 三阶 ESO / 二阶 PLL 测速与双编锁定监护；
 * - 禁止向 sensors 层外部暴露。
 */

const SpiAbsChipProfile *SensorFrontend_DefaultSpiProfile(void);

static inline bool SensorFrontend_IsHallSwitch(const SensorFusionContext *ctx)
{
#if CFG_ENABLE_SENSOR_HALL_SWITCH
    return ctx->rotor_kind == SENSOR_KIND_HALL_SWITCH;
#else
    (void)ctx;
    return false;
#endif
}

static inline bool SensorFrontend_AbzIndexLocked(const SensorFusionContext *ctx)
{
#if CFG_ENABLE_SENSOR_ABZ
    return ctx->rotor_kind == SENSOR_KIND_ABZ_QUAD && ctx->abz_index_locked;
#else
    (void)ctx;
    return false;
#endif
}

void SensorFrontend_ReadRotorFast(
    SensorFusionContext *ctx, uint8_t axis, float dt_s, bool observer_valid, SensorRaw *raw);

void SensorFrontend_CaptureOutputHall(SensorFusionContext *ctx, const uint16_t raw_adc[]);

uint32_t SensorFrontend_LinearizeU21(const SensorCalibView *calib, uint32_t directed_u21);

bool SensorFrontend_StepHallFeedback(SensorFusionContext *ctx,
                                     uint16_t lin_q15,
                                     float inv_pp,
                                     AxisFeedback *out_fb);

bool SensorFrontend_ComputeLinearHallAngle(const SensorCalibView *calib,
                                           uint16_t sin_raw,
                                           uint16_t cos_raw,
                                           float *out_angle_rad);

#endif /* PLATFORM_SENSORS_SENSOR_INTERNAL_H */
