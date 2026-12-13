#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "application_config.h"
#include "motor_types.h"
#include "position_control.h"
#include "position_otg.h"
#include "speed_feedforward.h"
#include "encoder_feedback.h"
#include "foc.h"
#include "flux_observer.h"
#include "pi_controller.h"

#if MOTOR_POSITION_STOP_SHAPER_ENABLED
/** @brief 延迟线按 1 kHz 保留参考；外环按原节拍读取插值后的抽头。 */
enum
{
    POSITION_STOP_SHAPER_SAMPLE_TICKS = CASCADE_POSITION_LOOP_FREQ / 1000U,
    YAW_STOP_SHAPER_HALF_SAMPLES = 116U,
    PITCH_STOP_SHAPER_LOW_HALF_SAMPLES = 182U,
    PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES = 67U,
    POSITION_STOP_SHAPER_MAX_DELAY_SAMPLES =
        2U * (PITCH_STOP_SHAPER_LOW_HALF_SAMPLES + PITCH_STOP_SHAPER_HIGH_HALF_SAMPLES)
};

/** @brief 位置外环独占的延迟轨迹历史。切换模式时丢弃旧历史，不刷新缓冲的字节。 */
typedef struct
{
    PositionOtgReference
        history[POSITION_STOP_SHAPER_MAX_DELAY_SAMPLES + 1U]; /**< 原始 p/v/a 历史。 */
    float rest_position_rad; /**< 延时窗口启动前的静止位置，rad。 */
    uint16_t write_index;    /**< 下一条原始参考的写入下标。 */
    uint16_t sample_phase;   /**< 当前样本内的位置外环拍号。 */
    uint16_t count;          /**< 当前有效历史条数，上限为缓冲容量。 */
    uint16_t tail_ticks;     /**< 到位前剩余整形拍数，零表示没有待处理的尾段。 */
    bool armed;              /**< 已获得合法的静止起点。 */
} PositionStopShaper;
#endif

/** @brief 调用方独占的外环及前台位置规划状态。 */
typedef struct
{
    volatile bool reset_requested;
    bool ready;
    MotorControlMode mode;
    PositionOtg position_otg;
    SpeedFeedforwardState speed_feedforward;
    PositionCascadeState cascade;
    /* 外环单线程独占的级联参数组装槽，避免在 PendSV 栈帧分配大配置结构体。 */
    PositionCascadeConfig cascade_config;
#if MOTOR_POSITION_STOP_SHAPER_ENABLED
    PositionStopShaper stop_shaper; /**< 仅 AT32F456 的 Pitch/Yaw 位置模式使用。 */
#endif
} MotorOuterLoop;

/* 控制功能与外环入口；显式借用所属对象，不依赖服务命令或APP生命周期。 */

/**
 * @brief  外环 慢拍：位置级联与速度 PI 直接执行并发布电流参考。
 * @param configuration 只读活动配置。
 * @param  motor 电机控制状态。
 * @param  pi 速度环控制器（速度模式使用）。
 * @param  encoder 编码器状态。
 * @note 仅由外环执行上下文调用；本函数是位置/速度外环输出的唯一写者，
 *       20 kHz 快环只读取 motor_state.iq_target_a。
 * @param outer 调用方持有的实例状态。
 */
void MotorOuterLoop_SlowTick(MotorOuterLoop *outer,
                             const MotorConfiguration *configuration,
                             MotorControlState *motor,
                             PiController *pi,
                             EncoderState *encoder);

/**
 * @brief  查询外环是否就绪：供快速环启动确认使用。
 * @return 就绪返回 true；只读取外环自有状态。
 * @param outer 调用方持有的实例状态。
 */
bool MotorOuterLoop_IsReady(const MotorOuterLoop *outer);
/**
 * @brief  请求外环在下一慢拍复位控制与就绪状态。
 * @note 模式切换与故障入口调用；可在非快速环上下文调用。
 * @param outer 调用方持有的实例状态。
 */
void MotorOuterLoop_RequestReset(MotorOuterLoop *outer);
/**
 * @brief 选择反馈/开环角度和电流/电压控制律，再执行共用FOC流水线。
 * @param configuration 只读活动配置。
 * @param foc 电流环对象。
 * @param motor 可写运行对象，不含配置。
 * @param encoder 编码器状态。
 * @param observer 磁链观测器。
 * @return 当前功能事实，下一任务由主状态机决定。
 * @note 仅运行组装层在 20 kHz 调用；须先确认无故障且处于 STARTING/RUNNING。
 *       不反查生命周期、不选择维护、不启相，终态交给主状态机复核。
 */
MotorTaskResult MotorControl_Step(const MotorConfiguration *configuration,
                                  FocState *foc,
                                  MotorControlState *motor,
                                  EncoderState *encoder,
                                  FluxObserverState *observer);
#endif
