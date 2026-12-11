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

/* 前台独占的计算副本。序号在停机、复位和模式切换后用于拒绝过期结果。 */
typedef struct
{
    PositionOtg trajectory;
    PositionOtgLimits limits;
    float target_rad;
    uint32_t serial, lead_ticks;
} MotorPositionPlan;

typedef enum
{
    PLAN_IDLE,
    PLAN_QUEUED,
    PLAN_BUILDING,
    PLAN_READY,
    PLAN_INVALID
} PositionPlanState;

typedef struct
{
    MotorPositionPlan work;
    PositionPlanState state;
    uint32_t tick, apply_tick;
    float initial_position_rad;
    bool missed_deadline;
} PositionPlanQueue;

#if BSP_BOARD == BSP_BOARD_AT32F456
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

/** @brief Roll 将 48 ms 和 96 ms 抽头直接取自位置外环节拍。 */
enum
{
    ROLL_SHAPER_DELAY_TICKS = ROLL_POSITION_SHAPER_DELAY_MS * CASCADE_POSITION_LOOP_FREQ / 1000U,
    ROLL_SHAPER_TAIL_TICKS = 2U * ROLL_SHAPER_DELAY_TICKS
};

/** @brief Roll 外环独占的 4 kHz 原始轨迹，收到复位请求后作废。 */
typedef struct
{
    PositionOtgReference history[ROLL_SHAPER_TAIL_TICKS]; /**< 原始位置、速度和加速度。 */
    float initial_position_rad;                           /**< 首个静止参考的角度，rad。 */
    uint16_t index;      /**< 下一条历史的写入下标，环绕于 ROLL_SHAPER_TAIL_TICKS。 */
    uint16_t count;      /**< 有效历史的条数，零表示还未取得静止起点。 */
    uint16_t tail_ticks; /**< 到位前剩余的外环拍数。 */
} RollPositionShaper;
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
    PositionPlanQueue plan;
#if BSP_BOARD == BSP_BOARD_AT32F456
    /** 一个实例对应一个轴。Roll 与 Pitch/Yaw 的历史互斥，复位只需使旧数据失效。 */
    union
    {
        RollPositionShaper roll; /**< Roll 的全节拍历史。 */
        PositionStopShaper stop; /**< Pitch、Yaw 的毫秒历史。 */
    } position_shaper;
#endif
    uint32_t plan_serial;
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
 * @brief 从外环取走一份待计算的位置计划。
 * @param work 前台私有的写入空间。
 * @return 有新计划时返回 true。
 * @note 前台调用者须屏蔽外环直到复制完成。
 * @param outer 调用方持有的实例状态。
 */
bool MotorOuterLoop_TakePositionPlan(MotorOuterLoop *outer, MotorPositionPlan *work);

/**
 * @brief 在前台求交接时刻的状态及其到新终点的段表。
 * @param work 由 Take 获得的独占副本。
 * @return 预测与建表成功时返回 true。
 * @note 计算期间允许外环与电流环抢占。
 */
bool MotorOuterLoop_BuildPositionPlan(MotorPositionPlan *work);

/**
 * @brief 发布已计算的段表；外环仅在约定的采样边界切换。
 * @param work 前台计算副本。
 * @param valid 建表是否成功。
 * @return 本次有效段表已发布时为 true，过期、撤销或建表失败返回 false。
 * @note 前台调用者须屏蔽外环直到复制完成；撤销或过期结果直接丢弃。
 * @param outer 调用方持有的实例状态。
 */
bool MotorOuterLoop_PublishPositionPlan(MotorOuterLoop *outer,
                                        const MotorPositionPlan *work,
                                        bool valid);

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
