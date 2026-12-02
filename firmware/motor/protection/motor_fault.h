#ifndef MOTOR_FAULT_H
#define MOTOR_FAULT_H
#include "application_config.h"
#include "motor_types.h"
#include "motor_config.h"
#include "foc.h"
#include "encoder_feedback.h"

#if MOTOR_FIVE_PROTECTIONS_ENABLED
/** @brief 保护窗口索引，电气源按同拍首因顺序排列。 */
typedef enum
{
    MOTOR_PROTECTION_OVERVOLTAGE,
    MOTOR_PROTECTION_UNDERVOLTAGE,
    MOTOR_PROTECTION_PHASE_OVERCURRENT,
    MOTOR_PROTECTION_BUS_OVERCURRENT,
    MOTOR_PROTECTION_MOTOR_OVERTEMPERATURE,
    MOTOR_PROTECTION_COUNT
} MotorProtectionSource;

/** @brief 本次新样本的来源，决定访问的联合体成员及使用的时基。 */
typedef enum
{
    MOTOR_PROTECTION_SAMPLE_ELECTRICAL,
    MOTOR_PROTECTION_SAMPLE_TEMPERATURE
} MotorProtectionSampleKind;

/** @brief 一次新的电气或温度测量。 */
typedef struct
{
    MotorProtectionSampleKind kind;
    union
    {
        struct
        {
            const FocState *foc;
            uint32_t cycles;
        } electrical;
        struct
        {
            float celsius;
            uint32_t time_ms;
        } temperature;
    } value;
} MotorProtectionSample;

/** @brief 单个保护源的锁存与驻留窗口，时基由对应样本来源决定。 */
typedef struct
{
    uint32_t since;
    bool timing;
    bool latched;
    bool recovered;
} MotorProtectionDwell;
#endif

/** @brief 每轴保护恢复证据，初始化时全部清零。 */
typedef struct
{
#if MOTOR_FIVE_PROTECTIONS_ENABLED
    MotorProtectionDwell dwell[MOTOR_PROTECTION_COUNT];
    uint32_t last_electrical_cycles;
    uint32_t last_temperature_ms;
    bool has_electrical_sample;
    bool has_temperature_sample;
#else
    uint16_t overcurrent_ticks;
#endif
} MotorFaultRecovery;
/**
 * @brief 向所属电机对象报告故障，保留首个控制故障。
 * @param motor 调用方拥有的电机状态；NULL 不产生写入。
 * @param error 非零单故障值，与通信同值；MOTOR_FAULT_NONE 不清除锁存。
 * @note 控制上下文调用；不启动、不清错，调用方随后执行快速关断。
 */
void MotorFault_Report(MotorControlState *motor, MotorFaultCode error);
#if MOTOR_FIVE_PROTECTIONS_ENABLED
/**
 * @brief 按本次新样本推进对应保护的触发或恢复窗口，并报告新故障。
 * @param recovery 本轴保护窗口，非空且已初始化。
 * @param motor 本轴故障字，由调用方持有。
 * @param sample 非空的新样本视图；kind 指定的成员必须有效，电气 foc 指针非空。
 * @return 有新锁存源时返回 true；未知来源返回 false 且不修改状态。
 * @note 电气样本由 ADC 调度，cycles 为采样时的 DWT 周期数；温度样本由监督调度，
 *       time_ms 为本次读取的毫秒时间。无效读数传入非有限值，不得重复提交缓存温度。
 *       调用方在返回 true 的同拍执行关相。温度窗口更新及关相由调用方在
 *       短全中断临界区提交；本函数不读取硬件、不改变执行上下文。
 */
bool MotorFault_Update(MotorFaultRecovery *recovery,
                       MotorControlState *motor,
                       const MotorProtectionSample *sample);
/**
 * @brief 缺少完整 ADC 转换时，中断所有电气窗口并撤销电气恢复资格。
 * @param recovery 本轴保护窗口。
 * @note ADC 或已排除 ADC 并发的监督调用，保留锁存及其他来源窗口。
 */
void MotorFault_BreakElectricalContinuity(MotorFaultRecovery *recovery);
/**
 * @brief 取得所有已锁存保护的统一故障位图。
 * @param recovery 本轴保护窗口。
 * @return 各故障值直接按位或组合，与通信fault_bits同值。
 * @note 调用方负责执行上下文之间的快照一致性。
 */
uint32_t MotorFault_GetProtectionBits(const MotorFaultRecovery *recovery);
/**
 * @brief 判断全部已锁存保护的恢复资格与源数据新鲜度。
 * @param recovery 本轴保护窗口。
 * @param now_cycles 当前内核周期时钟。
 * @param now_ms 当前毫秒时钟。
 * @return 全部已锁存保护均恢复且足够新鲜时返回 true。
 * @note CLEAR 最终判定由调用方使用全中断临界区。
 */
bool MotorFault_ProtectionsRecovered(const MotorFaultRecovery *recovery,
                                     uint32_t now_cycles,
                                     uint32_t now_ms);
/**
 * @brief 清除已恢复的锁存窗口，保留其他源尚未触发的计时。
 * @param recovery 本轴保护窗口。
 * @note 仅在 CLEAR 原子提交成功后于同一全中断临界区内调用。
 */
void MotorFault_ClearProtections(MotorFaultRecovery *recovery);
/**
 * @brief 检查新会话的电气测量是否有限且在瞬时启相范围内。
 * @param foc 本轴电气测量。
 * @return 电压、三相和母线电流同时合格时返回 true。
 * @note 调用方另外判断采样及校零资格；运行过程中不使用此检查。
 */
bool MotorFault_ElectricalCanStart(const FocState *foc);
#else
/**
 * @brief 推进所属故障恢复的驻留证据。
 * @param recovery APP 独占的恢复计数。
 * @param foc 本次三相电流测量，A。
 * @param error 当前锁存故障。
 * @note 2 kHz 监督调用，保留原计数和阈值。
 */
void MotorFault_UpdateRecovery(MotorFaultRecovery *recovery,
                               const FocState *foc,
                               MotorFaultCode error);
#endif
/**
 * @brief 按源恢复矩阵确认显式 CLEAR 的条件。
 * @param configuration 活动配置只读视图；本次调用期间须保持稳定。
 * @param recovery 所属驻留证据，只读。
 * @param foc 稳定的母线电压测量，单位 V。
 * @param encoder 所属反馈健康。
 * @param error 需要确认的单故障值，与通信同值。
 * @param samples_fresh 本次监督已获得新的有效快环测量。
 * @param maintenance_released APP 已确认维护借用和工作区释放。
 * @return 源已恢复或终止型失败已释放且可显式重试时返回 true。
 * @note 无 I/O，不清错；模式准入仍独立检查全部校准标志。
 */
bool MotorFault_SourceRecovered(const MotorConfiguration *configuration,
                                const MotorFaultRecovery *recovery,
                                const FocState *foc,
                                const EncoderState *encoder,
                                MotorFaultCode error,
                                bool samples_fresh,
                                bool maintenance_released);
#endif
