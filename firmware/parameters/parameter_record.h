#ifndef PARAMETER_RECORD_H
#define PARAMETER_RECORD_H

#include <stdbool.h>
#include <stdint.h>

#include "motor_config.h"
#include "linear_hall.h"
#include "output_encoder.h"
/* 参数持久化契约：InterfaceParam 是 Flash 参数区的存储布局，
 * schema 版本与字段追加规则见各字段注释；本头文件只声明布局与读写接口。
 * 字段顺序是已发布ABI，不按参数分类重排：基础配置、标定结果和兼容派生值在此编码，
 * 运行目标/积分/热历史不保存。归属、来源及计算时机见docs/architecture/parameter_sources_v1.md。 */

/* Flash 参数记录识别字，与 InterfaceParam.magic_word 配对；
 * 属于已发布 schema 的一部分，数值禁止更改。 */
#define MAGIC_WORD ((uint32_t)0x454E4332U)

#define PARAM_SCHEMA_VERSION 14U
#define PARAM_OUTPUT_ENCODER_V3 0x334e454fU

typedef struct
{
    /* 设备输入；node在线格式沿用float，运行对象使用受校验的整数地址。 */
    float node_id;
    /* 当次启动重新采集的设备偏置；旧存储值不提供本次启动资格。 */
    float currentoffset_a;
    float currentoffset_b;
    float currentoffset_c;
    /* 电机模型基础输入：来自已核实型号或实测，不由生产标签自动选择。 */
    float motor_pole_pairs;
    float motor_phase_resistance_ohm;
    float motor_d_inductance_h;
    float motor_q_inductance_h;
    float motor_flux_wb;
    /* 装配标定结果；有效位由实际任务提交，零值本身不代表已标定。 */
    uint16_t encoder_electrical_zero_q15;
    uint16_t encoder_mechanical_zero_q15;
    uint8_t encoder_calib_flag;
    uint8_t encoder_reverse;
    uint8_t encoder_reserved[2];
    int16_t encoder_linearization_lut_q15[ENCODER_OFFSET_LUT_SIZE];
    /* 电流PI默认由模型派生；有效存储值保留人工整定，不自动覆盖。 */
    float id_kp;
    float id_ki;
    float iq_kp;
    float iq_ki;
    /* 应用输入：速度/位置外环整定与包络，不与电流PI混用单位。 */
    float speed_acceleration_rad_s2;
    float speed_deceleration_rad_s2;
    float speed_kp;
    float speed_ki;
    float position_acceleration_rad_s2;
    float position_deceleration_rad_s2;
    float position_maximum_speed_rad_s;
    /* bit0 为用户配置确认，其他位必须为零。 */
    uint32_t configuration_flags;
    /* 整条记录 CRC32，计算时跳过此四字节槽。 */
    uint32_t record_crc32;
    float calibration_current_a;
    float current_limit_a;
    float speed_limit_rad_s;
    /* 退役心跳保留槽：装载忽略，导出清零，不参与控制租约。 */
    float can_hb;
    uint32_t schema_version;
    uint32_t magic_word;
    /* 原位置积分保留槽；AT32 仅识别带版本标记的 CAN 档位，默认档仍导出零。 */
    uint32_t can_bitrate_record;
    /* Appended in schema v6; identifies the current-sense scaling in Flash. */
    uint32_t current_sense_shunt_milliohm;
    /* 退役积分限值保留槽：读取忽略，导出清零。 */
    uint32_t reserved_pos_integral_limit;
    /* Appended in schema v8; legacy cascade outer-loop gains. */
    float cascade_pos_kp;
    float cascade_pos_kd;
    /* 原摩擦模型保留的20字节；只有带 Hall v1 标记的数据才解释为霍尔系数。 */
    float hall_sin_off_counts, hall_cos_off_counts;
    float hall_sin_amp, hall_cos_amp;
    uint32_t hall_tag_status;
    /* Optional AXS1 extension; legacy schema/calibration offsets are unchanged. */
    MotorAxisProfile axis_profile;
    /* schema14的保留槽和速度前馈，后续字段偏移不变。 */
    uint32_t reserved[7]; /* 保留旧记录的 28 字节槽，当前写零。 */
    uint32_t speed_feedforward_enabled;
    float speed_feedforward_gain_a_per_rad_s2;
    float speed_feedforward_acceleration_rad_s2;
    float speed_feedforward_jerk_rad_s3;
    float speed_feedforward_current_limit_a;
} InterfaceParam;

/* OEN3 扩展整体绑定电机、Hall 幅值及输出关系；前 2288 字节仍是 schema14。 */
typedef struct
{
    uint32_t magic, motor_crc32;
    OutputEncoderParams params;
    uint32_t hall_lut_status;
    int16_t hall_lut_q15[LINEAR_HALL_LUT_SIZE];
    uint32_t crc32;
} OutputEncoderRecord;

typedef struct
{
    InterfaceParam motor;
    OutputEncoderRecord output;
} MotorAxisRecord;

/**
 * @brief 从当前schema14/OEN3规范字节计算坐标指纹v1。
 * @param record 已校验或由Param_Upload/Store生成的整轴记录。
 * @return 编码器零位/方向/LUT、Hall系数/LUT及输出安装关系的CRC32。
 * @note 不含PI、电流零偏和RAM修订号；跨重启相同坐标得到相同值。
 */
uint32_t Param_CoordinateCrc(const MotorAxisRecord *record);

/**
 * @brief 编码输出轴标定扩展，绑定同次保存的电机及 Hall 参数。
 * @param record 已完成基础参数编码的整轴记录。
 * @param encoder 输出轴标定结果与零位。
 * @param hall 同次 Hall 候选对象，无 Hall 的直驱轴传 NULL。
 */
void Param_StoreOutputEncoder(MotorAxisRecord *record,
                              const OutputEncoder *encoder,
                              const LinearHall *hall);

/**
 * @brief 校验扩展并恢复输出轴参数，旧记录或减速比变化时保留初始化值。
 * @param record 基础记录已校验的 Flash 副本。
 * @param encoder 已按当前传动减速比初始化的对象。
 * @param hall 已恢复幅值/偏置的 Hall 对象；无 Hall 的直驱轴可传 NULL。
 * @return 扩展版本、CRC、基础参数绑定和系数均匹配时返回 true。
 */
bool Param_RestoreOutputEncoder(const MotorAxisRecord *record,
                                OutputEncoder *encoder,
                                LinearHall *hall);

/**
 * @brief 将本轴最近一次 Hall 标定结果加入已导出的记录，并重新计算整条 CRC。
 * @param param Param_Upload 刚生成的本机记录。
 * @param hall 已完成标定的霍尔对象，包含当前有效系数及最后一次结果。
 */
void Param_StoreLinearHall(InterfaceParam *param, const LinearHall *hall);

/**
 * @brief 从完成基本记录校验的本机参数中恢复 Hall 系数及最后一次标定结果。
 * @param param 与已装载节点匹配的有效记录。
 * @param hall 已初始化的轴对象；旧记录或系数非法时保留初值。
 */
void Param_RestoreLinearHall(const InterfaceParam *param, LinearHall *hall);

/**
 * @brief 将编译期默认配置应用到指定对象。
 * @param configuration 启动或受理 DEFAULTS 的独占配置，含编码器标定。
 * @note 调用方保证停机和独占配置；不写 Flash、不修改模式。
 */
void Param_Return_Default(MotorConfiguration *configuration);

/**
 * @brief 为工装建立未确认、无编码器标定的 AT32F456 产品配置。
 * @param node_id 产品节点 3..7。
 * @param minimum_rad 电机轴行程下界，车轮填零。
 * @param maximum_rad 电机轴行程上界，车轮填零。
 * @param speed_rad_s 电机轴运行速度上限。
 * @param configuration 输出配置，失败时不能用于运行。
 * @return 成功返回 true。
 */
bool Param_CreateAxis(uint8_t node_id,
                      float minimum_rad,
                      float maximum_rad,
                      float speed_rad_s,
                      MotorConfiguration *configuration);

/**
 * @brief 导出含配置确认、识别字与整条 CRC32 的 schema14 参数记录。
 * @param param 调用方独占的记录空间。
 * @param configuration 稳定的电机、应用、设备配置及编码器标定。
 * @note 仅启动或停机前台使用；不保留指针，包含表校验。
 */
void Param_Upload(InterfaceParam *param, const MotorConfiguration *configuration);

/**
 * @brief 装载schema14记录；其他版本不受支持。
 * @param record 按四字节对齐的只读 Flash 记录副本。
 * @param size_bytes 副本的实际容量；不足当前记录长度时拒绝。
 * @param configuration 中断启动前的独占配置，含编码器标定。
 * @note 仅启动调用；其他版本清除标定资格，不自动转换或写Flash。
 */
void Param_Download(const void *record, uint32_t size_bytes, MotorConfiguration *configuration);

/**
 * @brief 在启动后识别 AT32 Roll 的历史默认位置减速度并迁移到活动档。
 * @param[in] record 已由 Param_Download 校验的基础参数记录。
 * @param[in,out] configuration 由同一记录装载的活动配置。
 * @return 活动配置改变时为 true，调用方须推进活动修订号。
 * @note 不修改原记录或 Flash。用户设置过的其他档位不参与迁移。
 */
bool Param_MigrateRollPositionDefault(const InterfaceParam *record,
                                      MotorConfiguration *configuration);

/**
 * @brief 允许通用限速已达 20 rad/s 的旧右轮配置使用与左轮一致的位置速度包络。
 * @param[in,out] configuration 已验证的活动配置；成功时更新轴包络和其 CRC。
 * @return 活动轴包络发生迁移时为 true，其他情况保留活动配置。
 * @note 启动时调用，推进活动修订号；保留位置规划速度、原始参数记录和标定。
 */
bool Param_MigrateRightWheelPositionLimit(MotorConfiguration *configuration);

/**
 * @brief 计算当前schema14记录CRC32，跳过record_crc32槽。
 * @param param 调用方独占的完整当前记录，不能为空。
 * @return 标准反射 CRC32，首块种子为零。
 * @note 启动或停机前台调用；不修改输入，不在快慢环计算。
 */
uint32_t Param_RecordCrc(const InterfaceParam *param);
#endif
