#ifndef YG_PROTOCOL_TYPES_H
#define YG_PROTOCOL_TYPES_H

#include "yg_protocol_common.h"
#include "../../shared/protocol/hardware_check_limits.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 线路结果码与内部业务状态分开；数值由既有报文约定固定。 */
typedef enum
{
    PROTOCOL_RESULT_OK = 0,
    PROTOCOL_RESULT_ACCEPTED = 1,
    PROTOCOL_RESULT_UNSUPPORTED = 2,
    PROTOCOL_RESULT_BAD_LENGTH = 3,
    PROTOCOL_RESULT_BAD_FIELD = 4,
    PROTOCOL_RESULT_DENIED = 5,
    PROTOCOL_RESULT_BUSY = 6,
    PROTOCOL_RESULT_FORBIDDEN = 7,
    PROTOCOL_RESULT_FAILED = 8,
    PROTOCOL_RESULT_OUT_OF_RANGE = 11,
    PROTOCOL_RESULT_FAULT = 17,
} ProtocolCode;

/** @brief 命令回复的载荷；地址、序号和 CAN 发送由 yg_protocol.c 统一处理。 */
typedef struct
{
    uint32_t length;
    uint8_t data[YG_PROTOCOL_MAX_PAYLOAD_SIZE];
} ProtocolResponse;

/**
 * @brief 一次命令的请求与回复，由前台处理函数持有。
 * @note request.payload 借用当前接收帧；reply 持有回复字节，处理返回前完成编码入队。
 */
typedef struct
{
    yg_protocol_message_t request;
    ProtocolResponse reply;
} ProtocolExchange;

/** @brief 内部业务执行结果；不是线上错误码，不得直接序列化枚举。 */
typedef enum
{
    PROTOCOL_OK = 0,
    PROTOCOL_ACCEPTED,
    PROTOCOL_UNSUPPORTED,
    PROTOCOL_INVALID_ARGUMENT,
    PROTOCOL_BUSY,
    PROTOCOL_DENIED,
    PROTOCOL_FAILED,
    PROTOCOL_OUT_OF_RANGE,
    PROTOCOL_FAULT
} ProtocolStatus;

/** @brief 电机请求的结果和明细，对应线上 4 字节回复。 */
typedef struct
{
    ProtocolStatus status;
    uint16_t detail;
} ProtocolReply;

#define PROTOCOL_MASTER_ID 2U
#define PROTOCOL_HARDWARE_CHECK 127U
#define PROTOCOL_HARDWARE_CHECK_VERSION 2U
#define PROTOCOL_FEATURE_HARDWARE_CHECK (1UL << 19U)
#define PROTOCOL_FEATURE_HARDWARE_MEASUREMENTS (1UL << 20U)
#define PROTOCOL_FEATURE_PHASE_RESISTANCE (1UL << 21U)
#define PROTOCOL_FEATURE_SEQUENTIAL_STATIC (1UL << 22U)
#define PROTOCOL_FEATURE_HARDWARE_LIMITS (1UL << 23U)

/** @brief 单轮硬件检查的值快照，通道顺序和两段旋向见 Type 127 契约。 */
typedef struct
{
    uint32_t run_id;
    uint8_t stage, items[10], directions;
} ProtocolHardwareReport;

/** @brief 同轮硬件实测页；valid低四位标记values中的有效项，单位见Type127契约。 */
typedef struct
{
    uint32_t run_id, samples;
    float values[4];
    uint8_t valid;
} ProtocolHardwareMeasurement;

/** @brief 相电阻终态线路快照；字段及有效位见Type127契约。 */
typedef struct
{
    uint32_t run_id;
    float values[7];
    uint8_t result, open_phases, low_phases, high_phases, open_lines, failure, valid;
} ProtocolHardwareResistance;

#define PROTOCOL_READ_PARAMETER 120U
#define PROTOCOL_WRITE_PARAMETER 121U
#define PROTOCOL_SAVE_PARAMETER 122U
#define PROTOCOL_READ_MOTOR_CONFIGURATION 190U
#define PROTOCOL_PREPARE_MOTOR_CONFIGURATION 191U
#define PROTOCOL_COMMIT_MOTOR_CONFIGURATION 192U
#define PROTOCOL_ACTIVATE_MOTOR_CONFIGURATION 193U
#define PROTOCOL_FEATURE_MOTOR_CONFIGURATION (1UL << 17U)
#define PROTOCOL_READ_SAVED_CALIBRATION 194U
#define PROTOCOL_READ_HALL_RAW 195U
#define PROTOCOL_FEATURE_SAVED_CALIBRATION (1UL << 24U)
#define PROTOCOL_FEATURE_HALL_RAW (1UL << 25U)
#define PROTOCOL_CALIBRATION_BLOCK_BYTES 28U

/** @brief 已保存记录的只读分块请求；全零修订/CRC/位置/长度表示查询元数据。 */
typedef struct
{
    uint32_t revision, crc32;
    uint16_t offset;
    uint8_t count;
} ProtocolCalibrationRequest;

/** @brief 前台读取的保存记录片段；data只在成功且count非零时有效。 */
typedef struct
{
    uint32_t revision, crc32;
    uint16_t total;
    uint8_t data[PROTOCOL_CALIBRATION_BLOCK_BYTES];
} ProtocolCalibrationBlock;

/** @brief 同拍Hall原码；时间为板端快照读取时间，计数为实际快采样计数。 */
typedef struct
{
    uint32_t sample_counter, read_time_ms;
    uint16_t sin_counts, cos_counts, flags;
} ProtocolHallRaw;

/** @brief 型号配置值请求；速度单位 mrad/s。 */
typedef struct
{
    uint8_t operation, page, version, model, node, flags;
    uint8_t uid[12];
    uint32_t revision;
    int32_t speed_mrad_s;
} ProtocolMotorConfigurationRequest;

/** @brief 型号配置查询结果；flags 区分确认、标定及待重启，revision 用于冲突检测。 */
typedef struct
{
    ProtocolStatus status;
    uint16_t detail;
    uint8_t version, model, node, flags;
    uint32_t revision;
    int32_t speed_mrad_s;
} ProtocolMotorConfigurationReply;

#define PROTOCOL_TRANSFER_DATA_SIZE 64U

#define PROTOCOL_PAGE_REQUEST_SIZE 12U
#define PROTOCOL_INFO_PAGE0_SIZE 32U
#define PROTOCOL_CAPS_PAGE0_SIZE 16U
#define PROTOCOL_DEVICE_STATUS_SIZE 16U
#define PROTOCOL_DEVICE_ROLE_APP 1U
#define PROTOCOL_DEVICE_ROLE_LOADER 2U
#define PROTOCOL_BOOT_STATE_UNAVAILABLE 0U
#define PROTOCOL_BOOT_STATE_CONFIRMED_APP 1U
#define PROTOCOL_BOOT_STATE_TRIAL_APP 2U
#define PROTOCOL_BOOT_STATE_LOADER 3U

/** @brief Type3真实启动身份快照，boot_epoch不能由GET_INFO的u32计数补造。 */
typedef struct
{
    uint64_t boot_epoch;
    uint8_t role;
    uint8_t boot_state;
    bool epoch_valid;
} ProtocolDeviceStatus;

/** @brief GET_INFO page 0 的设备身份和版本字段。 */
typedef struct
{
    uint8_t uid[12];
    uint32_t product_id;
    uint16_t hardware_revision;
    uint16_t boot_api;
    uint32_t application_version;
    uint32_t boot_version;
    uint32_t boot_id;
} ProtocolInfo;

/** @brief GET_CAPS page 0 的设备能力字段。 */
typedef struct
{
    uint32_t features;
    uint16_t supported_modes;
    uint16_t max_full_frame;
    uint16_t max_block_data;
    uint16_t write_alignment;
    uint16_t default_watchdog_ms;
    uint16_t max_watchdog_ms;
} ProtocolCaps;

/* 设备查询与状态反馈命令。 */
#define PROTOCOL_GET_INFO 0x0001U
#define PROTOCOL_GET_CAPS 0x0002U
#define PROTOCOL_GET_DEVICE_STATUS 0x0003U
#define PROTOCOL_GET_MOTOR_STATE 0x006CU
#define PROTOCOL_MOTION_FEEDBACK 0x007CU

#define PROTOCOL_FEEDBACK_SIZE 45U
#define PROTOCOL_FEEDBACK_VALID_MASK 0x0FFFU
#define PROTOCOL_FEEDBACK_WARNING_MASK 0x8000U

/**
 * @brief 状态反馈字段的固定单位值对象；结构体内存布局不是线路布局。
 * @note result/关联序号来自当前请求，valid_bits 的位 0～11 为测量有效性，位8退役。
 *       位15是当前外环告警，位12、13、14退役。编码时清除退役位并固定退役槽为无效值。
 */
typedef struct
{
    uint16_t result;
    uint16_t correlated_seq;
    uint32_t fault_code;
    int32_t reference_position_mrad;
    int32_t actual_position_mrad;
    int32_t reference_speed_mrad_s;
    int32_t actual_speed_mrad_s;
    uint16_t valid_bits;
    int16_t bus_voltage_cV;
    int16_t bus_current_mA;
    int16_t reference_iq_mA;
    int16_t actual_iq_mA;
    int16_t motor_temperature_centi_c;
    int16_t v_q_mV;
    int16_t v_d_mV;
    uint8_t node_id;
    uint8_t motor_state;
    uint8_t control_mode;
} ProtocolFeedback;

/* 电机命令与载荷长度。 */
#define PROTOCOL_STOP 110U
#define PROTOCOL_ENABLE 101U
#define PROTOCOL_CLEAR_FAULT 107U
#define PROTOCOL_CONTROL 116U
#define PROTOCOL_START 117U
#define PROTOCOL_ENABLE_SIZE 4U
#define PROTOCOL_START_SIZE 4U
#define PROTOCOL_START_HOST_POSITION_UNLIMITED 1U
#define PROTOCOL_FEATURE_HOST_POSITION_SESSION (1UL << 18U)
#define PROTOCOL_FEATURE_CALIBRATION_STATUS (1UL << 15U)
#define PROTOCOL_CONTROL_SIZE 20U
#define PROTOCOL_OPEN_LOOP_SIZE 32U
#define PROTOCOL_REPLY_SIZE 4U

/** @brief 单轴控制值对象；位置、速度、电流、电压单位依次为 mrad、mrad/s、mA、mV。 */
typedef struct
{
    uint8_t source_node;
    uint16_t sequence;
    uint8_t mode;
    uint32_t renewal_counter;
    uint8_t start_flags;
    bool motor_axis_speed;
    int32_t position_mrad;
    int32_t speed_mrad_s;
    int32_t iq_mA;
    int32_t v_q_mV;
    int32_t electrical_frequency_mHz;
    int32_t id_mA;
    int32_t vd_mV;
} ProtocolCommand;

/** @brief Type126 v1，独立Hall实测单圈角与连续跟踪角分别表达。 */
typedef struct
{
    uint16_t flags;
    uint32_t age_ms, sample_counter;
    int32_t hall_mrad, tracked_mrad, zero_mrad, gear_ratio_milli;
} MotorOutputFeedback;

#define PROTOCOL_START_JOB 160U
#define PROTOCOL_GET_JOB_STATUS 161U
#define PROTOCOL_CANCEL_JOB 162U
#define PROTOCOL_JOB_REQUEST_SIZE 4U
#define PROTOCOL_JOB_REPLY_SIZE 12U
#define PROTOCOL_JOB_KIND_ENCODER_LUT 1U
#define PROTOCOL_JOB_KIND_ELECTRICAL_ZERO 2U
#define PROTOCOL_JOB_KIND_COGGING 3U
#define PROTOCOL_JOB_KIND_PHASE_RESISTANCE 4U
#define PROTOCOL_JOB_KIND_FRICTION 5U
/* 3～5 保留旧编号，但当前产品不再提供相应任务。 */
#define PROTOCOL_JOB_KIND_MECHANICAL_ZERO 6U
#define PROTOCOL_JOB_KIND_SAVE 7U
#define PROTOCOL_JOB_KIND_DEFAULTS 8U
#define PROTOCOL_JOB_PHASE_NONE 0U
#define PROTOCOL_JOB_PHASE_IN_PROGRESS 1U
#define PROTOCOL_JOB_PHASE_COMPLETED 2U
#define PROTOCOL_JOB_PHASE_CANCEL_REQUESTED 3U
#define PROTOCOL_JOB_PHASE_CANCELLED 4U
#define PROTOCOL_JOB_PHASE_FAILED 5U
#define PROTOCOL_JOB_EFFECT_UNKNOWN 0U
#define PROTOCOL_JOB_EFFECT_UNCOMMITTED 1U
#define PROTOCOL_JOB_EFFECT_COMMITTED 2U
#define PROTOCOL_JOB_DETAIL_UNSUPPORTED_KIND 1U
#define PROTOCOL_JOB_DETAIL_STALE_TOKEN 2U
#define PROTOCOL_JOB_DETAIL_WRONG_STATE 3U
#define PROTOCOL_JOB_DETAIL_CONFLICTING_RETRY 4U
#define PROTOCOL_JOB_DETAIL_STALE_SEQUENCE 5U
#define PROTOCOL_JOB_DETAIL_BAD_FIELD 6U
#define PROTOCOL_JOB_DETAIL_OPERATION_FAILED 7U

/** @brief job 内部操作，不分配线上 type，不等同于电机模式枚举。 */
typedef enum
{
    PROTOCOL_JOB_START = 0,
    PROTOCOL_JOB_CANCEL,
    PROTOCOL_JOB_QUERY,
} ProtocolJobAction;

/** @brief 任务值请求；kind独立于内部模式，job_id隔离取消与查询，不含工作区指针。 */
typedef struct
{
    ProtocolJobAction operation;
    uint16_t kind;
    uint32_t job_id;
    uint16_t sequence;
    uint8_t source_node;
} ProtocolJobRequest;

/** @brief 任务专用结果；phase/effects为固定线路值，不复用参数revision/value字段。 */
typedef struct
{
    ProtocolStatus status;
    uint32_t token;
    uint16_t kind;
    uint16_t detail;
    uint8_t phase;
    uint8_t effects;
} ProtocolJobReply;

/** @brief 参数请求值；type为120/121/122/123/125，所有权归前台调用者。 */
typedef struct
{
    uint16_t type;
    uint8_t id, value_type;
    uint32_t expected_revision, value;
} ProtocolParameterRequest;

/** @brief 参数成功结果；flags位0已保存值有效，位1活动值未保存，位2最近保存失败。 */
typedef struct
{
    ProtocolStatus status;
    uint16_t detail;
    uint8_t id, value_type, access, flags;
    uint32_t value, revision, saved_revision;
} ProtocolParameterReply;

/** @brief 设备查询页的三个小端字段。 */
typedef struct
{
    uint32_t session_id;
    uint32_t request_id;
    uint16_t page;
} PageRequest;

/** @brief 单条已解析命令的值参数，由命令号选择成员，内部不借用帧内存。 */
typedef union
{
    ProtocolCommand motor;
    ProtocolJobRequest job;
    PageRequest page;
    struct
    {
        uint32_t revision;
        uint8_t operation, model, node;
    } configuration;
    uint8_t enable;
    uint64_t boot_epoch;
    struct
    {
        uint32_t version;
        uint32_t image_crc32;
    } confirm;
    struct
    {
        uint8_t id;
        uint8_t value_type;
        uint32_t expected_revision;
        uint32_t value;
    } parameter;
} ProtocolCommandArgs;

#define PROTOCOL_BOOT_ENTER 56U
#define PROTOCOL_BOOT_CONFIRM 57U
#define PROTOCOL_BOOT_REQUEST_SIZE 8U
#define PROTOCOL_BOOT_REPLY_SIZE 4U

/**
 * @brief 将业务结果映射为线路码，不直接序列化枚举。
 * @param status 业务结果。
 * @return 线路结果码，未知值为内部失败。
 */
static inline ProtocolCode Protocol_StatusToCode(ProtocolStatus status)
{
    static const ProtocolCode s_codes[] = {
        [PROTOCOL_OK] = PROTOCOL_RESULT_OK,
        [PROTOCOL_ACCEPTED] = PROTOCOL_RESULT_ACCEPTED,
        [PROTOCOL_UNSUPPORTED] = PROTOCOL_RESULT_UNSUPPORTED,
        [PROTOCOL_INVALID_ARGUMENT] = PROTOCOL_RESULT_BAD_FIELD,
        [PROTOCOL_BUSY] = PROTOCOL_RESULT_BUSY,
        [PROTOCOL_DENIED] = PROTOCOL_RESULT_DENIED,
        [PROTOCOL_FAILED] = PROTOCOL_RESULT_FAILED,
        [PROTOCOL_OUT_OF_RANGE] = PROTOCOL_RESULT_OUT_OF_RANGE,
        [PROTOCOL_FAULT] = PROTOCOL_RESULT_FAULT,
    };
    return (unsigned)status < sizeof(s_codes) / sizeof(s_codes[0]) ? s_codes[status]
                                                                   : PROTOCOL_RESULT_FAILED;
}

/**
 * @brief 写入四字节线路结果，供电机和设备命令共用。
 * @param reply 调用方持有的非空回复缓冲。
 * @param code 线路结果码。
 * @param detail 当前命令的细节码。
 */
static inline void Protocol_WriteResult(ProtocolResponse *reply, ProtocolCode code, uint16_t detail)
{
    YgProtocol_WriteU16Le(reply->data, (uint16_t)code);
    YgProtocol_WriteU16Le(reply->data + 2U, detail);
    reply->length = PROTOCOL_REPLY_SIZE;
}

#endif
