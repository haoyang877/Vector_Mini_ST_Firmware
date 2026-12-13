#include "motor_axis_profile.h"
#include <stddef.h>
#include <string.h>
#include "crc32.h"
#include "application_config.h"

/* 已发布AXS关节修订1的冻结解释；仅记录解码器持有，不随当前默认配置变化。 */
#define AXIS_JOINT_V1_POSITION_KP 8.0f
#define AXIS_JOINT_V1_POSITION_KD 2.0f
#define AXIS_JOINT_V1_SPEED_KP 0.5f
#define AXIS_JOINT_V1_ROLL_SPEED_KI 1.0f
#define AXIS_JOINT_V1_PITCH_SPEED_KI 2.0f
#define AXIS_JOINT_V1_ACCEL_RAD_S2 0.785398163f
#define AXIS_JOINT_V1_DECEL_RAD_S2 0.785398163f
#define AXIS_JOINT_V1_CURRENT_LIMIT_A 6.0f
#define AXIS_JOINT_V1_SPEED_LIMIT_RAD_S 0.785398163f
#define AXIS_JOINT_V1_ROLL_MIN_RAD (-1.57079633f)
#define AXIS_JOINT_V1_ROLL_MAX_RAD (1.57079633f)
#define AXIS_JOINT_V1_PITCH_MIN_RAD (-0.3f)
#define AXIS_JOINT_V1_PITCH_MAX_RAD (0.9f)

/* 六个产品节点共用两种电气模型。角速度和行程均以电机轴表示。
 * YQ 电流 PI 来自 AT32 台架；HT 按额定 R/L 与 1.2 kHz 带宽派生。 */
static const MotorElectricalPreset s_ht = {
    HT8115_POLE_PAIRS,
    HT8115_PHASE_RESISTANCE_OHM,
    HT8115_INDUCTANCE_H,
    HT8115_FLUX_WB,
    HT8115_INDUCTANCE_H *CURRENT_LOOP_BANDWIDTH_RAD_S,
    HT8115_PHASE_RESISTANCE_OHM *CURRENT_LOOP_BANDWIDTH_RAD_S,
    800000.0f,
    ENCODER_SPEED_PLL_HZ};
static const MotorElectricalPreset s_yq = {YQ5708_POLE_PAIRS,
                                           YQ5708_PHASE_RESISTANCE_OHM,
                                           YQ5708_INDUCTANCE_H,
                                           YQ5708_FLUX_WB,
                                           AT32_YQ5708_CURRENT_KP,
                                           AT32_YQ5708_CURRENT_KI,
                                           800000.0f,
                                           ENCODER_SPEED_PLL_HZ};

/* ROLL 带摩擦轴标定；4.9 A 的 q 轴目标为 0.5 A 的 d 轴电流留出余量。 */
#define ROLL_CALIB_CURRENT_A 5.0f
#define PRODUCT_RUN_CURRENT_LIMIT_A 7.0f
#define HT_SPEED_CEILING_RAD_S (5.0f * CONFIG_TWO_PI)                /* 输出轴 300 rpm，直驱。 */
#define YQ_SPEED_CEILING_RAD_S (CONFIG_TWO_PI * YQ_JOINT_GEAR_RATIO) /* 输出轴 60 rpm。 */
#define YQ_MOTOR_ACCEL_RAD_S2 ((CONFIG_TWO_PI / 3.0f) * YQ_JOINT_GEAR_RATIO)

static const SensorlessStartupConfig s_wheel_start =
    CALIB_STARTUP_CONFIG(2.0f,
                         0.5f,
                         SENSORLESS_ENCODER_CALIB_STARTUP_IQ_RAMP_TIME_S,
                         HT8115_CALIB_SPEED_RAD_S *HT8115_POLE_PAIRS,
                         0.05f,
                         0.5f);
static const SensorlessStartupConfig s_roll_start = CALIB_STARTUP_CONFIG(
    ROLL_CALIB_CURRENT_A, 4.9f, 0.25f, HT8115_CALIB_SPEED_RAD_S *HT8115_POLE_PAIRS, 0.05f, 0.5f);
/* PITCH 长扫圈的电机轴速度目标，保持在观测器最低锁定速度以上。 */
#define PITCH_CALIB_SPEED_RAD_S 24.0f
static const SensorlessStartupConfig s_pitch_start =
    CALIB_STARTUP_CONFIG(1.6f,
                         0.5f,
                         SENSORLESS_ENCODER_CALIB_STARTUP_IQ_RAMP_TIME_S,
                         PITCH_CALIB_SPEED_RAD_S *YQ5708_POLE_PAIRS,
                         0.012f,
                         0.5f);
static const SensorlessStartupConfig s_yq_start =
    CALIB_STARTUP_CONFIG(1.6f,
                         0.5f,
                         SENSORLESS_ENCODER_CALIB_STARTUP_IQ_RAMP_TIME_S,
                         YQ5708_CALIB_SPEED_RAD_S *YQ5708_POLE_PAIRS,
                         0.012f,
                         0.5f);
#define YQ5740_AXIS(node, role, speed_limit, output_travel)                                        \
    {(node),                                                                                       \
     (role),                                                                                       \
     YQ5740_MODEL_NAME,                                                                            \
     &s_yq,                                                                                        \
     &s_pitch_start,                                                                               \
     PITCH_CALIB_SPEED_RAD_S,                                                                      \
     1.6f,                                                                                         \
     (speed_limit),                                                                                \
     {2.0f,                                                                                        \
      0.0f,                                                                                        \
      0.048f,                                                                                      \
      0.5f,                                                                                        \
      YQ_MOTOR_ACCEL_RAD_S2,                                                                       \
      YQ_MOTOR_ACCEL_RAD_S2,                                                                       \
      PRODUCT_RUN_CURRENT_LIMIT_A},                                                                \
     2.0f,                                                                                         \
     (output_travel),                                                                              \
     .gear_ratio = YQ_JOINT_GEAR_RATIO,                                                            \
     .has_linear_hall = true,                                                                      \
     .calibration_mechanical_turns = SENSORLESS_ENCODER_CALIB_MECH_TURNS}

#define WHEEL_AXIS(node, role)                                                                     \
    {(node),                                                                                       \
     (role),                                                                                       \
     HT8115_MODEL_NAME,                                                                            \
     &s_ht,                                                                                        \
     &s_wheel_start,                                                                               \
     HT8115_CALIB_SPEED_RAD_S,                                                                     \
     3.0f,                                                                                         \
     HT_SPEED_CEILING_RAD_S,                                                                       \
     {2.0f, 0.0f, 0.05f, 0.5f, 20.0f, 20.0f, PRODUCT_RUN_CURRENT_LIMIT_A},                         \
     0.0f,                                                                                         \
     0.0f,                                                                                         \
     .gear_ratio = 1.0f,                                                                           \
     .has_linear_hall = false,                                                                     \
     .calibration_mechanical_turns = HT8115_CALIB_MECHANICAL_TURNS}

static const MotorAxisPreset s_presets[] = {
    WHEEL_AXIS(0x03, MOTOR_JOINT_WHEEL_LEFT),
    WHEEL_AXIS(0x04, MOTOR_JOINT_WHEEL_RIGHT),
    {0x05,
     MOTOR_JOINT_ROLL,
     HT8115_MODEL_NAME,
     &s_ht,
     &s_roll_start,
     HT8115_CALIB_SPEED_RAD_S,
     ROLL_CALIB_CURRENT_A,
     HT_SPEED_CEILING_RAD_S,
     {16.0f, 1.6f, 0.55f, 2.5f, 3.14159265f, 3.14159265f, PRODUCT_RUN_CURRENT_LIMIT_A},
     1.5f,
     0.0f,
     .gear_ratio = 1.0f,
     .has_linear_hall = false,
     .calibration_mechanical_turns = HT8115_CALIB_MECHANICAL_TURNS},
    YQ5740_AXIS(0x06, MOTOR_JOINT_PITCH, YQ_SPEED_CEILING_RAD_S, 0.0f),
    {0x07,
     MOTOR_JOINT_YAW,
     YQ5708_MODEL_NAME,
     &s_yq,
     &s_yq_start,
     YQ5708_CALIB_SPEED_RAD_S,
     1.6f,
     YQ_SPEED_CEILING_RAD_S,
     {2.0f,
      0.0f,
      0.048f,
      0.5f,
      YQ_MOTOR_ACCEL_RAD_S2,
      YQ_MOTOR_ACCEL_RAD_S2,
      PRODUCT_RUN_CURRENT_LIMIT_A},
     2.0f,
     0.0f,
     .gear_ratio = YQ_JOINT_GEAR_RATIO,
     .has_linear_hall = true,
     .calibration_mechanical_turns = SENSORLESS_ENCODER_CALIB_MECH_TURNS},
    YQ5740_AXIS(0x08, MOTOR_JOINT_LIFT, 30.0f * YQ_JOINT_GEAR_RATIO, CONFIG_TWO_PI / 12.0f),
};

static const MotorAxisPreset *product_joint(uint32_t joint)
{
    for (unsigned i = 0; i < sizeof(s_presets) / sizeof(s_presets[0]); ++i)
    {
        if (s_presets[i].joint == joint)
        {
            return &s_presets[i];
        }
    }
    return NULL;
}

const MotorAxisPreset *MotorAxisProfile_ForNode(uint8_t node_id)
{
    for (unsigned i = 0; i < sizeof(s_presets) / sizeof(s_presets[0]); ++i)
    {
        if (s_presets[i].node_id == node_id)
        {
            return &s_presets[i];
        }
    }
    return NULL;
}

typedef char axis_record_size_check[(sizeof(MotorAxisProfile) == 32U) ? 1 : -1];
typedef char axis_crc_offset_check[(offsetof(MotorAxisProfile, crc32) == 28U) ? 1 : -1];
typedef char axis_identity_offset_check[(offsetof(MotorAxisProfile, identity) == 8U) ? 1 : -1];
typedef char
    axis_limits_offset_check[(offsetof(MotorAxisProfile, minimum_position_rad) == 16U) ? 1 : -1];

const char *MotorJointType_Name(uint32_t joint_type)
{
    switch (joint_type)
    {
    case MOTOR_JOINT_ROLL:
        return "roll";
    case MOTOR_JOINT_PITCH:
        return "pitch";
    case MOTOR_JOINT_LIFT:
        return "Lift";
    case MOTOR_JOINT_YAW:
        return "yaw";
    case MOTOR_JOINT_WHEEL_RIGHT:
        return "wheel_right";
    case MOTOR_JOINT_WHEEL_LEFT:
        return "wheel_left";
    default:
        return "unknown";
    }
}

/** 记录 CRC 与齿槽表共用 common/crc32 的单一实现；只覆盖 crc32 字段之前的字节。 */
static __attribute__((noinline)) uint32_t record_crc(const MotorAxisProfile *p)
{
    return Crc32_Compute(p, (uint32_t)offsetof(MotorAxisProfile, crc32), 0U);
}

static inline bool
load_product_profile(const MotorAxisProfile *stored, MotorAxisProfile *output, bool restore)
{
    const MotorAxisPreset *p = product_joint(stored->identity.numeric.joint_type);
    if (p == NULL || !isfinite(stored->maximum_speed_rad_s) || stored->maximum_speed_rad_s <= 0.0f)
    {
        return false;
    }
    if (stored->maximum_speed_rad_s > p->speed_ceiling_rad_s)
    {
        if (!restore)
        {
            return false;
        }
        output->maximum_speed_rad_s = p->speed_ceiling_rad_s;
        output->crc32 = record_crc(output);
    }
    if (p->output_travel_limit_rad == 0.0f)
    {
        if (stored->minimum_position_rad == 0.0f && stored->maximum_position_rad == 0.0f)
        {
            return true;
        }
        if (!restore || MotorAxisProfile_IsContinuousWheel(stored) ||
            !isfinite(stored->minimum_position_rad) || !isfinite(stored->maximum_position_rad) ||
            stored->minimum_position_rad >= stored->maximum_position_rad)
        {
            return false;
        }
        /* 旧 ROLL/PITCH/YAW 的行程由主控管理，只清除活动记录的上下界。 */
        output->minimum_position_rad = 0.0f;
        output->maximum_position_rad = 0.0f;
        output->crc32 = record_crc(output);
        return true;
    }
    const float limit = p->output_travel_limit_rad * p->gear_ratio;
    if (!isfinite(stored->minimum_position_rad) || !isfinite(stored->maximum_position_rad))
    {
        return false;
    }
    if (stored->minimum_position_rad < -limit || stored->maximum_position_rad > limit)
    {
        if (!restore)
        {
            return false;
        }
        /* 原记录CRC已验证；运行时只采用旧设备行程与当前机械范围的交集。 */
        output->minimum_position_rad = fmaxf(stored->minimum_position_rad, -limit);
        output->maximum_position_rad = fminf(stored->maximum_position_rad, limit);
        output->crc32 = record_crc(output);
    }
    return output != NULL && output->minimum_position_rad < output->maximum_position_rad
               ? true
               : (output == NULL && stored->minimum_position_rad < stored->maximum_position_rad);
}

static bool load_profile(const MotorAxisProfile *stored, MotorAxisProfile *output, bool restore)
{
    const uint8_t *bytes = (const uint8_t *)stored;
    uint8_t any_one = 0U;
    uint8_t all_ones = 0xFFU;
    if (stored == NULL || (restore && output == NULL))
    {
        return false;
    }
    for (unsigned i = 0U; i < sizeof(*stored); ++i)
    {
        any_one |= bytes[i];
        all_ones &= bytes[i];
    }
    if (any_one == 0U || all_ones == 0xFFU)
    {
        if (output != NULL)
        {
            memset(output, 0, sizeof(*output));
        }
        return true;
    }
    if (output != NULL)
    {
        *output = *stored;
    }
    if (stored->crc32 != record_crc(stored))
    {
        return false;
    }
    if (stored->magic == MOTOR_AXIS_PROFILE_NUMERIC_MAGIC &&
        stored->version == MOTOR_AXIS_PROFILE_NUMERIC_VERSION)
    {
        if (stored->identity.numeric.config_revision == MOTOR_PRODUCT_AXIS_REVISION)
        {
            return load_product_profile(stored, output, restore);
        }
        if (stored->identity.numeric.joint_type > MOTOR_JOINT_WHEEL_LEFT ||
            stored->identity.numeric.config_revision > MOTOR_JOINT_CONFIG_REVISION)
        {
            return false;
        }
        if (stored->identity.numeric.config_revision == 0U)
        {
            return stored->minimum_position_rad == 0.0f && stored->maximum_position_rad == 0.0f &&
                   stored->maximum_speed_rad_s == 0.0f;
        }
        if (stored->identity.numeric.joint_type != MOTOR_JOINT_ROLL &&
            stored->identity.numeric.joint_type != MOTOR_JOINT_PITCH)
        {
            return false;
        }
    }
    else if (stored->magic != MOTOR_AXIS_PROFILE_MAGIC ||
             stored->version != MOTOR_AXIS_PROFILE_VERSION ||
             MotorAxisProfile_JointType(stored) == MOTOR_JOINT_UNKNOWN)
    {
        return false;
    }
    return isfinite(stored->minimum_position_rad) && isfinite(stored->maximum_position_rad) &&
           stored->minimum_position_rad < stored->maximum_position_rad &&
           isfinite(stored->maximum_speed_rad_s) && stored->maximum_speed_rad_s > 0.0f;
}

bool MotorAxisProfile_Load(const MotorAxisProfile *stored, MotorAxisProfile *output)
{
    return output != NULL && load_profile(stored, output, false);
}

bool MotorAxisProfile_Restore(const MotorAxisProfile *stored, MotorAxisProfile *output)
{
    return load_profile(stored, output, true);
}

static void init_candidate(MotorAxisProfile *candidate,
                           uint32_t magic,
                           uint32_t version,
                           float minimum_position_rad,
                           float maximum_position_rad,
                           float maximum_speed_rad_s)
{
    memset(candidate, 0, sizeof(*candidate));
    candidate->magic = magic;
    candidate->version = version;
    candidate->minimum_position_rad = minimum_position_rad;
    candidate->maximum_position_rad = maximum_position_rad;
    candidate->maximum_speed_rad_s = maximum_speed_rad_s;
}

bool MotorAxisProfile_Create(MotorAxisProfile *output,
                             const char *name,
                             float minimum_position_rad,
                             float maximum_position_rad,
                             float maximum_speed_rad_s)
{
    MotorAxisProfile candidate;
    if (output == NULL || name == NULL || (strcmp(name, "roll") != 0 && strcmp(name, "pitch") != 0))
    {
        return false;
    }
    init_candidate(&candidate,
                   MOTOR_AXIS_PROFILE_MAGIC,
                   MOTOR_AXIS_PROFILE_VERSION,
                   minimum_position_rad,
                   maximum_position_rad,
                   maximum_speed_rad_s);
    memcpy(candidate.identity.legacy_name, name, strlen(name));
    candidate.crc32 = record_crc(&candidate);
    return MotorAxisProfile_Load(&candidate, output);
}

static bool resolve_joint_config(const MotorAxisProfile *profile, MotorJointControlConfig *output)
{
    static const MotorJointControlConfig s_v1_defaults = {AXIS_JOINT_V1_POSITION_KP,
                                                          AXIS_JOINT_V1_POSITION_KD,
                                                          AXIS_JOINT_V1_SPEED_KP,
                                                          AXIS_JOINT_V1_ROLL_SPEED_KI,
                                                          AXIS_JOINT_V1_ACCEL_RAD_S2,
                                                          AXIS_JOINT_V1_DECEL_RAD_S2,
                                                          AXIS_JOINT_V1_CURRENT_LIMIT_A};
    if (!load_profile(profile, NULL, false) || profile->magic != MOTOR_AXIS_PROFILE_NUMERIC_MAGIC)
    {
        return false;
    }
    if (profile->identity.numeric.config_revision == MOTOR_PRODUCT_AXIS_REVISION)
    {
        if (output != NULL)
        {
            *output = product_joint(profile->identity.numeric.joint_type)->control;
        }
        return true;
    }
    if (profile->identity.numeric.config_revision != MOTOR_JOINT_CONFIG_REVISION)
    {
        return false;
    }
    float minimum, maximum;
    bool pitch = false;
    switch (profile->identity.numeric.joint_type)
    {
    case MOTOR_JOINT_ROLL:
        minimum = AXIS_JOINT_V1_ROLL_MIN_RAD;
        maximum = AXIS_JOINT_V1_ROLL_MAX_RAD;
        break;
    case MOTOR_JOINT_PITCH:
        minimum = AXIS_JOINT_V1_PITCH_MIN_RAD;
        maximum = AXIS_JOINT_V1_PITCH_MAX_RAD;
        pitch = true;
        break;
    default:
        return false;
    }
    if (profile->minimum_position_rad < minimum || profile->maximum_position_rad > maximum ||
        profile->maximum_speed_rad_s > AXIS_JOINT_V1_SPEED_LIMIT_RAD_S)
    {
        return false;
    }
    if (output != NULL)
    {
        *output = s_v1_defaults;
        if (pitch)
        {
            output->speed_ki = AXIS_JOINT_V1_PITCH_SPEED_KI;
        }
    }
    return true;
}

bool MotorAxisProfile_CreateJoint(MotorAxisProfile *output,
                                  uint32_t joint_type,
                                  uint32_t config_revision,
                                  float minimum_position_rad,
                                  float maximum_position_rad,
                                  float maximum_speed_rad_s)
{
    MotorAxisProfile candidate;
    if (output == NULL)
    {
        return false;
    }
    init_candidate(&candidate,
                   MOTOR_AXIS_PROFILE_NUMERIC_MAGIC,
                   MOTOR_AXIS_PROFILE_NUMERIC_VERSION,
                   minimum_position_rad,
                   maximum_position_rad,
                   maximum_speed_rad_s);
    candidate.identity.numeric.joint_type = joint_type;
    candidate.identity.numeric.config_revision = config_revision;
    candidate.crc32 = record_crc(&candidate);
    if (!load_profile(&candidate, NULL, false) ||
        (config_revision != 0U && !resolve_joint_config(&candidate, NULL)))
    {
        return false;
    }
    *output = candidate;
    return true;
}

bool MotorAxisProfile_Resolve(const MotorAxisProfile *profile, MotorJointControlConfig *output)
{
    return output != NULL && resolve_joint_config(profile, output);
}
