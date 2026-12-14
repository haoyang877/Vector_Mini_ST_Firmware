#include "motor_axis_profile.h"
#include <stddef.h>
#include <string.h>
#include "crc32.h"
#include "application_config.h"

/* 六个产品节点共用两种电气模型。角速度和行程均以电机轴表示。 */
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

#define ROLL_CALIB_CURRENT_A 5.0f
#define PRODUCT_RUN_CURRENT_LIMIT_A 7.0f
#define HT_SPEED_CEILING_RAD_S (5.0f * CONFIG_TWO_PI)
#define YQ_SPEED_CEILING_RAD_S (CONFIG_TWO_PI * YQ_JOINT_GEAR_RATIO)
#define YQ_MOTOR_ACCEL_RAD_S2 ((CONFIG_TWO_PI / 3.0f) * YQ_JOINT_GEAR_RATIO)
#define PITCH_CALIB_SPEED_RAD_S 24.0f

static const MotorStartupTuning s_wheel_start = {
    2.0f, 0.5f, SENSORLESS_ENCODER_CALIB_STARTUP_IQ_RAMP_TIME_S, 0.05f};
static const MotorStartupTuning s_roll_start = {ROLL_CALIB_CURRENT_A, 4.9f, 0.25f, 0.05f};
static const MotorStartupTuning s_yq_start = {
    1.6f, 0.5f, SENSORLESS_ENCODER_CALIB_STARTUP_IQ_RAMP_TIME_S, 0.012f};

static const MotorJointControlConfig s_wheel_ctrl = {
    2.0f, 0.0f, 0.05f, 0.5f, 20.0f, 20.0f, PRODUCT_RUN_CURRENT_LIMIT_A};
static const MotorJointControlConfig s_roll_ctrl = {
    16.0f, 1.6f, 0.55f, 2.5f, 3.14159265f, 3.14159265f, PRODUCT_RUN_CURRENT_LIMIT_A};
static const MotorJointControlConfig s_yq_ctrl = {2.0f,
                                                  0.0f,
                                                  0.048f,
                                                  0.5f,
                                                  YQ_MOTOR_ACCEL_RAD_S2,
                                                  YQ_MOTOR_ACCEL_RAD_S2,
                                                  PRODUCT_RUN_CURRENT_LIMIT_A};

#define YQ_AXIS(node, role, calib_spd, speed_limit, output_travel)                                 \
    {(node),                                                                                       \
     (uint8_t)(role),                                                                              \
     1U,                                                                                           \
     SENSORLESS_ENCODER_CALIB_MECH_TURNS,                                                          \
     &s_yq,                                                                                        \
     &s_yq_start,                                                                                  \
     &s_yq_ctrl,                                                                                   \
     (calib_spd),                                                                                  \
     1.6f,                                                                                         \
     (speed_limit),                                                                                \
     2.0f,                                                                                         \
     (output_travel),                                                                              \
     YQ_JOINT_GEAR_RATIO}

#define WHEEL_AXIS(node, role)                                                                     \
    {(node),                                                                                       \
     (uint8_t)(role),                                                                              \
     0U,                                                                                           \
     HT8115_CALIB_MECHANICAL_TURNS,                                                                \
     &s_ht,                                                                                        \
     &s_wheel_start,                                                                               \
     &s_wheel_ctrl,                                                                                \
     HT8115_CALIB_SPEED_RAD_S,                                                                     \
     3.0f,                                                                                         \
     HT_SPEED_CEILING_RAD_S,                                                                       \
     0.0f,                                                                                         \
     0.0f,                                                                                         \
     1.0f}

static const MotorAxisPreset s_presets[] = {
    WHEEL_AXIS(0x03, MOTOR_JOINT_WHEEL_LEFT),
    WHEEL_AXIS(0x04, MOTOR_JOINT_WHEEL_RIGHT),
    {0x05,
     (uint8_t)MOTOR_JOINT_ROLL,
     0U,
     HT8115_CALIB_MECHANICAL_TURNS,
     &s_ht,
     &s_roll_start,
     &s_roll_ctrl,
     HT8115_CALIB_SPEED_RAD_S,
     ROLL_CALIB_CURRENT_A,
     HT_SPEED_CEILING_RAD_S,
     1.5f,
     0.0f,
     1.0f},
    YQ_AXIS(0x06, MOTOR_JOINT_PITCH, PITCH_CALIB_SPEED_RAD_S, YQ_SPEED_CEILING_RAD_S, 0.0f),
    YQ_AXIS(0x07, MOTOR_JOINT_YAW, YQ5708_CALIB_SPEED_RAD_S, YQ_SPEED_CEILING_RAD_S, 0.0f),
    YQ_AXIS(0x08,
            MOTOR_JOINT_LIFT,
            PITCH_CALIB_SPEED_RAD_S,
            30.0f * YQ_JOINT_GEAR_RATIO,
            CONFIG_TWO_PI / 12.0f),
};

typedef char axis_record_size_check[(sizeof(MotorAxisProfile) == 32U &&
                                     offsetof(MotorAxisProfile, crc32) == 28U &&
                                     offsetof(MotorAxisProfile, identity) == 8U &&
                                     offsetof(MotorAxisProfile, minimum_position_rad) == 16U)
                                        ? 1
                                        : -1];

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

static uint32_t record_crc(const MotorAxisProfile *profile)
{
    return Crc32_Compute(profile, (uint32_t)offsetof(MotorAxisProfile, crc32), 0U);
}

static bool load_profile(const MotorAxisProfile *stored, MotorAxisProfile *output, bool restore)
{
    if (stored == NULL || (restore && output == NULL))
    {
        return false;
    }
    const uint8_t *bytes = (const uint8_t *)stored;
    uint8_t any_one = 0U, all_ones = 0xFFU;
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
#if !APP_ENABLED_PRODUCT_AXIS_PROFILES
    if ((stored->magic == MOTOR_AXIS_PROFILE_MAGIC &&
         stored->version == MOTOR_AXIS_PROFILE_VERSION) ||
        (stored->magic == MOTOR_AXIS_PROFILE_NUMERIC_MAGIC &&
         stored->version == MOTOR_AXIS_PROFILE_NUMERIC_VERSION &&
         stored->identity.numeric.config_revision == MOTOR_JOINT_CONFIG_REVISION &&
         (stored->identity.numeric.joint_type == MOTOR_JOINT_ROLL ||
          stored->identity.numeric.joint_type == MOTOR_JOINT_PITCH)))
    {
        return isfinite(stored->minimum_position_rad) && isfinite(stored->maximum_position_rad) &&
               stored->minimum_position_rad < stored->maximum_position_rad &&
               isfinite(stored->maximum_speed_rad_s) && stored->maximum_speed_rad_s > 0.0f;
    }
#endif
    if (stored->magic != MOTOR_AXIS_PROFILE_NUMERIC_MAGIC ||
        stored->version != MOTOR_AXIS_PROFILE_NUMERIC_VERSION)
    {
        return false;
    }
    uint32_t config_revision = stored->identity.numeric.config_revision;
    if (config_revision == 0U)
    {
        return stored->identity.numeric.joint_type <= MOTOR_JOINT_WHEEL_LEFT &&
               stored->minimum_position_rad == 0.0f && stored->maximum_position_rad == 0.0f &&
               stored->maximum_speed_rad_s == 0.0f;
    }
    const MotorAxisPreset *preset = config_revision == MOTOR_PRODUCT_AXIS_REVISION
                                        ? product_joint(stored->identity.numeric.joint_type)
                                        : NULL;
    if (preset == NULL || !(stored->maximum_speed_rad_s > 0.0f) ||
        !isfinite(stored->maximum_speed_rad_s) || !isfinite(stored->minimum_position_rad) ||
        !isfinite(stored->maximum_position_rad))
    {
        return false;
    }
    bool dirty = false;
    if (stored->maximum_speed_rad_s > preset->speed_ceiling_rad_s)
    {
        if (!restore)
        {
            return false;
        }
        output->maximum_speed_rad_s = preset->speed_ceiling_rad_s;
        dirty = true;
    }
    if (preset->output_travel_limit_rad == 0.0f)
    {
        if (stored->minimum_position_rad != 0.0f || stored->maximum_position_rad != 0.0f)
        {
            if (!restore || MotorAxisProfile_IsContinuousWheel(stored) ||
                stored->minimum_position_rad >= stored->maximum_position_rad)
            {
                return false;
            }
            output->minimum_position_rad = 0.0f;
            output->maximum_position_rad = 0.0f;
            dirty = true;
        }
    }
    else
    {
        float travel_limit_rad = preset->output_travel_limit_rad * preset->gear_ratio;
        if (stored->minimum_position_rad < -travel_limit_rad ||
            stored->maximum_position_rad > travel_limit_rad)
        {
            if (!restore)
            {
                return false;
            }
            output->minimum_position_rad = fmaxf(stored->minimum_position_rad, -travel_limit_rad);
            output->maximum_position_rad = fminf(stored->maximum_position_rad, travel_limit_rad);
            dirty = true;
        }
        const MotorAxisProfile *effective = output != NULL ? output : stored;
        if (effective->minimum_position_rad >= effective->maximum_position_rad)
        {
            return false;
        }
    }
    if (dirty)
    {
        output->crc32 = record_crc(output);
    }
    return true;
}

bool MotorAxisProfile_Load(const MotorAxisProfile *stored, MotorAxisProfile *output)
{
    return output != NULL && load_profile(stored, output, false);
}

bool MotorAxisProfile_Restore(const MotorAxisProfile *stored, MotorAxisProfile *output)
{
    return load_profile(stored, output, true);
}

bool MotorAxisProfile_CreateJoint(MotorAxisProfile *output,
                                  uint32_t joint_type,
                                  uint32_t config_revision,
                                  float minimum_position_rad,
                                  float maximum_position_rad,
                                  float maximum_speed_rad_s)
{
    if (output == NULL)
    {
        return false;
    }
    MotorAxisProfile candidate = {.magic = MOTOR_AXIS_PROFILE_NUMERIC_MAGIC,
                                  .version = MOTOR_AXIS_PROFILE_NUMERIC_VERSION,
                                  .identity.numeric = {joint_type, config_revision},
                                  .minimum_position_rad = minimum_position_rad,
                                  .maximum_position_rad = maximum_position_rad,
                                  .maximum_speed_rad_s = maximum_speed_rad_s};
    candidate.crc32 = record_crc(&candidate);
    if (!load_profile(&candidate, NULL, false))
    {
        return false;
    }
    *output = candidate;
    return true;
}

bool MotorAxisProfile_Resolve(const MotorAxisProfile *profile, MotorJointControlConfig *output)
{
    if (output == NULL || !load_profile(profile, NULL, false) ||
        profile->magic != MOTOR_AXIS_PROFILE_NUMERIC_MAGIC)
    {
        return false;
    }
    if (profile->identity.numeric.config_revision == MOTOR_PRODUCT_AXIS_REVISION)
    {
        *output = *product_joint(profile->identity.numeric.joint_type)->control;
        return true;
    }
#if !APP_ENABLED_PRODUCT_AXIS_PROFILES
    if (profile->identity.numeric.config_revision == MOTOR_JOINT_CONFIG_REVISION)
    {
        *output = (MotorJointControlConfig){
            8.0f,
            2.0f,
            0.5f,
            profile->identity.numeric.joint_type == MOTOR_JOINT_PITCH ? 2.0f : 1.0f,
            0.785398163f,
            0.785398163f,
            6.0f};
        return true;
    }
#endif
    return false;
}
