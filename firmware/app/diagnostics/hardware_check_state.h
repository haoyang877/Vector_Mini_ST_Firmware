#ifndef HARDWARE_CHECK_STATE_H
#define HARDWARE_CHECK_STATE_H
#include <stdbool.h>
#include <stdint.h>
#include "linear_hall.h"

/* 硬件自检并行采集与三阶段状态工作区；停机独占且不持久化。 */
typedef struct
{
    float anchor, sum, squares;
} HardwareCheckNoiseWindow;

typedef struct
{
    uint32_t samples;
    float last_turns, travel_turns, min_turns, max_turns;
    float backward_turns, forward_turns;
} HardwareCheckAngleTrack;

typedef struct
{
    uint32_t base_epoch, resistance_epoch, driven_epoch, stage_ms;
    uint32_t static_samples, drive_samples, leg_samples[2];
    int32_t last_rotor, rotor_travel, rotor_min, rotor_max;
    HardwareCheckNoiseWindow noise[6];
    float jitter_turns[2];
    LinearHall hall;
    HardwareCheckAngleTrack hall_rest, legs[2][2];
    int8_t first_sign;
    uint8_t leg, ntc_window;
    bool hall_installed, hall_calibrated, seen_frame;
    bool vbus_fail, rotor_static_fail;
    volatile bool static_done, drive_done, fast_abort;
} HardwareCheckState;

typedef struct
{
    HardwareCheckState state;
} HardwareCheckWorkspace;
#endif
