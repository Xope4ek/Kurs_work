#ifndef ROBOT_MOTION_H
#define ROBOT_MOTION_H
#include "traektory.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    void TurnByAngleDeg(float angle_deg, int16_t pwm_max);

#ifdef __cplusplus
}
#endif

#endif