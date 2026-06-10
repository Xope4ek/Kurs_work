#ifndef TRAEKTORY_H
#define TRAEKTORY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

typedef enum
{
    TRAJ_STEP_MOVE = 0,
    TRAJ_STEP_TURN,
    TRAJ_STEP_DELAY
} TrajectoryStepType;

typedef struct
{
    TrajectoryStepType type;
    const char *label;
    int32_t move_mm;
    float turn_deg;
    uint32_t delay_ms;
    int16_t pwm;
    uint32_t timeout_ms;
} TrajectoryStep;

#define TRAJ_MOVE_STEP(label_, mm_, pwm_, timeout_) \
    { TRAJ_STEP_MOVE, label_, mm_, 0.0f, 0U, pwm_, timeout_ }

#define TRAJ_TURN_STEP(label_, deg_, pwm_) \
    { TRAJ_STEP_TURN, label_, 0, deg_, 0U, pwm_, 0U }

#define TRAJ_DELAY_STEP(ms_) \
    { TRAJ_STEP_DELAY, "", 0, 0.0f, ms_, 0, 0U }

extern const TrajectoryStep g_default_route[];
extern const uint32_t g_default_route_count;

extern const TrajectoryStep g_calibration_route[];
extern const uint32_t g_calibration_route_count;

void Trajectory_Run(const char *name, const TrajectoryStep *steps, uint32_t count);
void Trajectory_RunDefault(void);
void Trajectory_RunCalibration(void);

#ifdef __cplusplus
}
#endif

#endif
