#include "traektory.h"

#include "clock.h"
#include "gyro.h"
#include "motion.h"
#include "motor.h"
#include "robot_motion.h"
#include "usart.h"

#include <stdint.h>

extern volatile uint32_t g_msTicks;

const TrajectoryStep g_default_route[] = {
    // Start from left down angle
    //move up
    TRAJ_MOVE_STEP("1", 600, 100, 9000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("1", -90.0f, 3200),
    TRAJ_DELAY_STEP(500),
    // move right
    TRAJ_MOVE_STEP("2", 25, 50, 3000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("2", 120.0f, 4000),
    TRAJ_DELAY_STEP(500),
    // move up and left
    TRAJ_MOVE_STEP("3", 450, 100, 6000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("3", -60.0f, 2500),
    TRAJ_DELAY_STEP(500),
    //move up and right
    TRAJ_MOVE_STEP("4", 450, 100, 6000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("4", -60.0f, 2500),
    TRAJ_DELAY_STEP(500),
    //move right
    TRAJ_MOVE_STEP("5", 450, 100, 6000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("5", -60.0f, 2500),
    TRAJ_DELAY_STEP(500),
    //move right down
    TRAJ_MOVE_STEP("6", 450, 100, 6000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("6", -60.0f, 2500),
    TRAJ_DELAY_STEP(500),
    //move left down
    TRAJ_MOVE_STEP("7", 450, 100, 6000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("7", 120.0f, 4000),
    TRAJ_DELAY_STEP(500),
    //move right
    TRAJ_MOVE_STEP("8", 25, 50, 1500),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("8", -90.0f, 3200),
    TRAJ_DELAY_STEP(500),
    //move down
    TRAJ_MOVE_STEP("9", 600, 100, 7000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("9", -90.0f, 3200),
    TRAJ_DELAY_STEP(500),
    //move left
    TRAJ_MOVE_STEP("10", 500, 100, 7000),
    TRAJ_DELAY_STEP(500),
    TRAJ_TURN_STEP("10", -90.0f, 3200),
    TRAJ_DELAY_STEP(500),
};

const uint32_t g_default_route_count =
    (uint32_t)(sizeof(g_default_route) / sizeof(g_default_route[0]));

const TrajectoryStep g_calibration_route[] = {
    TRAJ_MOVE_STEP("C1", 400, 160, 6000),
    TRAJ_DELAY_STEP(700),
    TRAJ_TURN_STEP("C1", -90.0f, 620),
    TRAJ_DELAY_STEP(700),
    TRAJ_MOVE_STEP("C2", 400, 160, 6000),
};

const uint32_t g_calibration_route_count =
    (uint32_t)(sizeof(g_calibration_route) / sizeof(g_calibration_route[0]));

static void Trajectory_DelayMs(uint32_t ms)
{
    uint32_t t0 = g_msTicks;
    while ((uint32_t)(g_msTicks - t0) < ms)
    {
    }
}

static void Trajectory_PrepareForTurn(void)
{
    Motion_Stop();
    Trajectory_DelayMs(200);
    Gyro_ResetYaw(0.0f);
    Gyro_Update();
    Trajectory_DelayMs(30);
}

static void Trajectory_RunMoveStep(const TrajectoryStep *step)
{
    uint8_t ok;

    USART_Print("STEP_MOVE,");
    USART_Print(step->label);
    USART_Print(",mm=");
    USART_PrintlnInt(step->move_mm);

    ok = Motion_RunDistance_Blocking(step->move_mm, step->pwm, step->timeout_ms);

    USART_Print("STEP_MOVE_DONE,");
    USART_Print(step->label);
    USART_Print(",ok=");
    USART_PrintlnInt(ok ? 1 : 0);
}

static void Trajectory_RunTurnStep(const TrajectoryStep *step)
{
    USART_Print("STEP_TURN,");
    USART_Print(step->label);
    USART_Print(",deg=");
    USART_PrintFixed1(step->turn_deg);
    USART_Println("");

    Trajectory_PrepareForTurn();
    TurnByAngleDeg(step->turn_deg, step->pwm);

    USART_Print("STEP_TURN_DONE,");
    USART_Print(step->label);
    USART_Println("");
}

void Trajectory_Run(const char *name, const TrajectoryStep *steps, uint32_t count)
{
    uint32_t i;

    USART_Print(name);
    USART_Println(" start");

    for (i = 0; i < count; ++i)
    {
        const TrajectoryStep *step = &steps[i];

        switch (step->type)
        {
        case TRAJ_STEP_MOVE:
            Trajectory_RunMoveStep(step);
            break;

        case TRAJ_STEP_TURN:
            Trajectory_RunTurnStep(step);
            break;

        case TRAJ_STEP_DELAY:
            Trajectory_DelayMs(step->delay_ms);
            break;
        }
    }

    Motor_Stop(MOTOR_A);
    Motor_Stop(MOTOR_B);
}

void Trajectory_RunDefault(void)
{
    Trajectory_Run("Trajectory", g_default_route, g_default_route_count);
}

void Trajectory_RunCalibration(void)
{
    Trajectory_Run("CALIB_ROUTE", g_calibration_route, g_calibration_route_count);
}
