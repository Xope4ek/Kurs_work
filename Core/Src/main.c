#include "clock.h"
#include "encoder.h"
#include "gyro.h"
#include "init.h"
#include "motion.h"
#include "motor.h"
#include "robot_motion.h"
#include "traektory.h"
#include "usart.h"

#include <stdint.h>

extern volatile uint32_t g_msTicks;

static void App_DelayMs(uint32_t ms)
{
    uint32_t t0 = g_msTicks;
    while ((uint32_t)(g_msTicks - t0) < ms)
    {
    }
}

static char App_ReadStartMode(uint32_t wait_ms)
{
    USART_Println("MODE: send M=motor test, D=drive diag, G=gyro log, C=calib, T=trajectory");
    uint32_t t0 = g_msTicks;
    while ((uint32_t)(g_msTicks - t0) < wait_ms)
    {
        if (USART_IsDataReceived())
            return USART_ReadChar();
    }
    return 'T';
}

static void App_GyroLogMode(void)
{
    USART_Println("GYRO_TEST_START");
    uint32_t t0 = g_msTicks;
    uint32_t last = 0;

    while ((uint32_t)(g_msTicks - t0) < 10000U)
    {
        Gyro_Update();
        if ((uint32_t)(g_msTicks - last) < 200U)
            continue;
        last = g_msTicks;

        USART_Print("GYRO,t=");
        USART_PrintInt((int32_t)(g_msTicks - t0));
        USART_Print(",ready=");
        USART_PrintInt(Gyro_IsReady() ? 1 : 0);
        USART_Print(",ok=");
        USART_PrintInt(g_mpu_last_ok ? 1 : 0);
        USART_Print(",yaw=");
        USART_PrintFixed1(g_yaw_deg);
        USART_Print(",gz=");
        USART_PrintFixed1(g_gz_dps);
        USART_Print(",fast=");
        USART_PrintFixed1(g_gz_fast_dps);
        USART_Print(",bias=");
        USART_PrintFloat(Gyro_GetBiasZ(), 4);
        USART_Println("");
    }

    USART_Println("GYRO_TEST_DONE");
}

static void App_PrintMotorDelta(const char *label, int32_t l0, int32_t r0)
{
    int32_t l = (int32_t)Encoder_GetTotalLeft() - l0;
    int32_t r = (int32_t)Encoder_GetTotalRight() - r0;

    USART_Print("MTEST,step=");
    USART_Print(label);
    USART_Print(",dL=");
    USART_PrintInt(l);
    USART_Print(",dR=");
    USART_PrintlnInt(r);
}

static void App_LogDriveDiag(const char *label, uint32_t t0, int32_t l0, int32_t r0)
{
    int32_t dL = (int32_t)Encoder_GetTotalLeft() - l0;
    int32_t dR = (int32_t)Encoder_GetTotalRight() - r0;

    Gyro_Update();

    USART_Print("DRIVE,step=");
    USART_Print(label);
    USART_Print(",t=");
    USART_PrintInt((int32_t)(g_msTicks - t0));
    USART_Print(",cmdA=");
    USART_PrintInt(Motor_GetCommand(MOTOR_A));
    USART_Print(",cmdB=");
    USART_PrintInt(Motor_GetCommand(MOTOR_B));
    USART_Print(",dirA=");
    USART_PrintInt(Motor_GetDirection(MOTOR_A));
    USART_Print(",dirB=");
    USART_PrintInt(Motor_GetDirection(MOTOR_B));
    USART_Print(",pwmA=");
    USART_PrintInt(Motor_GetPwm(MOTOR_A));
    USART_Print(",pwmB=");
    USART_PrintInt(Motor_GetPwm(MOTOR_B));
    USART_Print(",dL=");
    USART_PrintInt(dL);
    USART_Print(",dR=");
    USART_PrintInt(dR);
    USART_Print(",yaw=");
    USART_PrintFixed1(g_yaw_deg);
    USART_Print(",gz=");
    USART_PrintFixed1(g_gz_fast_dps);
    USART_Print(",ok=");
    USART_PrintlnInt(g_mpu_last_ok ? 1 : 0);
}

static void App_RunMotorStep(const char *label, MotorId motor, int16_t pwm)
{
    int32_t l0 = (int32_t)Encoder_GetTotalLeft();
    int32_t r0 = (int32_t)Encoder_GetTotalRight();

    USART_Print("MTEST_START,step=");
    USART_Print(label);
    USART_Print(",pwm=");
    USART_PrintlnInt(pwm);

    Motor_SetSpeed(motor, pwm);
    App_DelayMs(1000);
    Motor_Stop(motor);
    App_DelayMs(300);

    App_PrintMotorDelta(label, l0, r0);
}

static void App_RunDriveStep(const char *label,
                             int16_t pwmA,
                             int16_t pwmB,
                             uint32_t run_ms,
                             uint32_t cooldown_ms,
                             uint8_t reset_yaw)
{
    int32_t l0 = (int32_t)Encoder_GetTotalLeft();
    int32_t r0 = (int32_t)Encoder_GetTotalRight();
    uint32_t t0 = g_msTicks;
    uint32_t last_log = 0;

    if (reset_yaw)
    {
        Gyro_ResetYaw(0.0f);
        Gyro_Update();
        App_DelayMs(30);
    }

    USART_Print("DRIVE_START,step=");
    USART_Print(label);
    USART_Print(",pwmA=");
    USART_PrintInt(pwmA);
    USART_Print(",pwmB=");
    USART_PrintInt(pwmB);
    USART_Print(",runMs=");
    USART_PrintlnInt((int32_t)run_ms);

    Motor_SetSpeed(MOTOR_A, pwmA);
    Motor_SetSpeed(MOTOR_B, pwmB);

    while ((uint32_t)(g_msTicks - t0) < run_ms)
    {
        if ((uint32_t)(g_msTicks - last_log) < 100U)
            continue;
        last_log = g_msTicks;
        App_LogDriveDiag(label, t0, l0, r0);
    }

    Motor_Stop(MOTOR_A);
    Motor_Stop(MOTOR_B);
    App_DelayMs(cooldown_ms);

    USART_Print("DRIVE_DONE,step=");
    USART_Print(label);
    USART_Print(",yaw=");
    USART_PrintFixed1(g_yaw_deg);
    USART_Print(",dL=");
    USART_PrintInt((int32_t)Encoder_GetTotalLeft() - l0);
    USART_Print(",dR=");
    USART_PrintlnInt((int32_t)Encoder_GetTotalRight() - r0);
}

static void App_MotorTestMode(void)
{
    USART_Println("MOTOR_TEST_START");
    USART_Println("MOTOR_TEST_NOTE: lift robot or keep it safe");
    App_DelayMs(1000);

    App_RunMotorStep("A_POS", MOTOR_A, 700);
    App_RunMotorStep("A_NEG", MOTOR_A, -700);
    App_RunMotorStep("B_POS", MOTOR_B, 700);
    App_RunMotorStep("B_NEG", MOTOR_B, -700);

    Motor_Stop(MOTOR_A);
    Motor_Stop(MOTOR_B);
    USART_Println("MOTOR_TEST_DONE");
}

static void App_DriveDiagMode(void)
{
    USART_Println("DRIVE_DIAG_START");
    USART_Println("DRIVE_DIAG_NOTE: place robot on floor with free space");
    App_DelayMs(1000);

    App_RunDriveStep("A_ONLY_FWD", 850, 0, 1600, 500, 1);
    App_RunDriveStep("A_ONLY_REV", -850, 0, 1600, 500, 1);
    App_RunDriveStep("B_ONLY_FWD", 0, 850, 1600, 500, 1);
    App_RunDriveStep("B_ONLY_REV", 0, -850, 1600, 500, 1);
    App_RunDriveStep("BOTH_FWD", 760, 760, 1800, 600, 1);
    App_RunDriveStep("SPIN_CCW", -760, 760, 1400, 600, 1);
    App_RunDriveStep("SPIN_CW", 760, -760, 1400, 600, 1);

    Motor_Stop(MOTOR_A);
    Motor_Stop(MOTOR_B);
    USART_Println("DRIVE_DIAG_DONE");
}

int main(void)
{
    Clock_Init();
    SysTick_Init_1ms();

    USART3_Init(115200);
    USART_Println("==== ROBOT START ====");

    Motor_Init();
    Encoder_Init();
    Gyro_Init();
    Motion_Init();

    char mode = App_ReadStartMode(2000U);
    if (mode == 'M' || mode == 'm')
    {
        App_MotorTestMode();
        while (1)
        {
        }
    }
    if (mode == 'D' || mode == 'd')
    {
        App_DriveDiagMode();
        while (1)
        {
        }
    }
    if (mode == 'G' || mode == 'g')
    {
        App_GyroLogMode();
        while (1)
        {
        }
    }
    if (mode == 'C' || mode == 'c')
    {
        Trajectory_RunCalibration();
        while (1)
        {
        }
    }

    Trajectory_RunDefault();
    USART_Println("==== END OF PROGRAM ====");

    while (1)
    {
    }
}
