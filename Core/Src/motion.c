#include "motion.h"
#include "motor.h"
#include "encoder.h"
#include "gyro.h"
#include "usart.h"

#include <stdint.h>
#include <math.h>
#include <stdlib.h>

#define TICKS_PER_M 186.8f

#define LOOP_MS 20U

#define PWM_MAX 999
#define PWM_MIN_START 640
#define PWM_MIN_RUN 620
#define PWM_MIN_RELEASE_TICKS 24

#define BASE_MIN 620
#define BASE_MAX 730

#define K_DIST_P 0.35f   // Пропорциональный коэффициент для дистанции
#define K_DIST_I 0.05f   // Интегральный коэффициент для дистанции
#define DIST_I_LIM 30.0f 

#define K_YAW_P 3.2f     // Пропорциональный для курса (рыскания)
#define K_YAW_I 0.08f    // Интегральный для курса
#define YAW_I_LIM 20.0f
#define K_YAW_D 0.8f     // Дифференциальный для курса
#define YAW_D_DEADBAND 2.0f 
#define GYRO_CORR_LIM 26

#define K_ENC_SYNC_P 2.2f // Коэффициент синхронизации по энкодерам
#define ENC_SYNC_LIM 36
#define MOTION_LOG_PERIOD_MS 100U


extern volatile uint32_t g_msTicks;
extern volatile float g_yaw_deg;
extern volatile float g_gz_fast_dps;

static inline int16_t clamp_control(int16_t value, int16_t min_value, int16_t max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static float normalize_angle_deg(float angle_deg)
{
    while (angle_deg > 180.0f)
        angle_deg -= 360.0f;

    while (angle_deg < -180.0f)
        angle_deg += 360.0f;

    return angle_deg;
}

static MotionState_t s_state = MOTION_IDLE;

static int32_t target_distance_ticks = 0;

static int32_t s_startL = 0;
static int32_t s_startR = 0;

static uint32_t last_control_time_ms = 0;
static uint32_t s_move_start_ms = 0;

static float distance_integral = 0.0f;
static float yaw_integral = 0.0f;

static float s_yaw_ref = 0.0f;
volatile float ang_err = 0.0f;
static uint32_t s_last_log_ms = 0;

#define FINISH_ZONE_TICKS 5
#define BASE_FINISH 630
#define START_RAMP_TICKS 40
#define START_BASE 610
#define START_BOOST_MS 180U
#define START_BOOST_L 680
#define START_BOOST_R 680

void Motion_Stop(void)
{
    Motor_SetSpeed(MOTOR_A, 0);
    Motor_SetSpeed(MOTOR_B, 0);
    s_state = MOTION_IDLE;
}

void Motion_Init(void)
{
    Motion_Stop();
    ang_err = 0.0f;
}

MotionState_t Motion_GetState(void)
{
    return s_state;
}

static void Motion_Log(int32_t rem,
                       int32_t dL,
                       int32_t dR,
                       float yaw_err,
                       int32_t enc_err,
                       float rate,
                       int16_t base,
                       int16_t corr,
                       int16_t pwmL,
                       int16_t pwmR)
{
    if ((uint32_t)(g_msTicks - s_last_log_ms) < MOTION_LOG_PERIOD_MS)
        return;
    s_last_log_ms = g_msTicks;

    USART_Print("MOVE,t=");
    USART_PrintInt((int32_t)g_msTicks);
    USART_Print(",rem=");
    USART_PrintInt(rem);
    USART_Print(",dL=");
    USART_PrintInt(dL);
    USART_Print(",dR=");
    USART_PrintInt(dR);
    USART_Print(",yaw=");
    USART_PrintFixed1(g_yaw_deg);
    USART_Print(",err=");
    USART_PrintFixed1(yaw_err);
    USART_Print(",eEnc=");
    USART_PrintInt(enc_err);
    USART_Print(",gz=");
    USART_PrintFixed1(rate);
    USART_Print(",base=");
    USART_PrintInt(base);
    USART_Print(",corr=");
    USART_PrintInt(corr);
    USART_Print(",pwmL=");
    USART_PrintInt(pwmL);
    USART_Print(",pwmR=");
    USART_PrintInt(pwmR);
    USART_Print(",ok=");
    USART_PrintlnInt(g_mpu_last_ok ? 1 : 0);
}

static int32_t mm_to_ticks(int32_t mm)
{
    return (int32_t)lroundf(fabsf((float)mm * TICKS_PER_M / 1000.0f));
}

void Motion_MoveDistance_mm(int32_t distance_mm, int16_t base_pwm)
{
    target_distance_ticks = mm_to_ticks(distance_mm);

    s_startL = Encoder_GetTotalLeft();
    s_startR = Encoder_GetTotalRight();

    distance_integral = 0.0f;
    yaw_integral = 0.0f;

    Gyro_ResetYaw(0.0f);
    Gyro_Update();
    s_yaw_ref = g_yaw_deg;

    last_control_time_ms = g_msTicks;
    s_move_start_ms = g_msTicks;
    s_last_log_ms = 0;
    s_state = MOTION_RUNNING;

    USART_Print("MOVE_START,mm=");
    USART_PrintInt(distance_mm);
    USART_Print(",ticks=");
    USART_PrintInt(target_distance_ticks);
    USART_Print(",baseReq=");
    USART_PrintlnInt(base_pwm);
}

void Motion_Update(void)
{
    if (s_state != MOTION_RUNNING)
        return;

    if ((uint32_t)(g_msTicks - last_control_time_ms) < LOOP_MS)
        return;
    last_control_time_ms += LOOP_MS;

    Gyro_Update();
    const float dt = LOOP_MS * 0.001f;


    int32_t totL = Encoder_GetTotalLeft();
    int32_t totR = Encoder_GetTotalRight();

    int32_t dL = abs(totL - s_startL);
    int32_t dR = abs(totR - s_startR);

    int32_t doneAvg = (dL + dR) / 2;
    int32_t under_arrival = target_distance_ticks - doneAvg;

    if (under_arrival <= 0)
    {
        ang_err = normalize_angle_deg(g_yaw_deg - s_yaw_ref);
        Motion_Stop();
        s_state = MOTION_DONE;
        USART_Print("MOVE_DONE,dL=");
        USART_PrintInt(dL);
        USART_Print(",dR=");
        USART_PrintInt(dR);
        USART_Print(",angErr=");
        USART_PrintFixed1(ang_err);
        USART_Println("");
        return;
    }


    distance_integral +=  under_arrival * dt;

    if (distance_integral > DIST_I_LIM)
        distance_integral = DIST_I_LIM;

    float base_speed = K_DIST_P * under_arrival + K_DIST_I * distance_integral;

    if (under_arrival < FINISH_ZONE_TICKS)
    {
        float koef = (float)under_arrival/ FINISH_ZONE_TICKS;
        base_speed = BASE_FINISH + koef * (base_speed - BASE_FINISH);
    }

    int16_t base = clamp_control((int16_t)lroundf(base_speed), BASE_MIN, BASE_MAX);

    int32_t ramp_done = doneAvg;
    if (ramp_done < START_RAMP_TICKS)
    {
        float k = (float)ramp_done / (float)START_RAMP_TICKS;
        float ramp_base = START_BASE + k * ((float)base - START_BASE);
        base = (int16_t)lroundf(ramp_base);
    }


    float yaw_err = normalize_angle_deg(g_yaw_deg - s_yaw_ref);
    float rate = g_gz_fast_dps;

    if ((uint32_t)(g_msTicks - s_move_start_ms) < START_BOOST_MS && doneAvg < 3)
    {
        int16_t pwmL = START_BOOST_L;
        int16_t pwmR = START_BOOST_R;
        Motor_SetSpeed(MOTOR_A, pwmL);
        Motor_SetSpeed(MOTOR_B, pwmR);
        Motion_Log(under_arrival, dL, dR, yaw_err, dL - dR, rate, base, 0, pwmL, pwmR);
        return;
    }

    if (abs(base) > BASE_MIN + 10)
    {
        yaw_integral += yaw_err * dt;
    }

    if (yaw_integral > YAW_I_LIM)
        yaw_integral = YAW_I_LIM;
    if (yaw_integral < -YAW_I_LIM)
        yaw_integral = -YAW_I_LIM;

    if (fabsf(rate) < YAW_D_DEADBAND)
        rate = 0.0f;

    float yaw_correction =
        K_YAW_P * yaw_err +
        K_YAW_I * yaw_integral +
        K_YAW_D * rate;

    if (yaw_correction > GYRO_CORR_LIM)
        yaw_correction = GYRO_CORR_LIM;
    if (yaw_correction < -GYRO_CORR_LIM)
        yaw_correction = -GYRO_CORR_LIM;

    int16_t corr = (int16_t)lroundf(yaw_correction);
    int32_t enc_err = dL - dR;
    int16_t enc_corr = (int16_t)lroundf(K_ENC_SYNC_P * (float)enc_err);
    enc_corr = clamp_control(enc_corr, -ENC_SYNC_LIM, ENC_SYNC_LIM);
    corr = clamp_control(corr + enc_corr, -PWM_MAX, PWM_MAX);

    int16_t pwmL = base - corr;
    int16_t pwmR = base + corr;

    pwmL = clamp_control(pwmL, -PWM_MAX, PWM_MAX);
    pwmR = clamp_control(pwmR, -PWM_MAX, PWM_MAX);

    {
        int16_t pwm_min = (doneAvg < PWM_MIN_RELEASE_TICKS) ? PWM_MIN_START : PWM_MIN_RUN;
        if (pwmL > 0 && pwmL < pwm_min)
            pwmL = pwm_min;
        if (pwmR > 0 && pwmR < pwm_min)
            pwmR = pwm_min;
    }

    Motor_SetSpeed(MOTOR_A, pwmL);
    Motor_SetSpeed(MOTOR_B, pwmR);
    Motion_Log(under_arrival, dL, dR, yaw_err, enc_err, rate, base, corr, pwmL, pwmR);
}


uint8_t Motion_RunDistance_Blocking(int32_t distance_mm,
                                    int16_t base_pwm,
                                    uint32_t timeout_ms)
{
    Motion_MoveDistance_mm(distance_mm, base_pwm);

    uint32_t t0 = g_msTicks;

    while (s_state == MOTION_RUNNING)
    {
        Motion_Update();
        if (timeout_ms &&
            (uint32_t)(g_msTicks - t0) > timeout_ms)
        {
            Motion_Stop();
            USART_Println("MOVE_TIMEOUT");
            return 0;
        }
    }
    return 1;
}
