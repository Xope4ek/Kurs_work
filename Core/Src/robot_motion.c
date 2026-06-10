#include "robot_motion.h"
#include "motor.h"
#include "gyro.h"
#include "encoder.h"
#include "usart.h"

#include <math.h>
#include <stdint.h>

extern volatile uint32_t g_msTicks;
extern volatile float g_yaw_deg;
extern volatile float g_gz_fast_dps;
extern volatile float ang_err;

#define TURN_LOG_PERIOD_MS 100U

static void delay_ms(uint32_t ms)
{
    uint32_t t0 = g_msTicks;
    while ((uint32_t)(g_msTicks - t0) < ms)
    {
    }
}

static float normalize_angle_deg(float angle_deg)
{
    while (angle_deg > 180.0f)
        angle_deg -= 360.0f;

    while (angle_deg < -180.0f)
        angle_deg += 360.0f;

    return angle_deg;
}

static inline int16_t clamp_control(int16_t value, int16_t min_value, int16_t max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static float limit_rate(float prev, float target, float max_step)
{
    float d = target - prev;
    if (d > max_step)
        d = max_step;
    if (d < -max_step)
        d = -max_step;
    return prev + d;
}

static void TurnOpenLoop(float angle_deg, int16_t pwm)
{
    if (pwm < 550)
        pwm = 550;
    if (pwm > 800)
        pwm = 800;

    uint32_t duration_ms = (uint32_t)(fabsf(angle_deg) * 9.0f);
    if (duration_ms < 200U)
        duration_ms = 200U;
    if (duration_ms > 1800U)
        duration_ms = 1800U;

    if (angle_deg > 0.0f)
    {
        Motor_SetSpeed(MOTOR_A, -pwm);
        Motor_SetSpeed(MOTOR_B, pwm);
    }
    else
    {
        Motor_SetSpeed(MOTOR_A, pwm);
        Motor_SetSpeed(MOTOR_B, -pwm);
    }

    delay_ms(duration_ms);
    Motor_Stop(MOTOR_A);
    Motor_Stop(MOTOR_B);
}

static void Turn_Log(uint32_t *last_log,
                     float target,
                     float yaw,
                     float err,
                     float w,
                     float pwmL,
                     float pwmR,
                     int32_t encL,
                     int32_t encR,
                     uint32_t stable)
{
    if ((uint32_t)(g_msTicks - *last_log) < TURN_LOG_PERIOD_MS)
        return;
    *last_log = g_msTicks;

    USART_Print("TURN,t=");
    USART_PrintInt((int32_t)g_msTicks);
    USART_Print(",target=");
    USART_PrintFixed1(target);
    USART_Print(",yaw=");
    USART_PrintFixed1(yaw);
    USART_Print(",err=");
    USART_PrintFixed1(err);
    USART_Print(",gz=");
    USART_PrintFixed1(w);
    USART_Print(",pwmL=");
    USART_PrintInt((int32_t)pwmL);
    USART_Print(",pwmR=");
    USART_PrintInt((int32_t)pwmR);
    USART_Print(",encL=");
    USART_PrintInt(encL);
    USART_Print(",encR=");
    USART_PrintInt(encR);
    USART_Print(",stable=");
    USART_PrintInt((int32_t)stable);
    USART_Print(",ok=");
    USART_PrintlnInt(g_mpu_last_ok ? 1 : 0);
}

void TurnByAngleDeg(float angle_deg, int16_t pwm_max)
{
    #define LOOP_MS 5U
    #define STABLE_TICKS 10U 

    const float ANGLE_EPS = 2.2f; 
    const float STOP_W_EPS_DPS = 5.0f;  
    const float FINAL_ZONE_DEG = 20.0f; 
    const float STOP_ZONE_DEG = 1.5f;   
 
    const float KP_YAW = 5.0f;      // Пропорциональный для поворота
    const float KD_YAW = 1.30f;     // Дифференциальный для поворота
    const float W_MAX_DPS = 45.0f; 

    const float KP_SYNC = 0.35f;    // Синхронизация по энкодерам при повороте
    const float SYNC_LIM = 80.0f;

    const float PWM_MAX_TURN = (pwm_max > 0 && pwm_max <= 999) ? (float)pwm_max : 700.0f;

    const float PWM_MIN_FAR = 630.0f;  
    const float PWM_MIN_FINAL = 560.0f; 

    const float PWM_SLEW = 2.0f; //ограничиваем резкость изменения PWM

    #define NUDGE_PWM 630.0f
    #define NUDGE_ON_MS 35U
    #define NUDGE_OFF_MS 120U

    if (!Gyro_IsReady())
    {
        USART_Println("Turn: gyro unavailable, open-loop fallback");
        TurnOpenLoop(angle_deg, pwm_max);
        return;
    }

    g_turn_active = 1;
    Gyro_ResetYaw(0.0f);

    int32_t encL0 = (int32_t)Encoder_GetTotalLeft();
    int32_t encR0 = (int32_t)Encoder_GetTotalRight();

    float carry = ang_err * 0.6f;
    if (carry > 8.0f)
        carry = 8.0f;
    if (carry < -8.0f)
        carry = -8.0f;

    float target = normalize_angle_deg(angle_deg + carry);
    USART_Print("TURN_START,cmd=");
    USART_PrintFixed1(angle_deg);
    USART_Print(",carry=");
    USART_PrintFixed1(carry);
    USART_Print(",target=");
    USART_PrintFixed1(target);
    USART_Print(",pwmMax=");
    USART_PrintlnInt(pwm_max);

    uint32_t last = g_msTicks;
    uint32_t last_log = 0;
    uint32_t stable = 0;
    float pwm_prev = 0.0f;

    const uint32_t TURN_TIMEOUT_MS = 8000U;
    uint32_t t_start = g_msTicks;

    typedef enum
    {
        NUDGE_IDLE = 0,
        NUDGE_ON,
        NUDGE_OFF
    } nudge_state_t;
    nudge_state_t nudge_state = NUDGE_IDLE;
    uint32_t nudge_t0 = 0;
    int8_t nudge_sign = 0;

    while (1)
    {
        uint32_t now = g_msTicks;
        if ((uint32_t)(now - last) < LOOP_MS)
            continue;
        last = now;

        if ((uint32_t)(now - t_start) > TURN_TIMEOUT_MS)
        {
            USART_Println("Turn timeout");
            break;
        }

        Gyro_Update();

        float yaw = g_yaw_deg;
        float w = g_gz_fast_dps;

        float err = normalize_angle_deg(target - yaw);
        float aerr = fabsf(err);

        if (aerr <= ANGLE_EPS && fabsf(w) <= STOP_W_EPS_DPS)
        {
            stable++;
            if (stable >= STABLE_TICKS)
                break;
        }
        else
        {
            stable = 0;
        }

        if (nudge_state == NUDGE_IDLE)
        {
            if (aerr > STOP_ZONE_DEG &&
                aerr < (FINAL_ZONE_DEG * 0.8f) &&
                fabsf(w) < 6.0f)
            {
                nudge_sign = (err > 0.0f) ? +1 : -1;
                nudge_state = NUDGE_ON;
                nudge_t0 = g_msTicks;
            }
        }

        if (nudge_state == NUDGE_ON)
        {
            float p = NUDGE_PWM * (float)nudge_sign;

            Motor_SetSpeed(MOTOR_A, -(int16_t)p);
            Motor_SetSpeed(MOTOR_B, +(int16_t)p);

            if ((uint32_t)(g_msTicks - nudge_t0) >= NUDGE_ON_MS)
            {
                Motor_Stop(MOTOR_A);
                Motor_Stop(MOTOR_B);
                nudge_state = NUDGE_OFF;
                nudge_t0 = g_msTicks;
            }
            continue;
        }

        if (nudge_state == NUDGE_OFF)
        {
            Motor_Stop(MOTOR_A);
            Motor_Stop(MOTOR_B);


            if ((uint32_t)(g_msTicks - nudge_t0) >= NUDGE_OFF_MS)
            {
                nudge_state = NUDGE_IDLE;
                nudge_sign = 0;
            }
            continue;
        }

        float w_l = clamp_control(w, -W_MAX_DPS, +W_MAX_DPS);

        float u = KP_YAW * err - KD_YAW * w_l;
        float pwm = fabsf(u);

        if (aerr <= STOP_ZONE_DEG)
        {
            pwm = 0.0f;
        }
        else if (aerr < FINAL_ZONE_DEG)
        {
            float k = aerr / FINAL_ZONE_DEG; 
            float pwm_min = PWM_MIN_FINAL + k * (PWM_MIN_FAR - PWM_MIN_FINAL);
            if (pwm < pwm_min)
                pwm = pwm_min;
        }
        else
        {
            if (pwm < PWM_MIN_FAR)
                pwm = PWM_MIN_FAR;
        }

        pwm = clamp_control(pwm, 0.0f, PWM_MAX_TURN);

        pwm = limit_rate(pwm_prev, pwm, PWM_SLEW);
        pwm_prev = pwm;

        __disable_irq();
        int32_t encL = (int32_t)Encoder_GetTotalLeft() - encL0;
        int32_t encR = (int32_t)Encoder_GetTotalRight() - encR0;
        __enable_irq();

        float dL = (float)((encL >= 0) ? encL : -encL);
        float dR = (float)((encR >= 0) ? encR : -encR);

        float e_sync = (dL - dR);
        float sync = KP_SYNC * e_sync;
        sync = clamp_control(sync, -SYNC_LIM, +SYNC_LIM);

        float pwmL = clamp_control(pwm - sync, 0.0f, PWM_MAX_TURN);
        float pwmR = clamp_control(pwm + sync, 0.0f, PWM_MAX_TURN);

        if (err > 0.0f)
        {
            Motor_SetSpeed(MOTOR_A, -(int16_t)pwmL);
            Motor_SetSpeed(MOTOR_B, +(int16_t)pwmR);
        }
        else
        {
            Motor_SetSpeed(MOTOR_A, +(int16_t)pwmL);
            Motor_SetSpeed(MOTOR_B, -(int16_t)pwmR);
        }

        Turn_Log(&last_log, target, yaw, err, w, pwmL, pwmR, encL, encR, stable);
    }

    Motor_Stop(MOTOR_A);
    Motor_Stop(MOTOR_B);
    g_turn_active = 0;
    USART_Print("TURN_DONE,yaw=");
    USART_PrintFixed1(g_yaw_deg);
    USART_Println("");
}
