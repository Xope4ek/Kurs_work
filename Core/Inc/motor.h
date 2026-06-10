#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>
#include "stm32f429xx.h"
#include "stm32f4xx.h"
#include "traektory.h"
#define MOTOR_TIM1_PSC 7  
#define MOTOR_TIM1_ARR 1000

#define MOTOR_PWM_MAX MOTOR_TIM1_ARR 

typedef enum
{
    MOTOR_A = 0,
    MOTOR_B = 1 
} MotorId;

void Motor_Init(void);

void Motor_SetSpeed(MotorId id, int16_t speed);

void Motor_Stop(MotorId id);
int16_t Motor_GetCommand(MotorId id);
int8_t Motor_GetDirection(MotorId id);
uint16_t Motor_GetPwm(MotorId id);

#endif 
