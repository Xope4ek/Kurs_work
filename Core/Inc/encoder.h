#ifndef ENCODER_H
#define ENCODER_H

#include "stm32f4xx.h"
#include "traektory.h"

//PA5
#define ENC_L_GPIO GPIOA
#define ENC_L_GPIO_CLK RCC_AHB1ENR_GPIOAEN
#define ENC_L_PIN 5
#define ENC_L_EXTI_LINE 5

//PA6
#define ENC_R_GPIO GPIOD
#define ENC_R_GPIO_CLK RCC_AHB1ENR_GPIODEN
#define ENC_R_PIN 6
#define ENC_R_EXTI_LINE 6

#define ENC_IRQN EXTI9_5_IRQn

#define ENC_PULSES_PER_REV 40U 

#define WHEEL_DIAMETER_MM 66.0f
#define WHEEL_CIRCUMFERENCE_MM (3.1415926f * WHEEL_DIAMETER_MM)

#define ENC_MM_PER_TICK (WHEEL_CIRCUMFERENCE_MM / ENC_PULSES_PER_REV) * 0.95f
#define ENC_M_PER_TICK (ENC_MM_PER_TICK / 1000.0f)

#define ENC_MIN_TICK_INTERVAL_MS 10U


    void Encoder_Init(void);

    void Encoder_GetAndResetTicks(uint32_t *leftTicks, uint32_t *rightTicks);

    uint32_t Encoder_GetTotalLeft(void);
    uint32_t Encoder_GetTotalRight(void);

    float Encoder_TicksToMM(uint32_t ticks);
    float Encoder_TicksToMeters(uint32_t ticks);


#endif