#include "motor.h"

static void Motor_ClockInit(void);
static void Motor_GPIO_DirPins_Init(void);
static void Motor_GPIO_PwmPins_Init(void);
static void Motor_TIM1_Init(void);

static void Motor_SetDir(MotorId id, int8_t dir);
static void Motor_SetPwm(MotorId id, uint16_t value);

static volatile int16_t s_motor_cmd[2] = {0, 0};
static volatile int8_t s_motor_dir[2] = {0, 0};
static volatile uint16_t s_motor_pwm[2] = {0, 0};

#define MOTOR_A_TRIM_NUM 100U
#define MOTOR_A_TRIM_DEN 100U
#define MOTOR_B_TRIM_NUM 100U
#define MOTOR_B_TRIM_DEN 100U

static void Motor_ClockInit(void)
{
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN);
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOEEN);

    SET_BIT(RCC->APB2ENR, RCC_APB2ENR_TIM1EN);
}

static void Motor_GPIO_DirPins_Init(void)
{
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIODEN);


    MODIFY_REG(GPIOD->MODER,
               GPIO_MODER_MODER4_Msk |
                   GPIO_MODER_MODER5_Msk |
                   GPIO_MODER_MODER6_Msk |
                   GPIO_MODER_MODER7_Msk,
               (0x1UL << GPIO_MODER_MODER4_Pos) |
                   (0x1UL << GPIO_MODER_MODER5_Pos) |
                   (0x1UL << GPIO_MODER_MODER6_Pos) |
                   (0x1UL << GPIO_MODER_MODER7_Pos));

    CLEAR_BIT(GPIOD->OTYPER,
              GPIO_OTYPER_OT_4 |
                  GPIO_OTYPER_OT_5 |
                  GPIO_OTYPER_OT_6 |
                  GPIO_OTYPER_OT_7);

    MODIFY_REG(GPIOD->OSPEEDR,
               GPIO_OSPEEDR_OSPEED4_Msk |
                   GPIO_OSPEEDR_OSPEED5_Msk |
                   GPIO_OSPEEDR_OSPEED6_Msk |
                   GPIO_OSPEEDR_OSPEED7_Msk,
               (0x3UL << GPIO_OSPEEDR_OSPEED4_Pos) |
                   (0x3UL << GPIO_OSPEEDR_OSPEED5_Pos) |
                   (0x3UL << GPIO_OSPEEDR_OSPEED6_Pos) |
                   (0x3UL << GPIO_OSPEEDR_OSPEED7_Pos));

    MODIFY_REG(GPIOD->PUPDR,
               GPIO_PUPDR_PUPD4_Msk |
                   GPIO_PUPDR_PUPD5_Msk |
                   GPIO_PUPDR_PUPD6_Msk |
                   GPIO_PUPDR_PUPD7_Msk,
               0U);

    GPIOD->BSRR = GPIO_BSRR_BR_4 |
                  GPIO_BSRR_BR_5 |
                  GPIO_BSRR_BR_6 |
                  GPIO_BSRR_BR_7;
}

static void Motor_GPIO_PwmPins_Init(void)
{
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOEEN);

    MODIFY_REG(GPIOE->MODER,
               GPIO_MODER_MODER9_Msk |
                   GPIO_MODER_MODER11_Msk,
               (0x2UL << GPIO_MODER_MODER9_Pos) |
                   (0x2UL << GPIO_MODER_MODER11_Pos));

    CLEAR_BIT(GPIOE->OTYPER, GPIO_OTYPER_OT_9 | GPIO_OTYPER_OT_11);

    MODIFY_REG(GPIOE->OSPEEDR,
               GPIO_OSPEEDR_OSPEED9_Msk |
                   GPIO_OSPEEDR_OSPEED11_Msk,
               (0x3UL << GPIO_OSPEEDR_OSPEED9_Pos) |
                   (0x3UL << GPIO_OSPEEDR_OSPEED11_Pos)); 

    MODIFY_REG(GPIOE->PUPDR,
               GPIO_PUPDR_PUPD9_Msk | GPIO_PUPDR_PUPD11_Msk,
               0U);

    MODIFY_REG(GPIOE->AFR[1],
               GPIO_AFRH_AFSEL9_Msk |
                   GPIO_AFRH_AFSEL11_Msk,
               (0x1UL << GPIO_AFRH_AFSEL9_Pos) |
                   (0x1UL << GPIO_AFRH_AFSEL11_Pos)); 
}


static void Motor_TIM1_Init(void)
{
    CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN); 

    WRITE_REG(TIM1->PSC, MOTOR_TIM1_PSC);
    WRITE_REG(TIM1->ARR, MOTOR_TIM1_ARR);

    MODIFY_REG(TIM1->CCMR1,
               TIM_CCMR1_CC1S_Msk |
                   TIM_CCMR1_OC1M_Msk |
                   TIM_CCMR1_OC1PE_Msk,
               (0x0 << TIM_CCMR1_CC1S_Pos) |
                   (0x6 << TIM_CCMR1_OC1M_Pos) |
                   TIM_CCMR1_OC1PE);

    MODIFY_REG(TIM1->CCMR1,
               TIM_CCMR1_CC2S_Msk |
                   TIM_CCMR1_OC2M_Msk |
                   TIM_CCMR1_OC2PE_Msk,
               (0x0 << TIM_CCMR1_CC2S_Pos) |
                   (0x6 << TIM_CCMR1_OC2M_Pos) |
                   TIM_CCMR1_OC2PE);

    MODIFY_REG(TIM1->CCER,
               TIM_CCER_CC1E_Msk |
                   TIM_CCER_CC2E_Msk,
               TIM_CCER_CC1E | TIM_CCER_CC2E);

    WRITE_REG(TIM1->CCR1, 0);
    WRITE_REG(TIM1->CCR2, 0);

    SET_BIT(TIM1->CR1, TIM_CR1_ARPE);
    SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    SET_BIT(TIM1->EGR, TIM_EGR_UG);
    SET_BIT(TIM1->CR1, TIM_CR1_CEN);
}

static void Motor_SetDir(MotorId id, int8_t dir)
{
    if (id == MOTOR_A || id == MOTOR_B)
        s_motor_dir[id] = dir;

    switch (id)
    {
    case MOTOR_A:
        if (dir > 0)
        {
            GPIOD->BSRR = GPIO_BSRR_BR_4; 
            GPIOD->BSRR = GPIO_BSRR_BS_5;
        }
        else if (dir < 0) 
        {
            GPIOD->BSRR = GPIO_BSRR_BS_4;
            GPIOD->BSRR = GPIO_BSRR_BR_5; 
        }
        else 
        {
            GPIOD->BSRR = GPIO_BSRR_BR_4 |
                          GPIO_BSRR_BR_5;
        }
        break;

    case MOTOR_B:
        if (dir > 0)
        {
            GPIOD->BSRR = GPIO_BSRR_BR_6;
            GPIOD->BSRR = GPIO_BSRR_BS_7;
        }
        else if (dir < 0)
        {
            GPIOD->BSRR = GPIO_BSRR_BS_6;
            GPIOD->BSRR = GPIO_BSRR_BR_7;
        }
        else
        {
            GPIOD->BSRR = GPIO_BSRR_BR_6 |
                          GPIO_BSRR_BR_7;
        }
        break;
    }
}

static void Motor_SetPwm(MotorId id, uint16_t value)
{
    if (value > MOTOR_PWM_MAX)
        value = MOTOR_PWM_MAX;

    if (id == MOTOR_A || id == MOTOR_B)
        s_motor_pwm[id] = value;

    if (id == MOTOR_A)
        WRITE_REG(TIM1->CCR1, value);
    else
        WRITE_REG(TIM1->CCR2, value);
}

void Motor_Init(void)
{
    Motor_ClockInit();
    Motor_GPIO_DirPins_Init();
    Motor_GPIO_PwmPins_Init();
    Motor_TIM1_Init();

    Motor_SetSpeed(MOTOR_A, 0);
    Motor_SetSpeed(MOTOR_B, 0);
}

void Motor_SetSpeed(MotorId id, int16_t speed)
{
    if (id != MOTOR_A && id != MOTOR_B)
        return;

    if (speed == 0)
    {
        s_motor_cmd[id] = 0;
        Motor_SetPwm(id, 0);
        Motor_SetDir(id, 0);
        return;
    }

    int8_t dir = (speed > 0) ? +1 : -1;
    uint16_t mag = (speed > 0) ? speed : -speed;

    if (id == MOTOR_A)
        mag = (uint16_t)((mag * MOTOR_A_TRIM_NUM) / MOTOR_A_TRIM_DEN);
    else
        mag = (uint16_t)((mag * MOTOR_B_TRIM_NUM) / MOTOR_B_TRIM_DEN);

    if (mag > MOTOR_PWM_MAX)
        mag = MOTOR_PWM_MAX;

    s_motor_cmd[id] = (int16_t)((dir > 0) ? mag : -(int16_t)mag);
    Motor_SetDir(id, dir);
    Motor_SetPwm(id, mag);
}

void Motor_Stop(MotorId id)
{
    Motor_SetSpeed(id, 0);
}

int16_t Motor_GetCommand(MotorId id)
{
    if (id != MOTOR_A && id != MOTOR_B)
        return 0;
    return s_motor_cmd[id];
}

int8_t Motor_GetDirection(MotorId id)
{
    if (id != MOTOR_A && id != MOTOR_B)
        return 0;
    return s_motor_dir[id];
}

uint16_t Motor_GetPwm(MotorId id)
{
    if (id != MOTOR_A && id != MOTOR_B)
        return 0;
    return s_motor_pwm[id];
}
