#include "../Inc/init.h"
#include "init.h"

void PB7_Init(void)
{
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOBEN);

    MODIFY_REG(GPIOB->MODER,
               GPIO_MODER_MODER7,
               GPIO_MODER_MODER7_0); 

    CLEAR_BIT(GPIOB->OTYPER, GPIO_OTYPER_OT7);

    MODIFY_REG(GPIOB->OSPEEDR,
               GPIO_OSPEEDR_OSPEED7,
               GPIO_OSPEEDR_OSPEED7_0); 

    MODIFY_REG(GPIOB->PUPDR,
               GPIO_PUPDR_PUPD7,
               0U << GPIO_PUPDR_PUPD7_Pos);

    GPIOB->BSRR = (uint32_t)(1U << (7 + 16)); 
}

void SysTick_Init_1ms(void)
{
    CLEAR_BIT(SysTick->CTRL, SysTick_CTRL_ENABLE_Msk);

    uint32_t reload = 168000000U / 1000U - 1U;
    WRITE_REG(SysTick->LOAD, reload); 
    WRITE_REG(SysTick->VAL, 0U);

    CLEAR_BIT(SysTick->CTRL,
              SysTick_CTRL_CLKSOURCE_Msk |
                  SysTick_CTRL_TICKINT_Msk |
                  SysTick_CTRL_ENABLE_Msk);

    SET_BIT(SysTick->CTRL,
            SysTick_CTRL_CLKSOURCE_Msk | 
                SysTick_CTRL_TICKINT_Msk | 
                SysTick_CTRL_ENABLE_Msk);  
}
volatile uint32_t g_msTicks = 0U;