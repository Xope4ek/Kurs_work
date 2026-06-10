#ifndef INIT_H
#define INIT_H

#include <stdint.h>
#include "stm32f429xx.h"
#include "stm32f4xx.h"
#include "traektory.h"
void PB7_Init(void); 
void SysTick_Init_1ms(void);
extern volatile uint32_t g_msTicks; 

#endif