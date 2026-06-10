#ifndef USART_H
#define USART_H

#include "stm32f4xx.h"
#include <stdint.h>
#include "traektory.h"
#define USART_PCLK1_HZ 42000000UL

void USART3_Init(uint32_t baudrate);

void USART_WriteChar(char c);
void USART_WriteString(const char *s);

void USART_Print(const char *s);
void USART_Println(const char *s);

void USART_PrintInt(int32_t value);
void USART_PrintlnInt(int32_t value);

void USART_PrintHex(uint32_t value);
void USART_PrintlnHex(uint32_t value);

void USART_PrintFloat(float value, uint8_t digits);
void USART_PrintlnFloat(float value, uint8_t digits);

uint8_t USART_IsDataReceived(void);
char USART_ReadChar(void);
void USART_PrintFixed1(float x);
#endif