#ifndef __USART1_H
#define	__USART1_H

#include "stm32f10x.h"
#include <stdio.h>

extern void USART1_SendByte(const int8_t *Data,uint8_t len);
extern void USART3_SendByte(const int8_t *Data,uint8_t len);
extern void USART1_Config(void);
extern void USART3_Config(void);

//extern int fputc(int ch, FILE *f);

extern void Serial_SendByte(uint8_t Byte);
extern void Serial_SendString(char *String);
extern void USART1_setBaudRate(uint32_t baudRate);
extern void Serial_SendNumber(uint32_t Number, uint8_t Length);
extern uint32_t Serial_Pow(uint32_t X, uint32_t Y);

extern void Serial_Printf(char *format, ...);
#endif /* __USART1_H */

