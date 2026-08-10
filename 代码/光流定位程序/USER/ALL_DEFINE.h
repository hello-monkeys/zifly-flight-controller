#ifndef __ALL_DEFINE_H__
#define __ALL_DEFINE_H__
#include "stm32f10x.h"
#include "ALL_DATA.h"
#include "INIT.h"
#include "sys.h"
#include "I2C.h"
#include "SPI.h"
#include "nrf24l01.h"
#include "USART.h"
#include  "TIM.h"
#include "LED.h"
#include "mpu6050.h"
#include "imu.h"
#include "ANO_DT.h"
#include "Remote.h"
#include "control.h"
#include "myMath.h"
#undef SUCCESS
#define SUCCESS 0
#undef FAILED
#define FAILED  1
#define RCC_UART1		RCC_APB2Periph_GPIOA
#define GPIO_UART1		GPIOA
#define UART1_Pin_TX	GPIO_Pin_9
#define UART1_Pin_RX	GPIO_Pin_10

#define NVIC_UART1_P	5
#define NVIC_UART1_S	1
#define NVIC_UART2_P	4
#define NVIC_UART2_S	1
#define NVIC_UART3_P	3
#define NVIC_UART3_S	1
extern volatile uint8_t spl_flag;

#endif

