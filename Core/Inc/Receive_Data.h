#include "moter.h"
#include "stm32f1xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include "stdio.h"
#include <main.h>
#include "stm32f1xx_hal.h"
#include "Mecanum_Wheel.h"

HAL_StatusTypeDef Slave_ForwardMotorData(UART_HandleTypeDef *huart, uint8_t *rx_data, uint16_t size);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void TransmitTimeout();
void Slave_Init(void);