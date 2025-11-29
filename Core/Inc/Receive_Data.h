#include "motor.h"
#include "stm32f1xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <main.h>
#include "stm32f1xx_hal.h"
#include "string.h"

HAL_StatusTypeDef Slave_ForwardMotorData(UART_HandleTypeDef *huart, uint8_t *rx_data, uint16_t size);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void TransmitTimeout();
void Slave_Init(void);
HAL_StatusTypeDef Slave_TransmitToHost(UART_HandleTypeDef *huart, uint8_t *tx_data, uint16_t size);
void Test_UART2_Buffer(void);