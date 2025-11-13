#include "moter.h"
#include "stm32f1xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include "stdio.h"
#include <main.h>
#include "stm32f1xx_hal.h"

void Mecanum_Init();
void Mecanum_CalculateWheelSpeeds(float vx, float vy, float vz, float* wheel_speeds);
void Mecanum_SetWheelSpeeds(float* wheel_speeds);
void Mecanum_Drive(float vx, float vy, float vz);