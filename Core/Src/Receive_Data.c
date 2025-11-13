#include "moter.h"
#include "stm32f1xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include "stdio.h"
#include <main.h>
#include "stm32f1xx_hal.h"
#include "Mecanum_Wheel.h"
#include "Receive_Data.h"

// 定义UART句柄（左前=USART2，右前=UART3,左后=USART4,右后=UART5）
#define UART_LF  &huart2
#define UART_RF  &huart3
#define UART_LR  &huart4
#define UART_RR  &huart5

// 硬件附加的发送数据长度（根据实际硬件调整，示例为10字节）
#define RX_OFFSET 1
// 通信缓冲区（需容纳附加数据+真实反馈数据）
uint8_t SendToMotor_buffer[32];
uint8_t ReceiveFromHost_buffer[64]; 
uint8_t SendToHost_buffer[32 + RX_OFFSET];
uint8_t ReceiveFromMotor_buffer[64+ RX_OFFSET];

//定义发送和接收超时变量
uint32_t last_rx_time = 0;

//定义接收数据索引
uint16_t rx_index = 0;

//定义ID
#define LF 1
#define RF 2
#define LR 3
#define RR 4
#define cmd_id 1




/**
 * @brief  从机串口数据转发处理
 * @param  huart: 接收数据的UART句柄（与主机通信的串口）
 * @param  rx_data: 接收到的原始数据
 * @param  size: 数据长度
 * @retval HAL状态
 */
HAL_StatusTypeDef Slave_ForwardMotorData(UART_HandleTypeDef *huart, uint8_t *rx_data, uint16_t size) {
    // 定义四个电机的串口句柄
    static UART_HandleTypeDef *motor_uart[4] = {
        UART_LF,  // ID 1 -> 串口2
        UART_RF,  // ID 2 -> 串口3  
        UART_LR,  // ID 3 -> 串口4
        UART_RR   // ID 4 -> 串口5
    };
    
    // uint8_t tx_buf[10];
    uint8_t crc;
    uint8_t motor_id;
    
    // 1. 检查数据长度和基本格式
    if (size != 10) {
        return HAL_ERROR; // 数据长度错误
    }
    
    // 2. CRC校验
    CRC_8((char *)rx_data, 9, &crc);
    if (rx_data[9] != crc) {
        return HAL_ERROR; // CRC校验失败
    }
    
    // 3. 提取电机ID并检查有效性
    motor_id = rx_data[0];
    if (motor_id < 1 || motor_id > 4) {
        return HAL_ERROR; // 无效的电机ID
    }
    
    // 4. 复制原始数据到发送缓冲区
    memcpy(SendToMotor_buffer, ReceiveFromHost_buffer, 10);
    
    // 5. 修改ID为1
    SendToMotor_buffer[0] = cmd_id; // 强制将ID改为1
    
    // 6. 重新计算CRC
    CRC_8((char *)SendToMotor_buffer, 9, &crc);
    SendToMotor_buffer[9] = crc;
    
    // 7. 根据原始ID转发到对应的串口
    UART_HandleTypeDef *target_uart = motor_uart[motor_id - 1];
    HAL_StatusTypeDef status = HAL_UART_Transmit(target_uart, SendToMotor_buffer, 10, 100);
    
    
    //Test Printf
    // if (status == HAL_OK) {
    //     printf("Slave: Forwarded motor ID %d -> UART%d (ID changed to 1)\r\n", 
    //            motor_id, motor_id + 1);
    // }
    
    return status;
}


/**
 * @brief  主机UART接收中断回调函数
 * @param  huart: 触发中断的UART句柄
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    // static uint8_t rx_buffer[64];
    // static uint16_t rx_index = 0;
    
    // 只处理与主机通信的串口
    if (huart->Instance == USART1) { 
        uint8_t received_byte;
        HAL_UART_Receive_IT(huart, &received_byte, 1);


        // 存储接收到的字节
        ReceiveFromHost_buffer[rx_index] = received_byte;
        rx_index++;
        last_rx_time = HAL_GetTick();
        
        // 简单的帧头检测：0xAA作为帧起始
        // if (received_byte == 0xAA && !is_receiving) {
        //     is_receiving = 1;
        //     rx_index = 0;
        //     rx_buffer[rx_index++] = received_byte;
        //     return;
        // }
        
            
        // 检查是否收到完整帧（10字节）
        if (rx_index >= 10) {
            
            // 处理并转发数据
            Slave_ForwardMotorData(huart, ReceiveFromHost_buffer, 10);
            
            rx_index = 0;
        }
        
    }
}



/**
 * @brief  超时处理函数（在主循环中调用）
 * @note   防止因数据不完整导致一直等待
 */
void TransmitTimeout(){
    uint32_t current_time = HAL_GetTick();
    if (rx_index > 0 && rx_index <10) {
        if(current_time - last_rx_time >= 200) {
        // 超时，重置接收状态
        rx_index = 0;
        }
    }
}


/**
 * @brief  从机初始化
 */
void Slave_Init(void) {
    // 启动主机UART接收中断
    uint8_t rx_byte;
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    
    // printf("Slave Ready - Forwarding motor commands\n");
}



