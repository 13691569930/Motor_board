#include "motor.h"
#include "stm32f1xx_hal_uart.h"
#include "usart.h"
#include <stdint.h>
#include <main.h>
#include "stm32f1xx_hal.h"
#include "Receive_Data.h"
#include "string.h"

// 定义UART句柄（左前=USART2，右前=UART3,左后=USART4,右后=UART5）
#define UART_LF  &huart2
#define UART_RF  &huart3
#define UART_LR  &huart4
#define UART_RR  &huart5

// 硬件附加的发送数据长度（根据实际硬件调整，示例为10字节）
#define RX_OFFSET 1
// 通信缓冲区（需容纳附加数据+真实反馈数据）
uint8_t SendToMotor_buffer[32];
uint8_t ReceiveFromHost_buffer[32]; 
uint8_t SendToHost_buffer[32 + RX_OFFSET];
uint8_t ReceiveFromMotor_buffer_1[64+ RX_OFFSET];
uint8_t ReceiveFromMotor_buffer_2[64+ RX_OFFSET];
uint8_t ReceiveFromMotor_buffer_3[64+ RX_OFFSET];
uint8_t ReceiveFromMotor_buffer_4[64+ RX_OFFSET];

//定义发送和接收超时变量
uint32_t last_rx_time_host = 0;
uint32_t last_rx_time_motor = 0;

//定义接收数据索引
uint8_t rx_index_host = 0;
uint8_t rx_index_motor_1 = 0;
uint8_t rx_index_motor_2 = 0;
uint8_t rx_index_motor_3 = 0;
uint8_t rx_index_motor_4 = 0;


//定义ID
#define LF 1
#define RF 2
#define LR 3
#define RR 4
#define cmd_id 1

static uint8_t rx_host_byte;
static uint8_t rx_motor_byte_1;
static uint8_t rx_motor_byte_2;
static uint8_t rx_motor_byte_3;
static uint8_t rx_motor_byte_4;
// static uint8_t rx_byte;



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
    memcpy(SendToMotor_buffer, rx_data, 10);
    
    // 5. 修改ID为1
    SendToMotor_buffer[0] = cmd_id; // 强制将ID改为1
    
    // 6. 重新计算CRC
    CRC_8((char *)SendToMotor_buffer, 9, &crc);
    SendToMotor_buffer[9] = crc;
    
    // 7. 根据原始ID转发到对应的串口
    UART_HandleTypeDef *target_uart = motor_uart[motor_id - 1];
    HAL_StatusTypeDef status = HAL_UART_Transmit(target_uart , SendToMotor_buffer, 10, 100);
    
    
    //Test Printf
    // if (status == HAL_OK) {
    //     printf("Slave: Forwarded motor ID %d -> UART%d (ID changed to 1)\r\n", 
    //            motor_id, motor_id + 1);
    // }
    
    return status;
}

HAL_StatusTypeDef Slave_ReceiveFromMotor(UART_HandleTypeDef *huart, uint8_t *rx_data, uint16_t size){
    HAL_StatusTypeDef status;
    uint8_t crc;

    // 1. 接收数据
    status = HAL_UART_Receive(huart, rx_data, size, 500);
    if (status != HAL_OK) {
        return HAL_ERROR; // 接收失败
    }

    // 2. CRC校验
    CRC_8((char *)rx_data, size - 1 - RX_OFFSET, &crc);
    if (rx_data[size - 1 - RX_OFFSET] != crc) {
        return HAL_ERROR; // CRC校验失败
    }

    // 3. 复制数据到发送缓冲区
    memcpy(SendToHost_buffer, rx_data, size);

    return HAL_OK;
}


/**
 * @brief  主机UART接收中断回调函数
 * @param  huart: 触发中断的UART句柄
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    
    // 只处理与主机通信的串口
    if (huart->Instance == USART1) { 

        // 存储接收到的字节
        ReceiveFromHost_buffer[rx_index_host] = rx_host_byte;
        rx_index_host++;
        last_rx_time_host = HAL_GetTick();
        
            
        // 检查是否收到完整帧（10字节）
        if (rx_index_host >= 10) {
            
            // 处理并转发数据
            HAL_StatusTypeDef status=Slave_ForwardMotorData(huart, ReceiveFromHost_buffer, 10);
            if(status != HAL_OK) {
                // 处理错误
            }

            
            rx_index_host = 0;
        }

        HAL_UART_Receive_IT(huart, &rx_host_byte, 1);

    }
        
        
    

    if(huart->Instance == USART2) {
        // 处理左前电机反馈
        //把id改为2，ban掉其他3个轮子的串口，等待传输完成后再开启其他3个轮子的串口接收
        ReceiveFromMotor_buffer_1[rx_index_motor_1] = rx_motor_byte_1;
        rx_index_motor_1++;
    }
}



/**
 * @brief  超时处理函数（在主循环中调用）
 * @note   防止因数据不完整导致一直等待
 */
void TransmitTimeout(){
    uint32_t current_time = HAL_GetTick();
    if (rx_index_host > 0 && rx_index_host <10) {
        if(current_time - last_rx_time_host >= 100) {
        // 超时，重置接收状态
        rx_index_host = 0;
        HAL_UART_Receive_IT(&huart1, &rx_host_byte, 1);
        }

    }

    // if (rx_index_motor > 0 && rx_index_motor <10+RX_OFFSET) {
    // if(current_time - last_rx_time_motor >= 1000) {
    // // 超时，重置接收状态
    // uint8_t *test_num;
    // *test_num=rx_index_motor_1;
    // HAL_UART_Transmit(&huart1, test_num, 1, 100);
        

    // rx_index_motor_1 = 0;
    // HAL_UART_Receive_IT(&huart2, &rx_motor_byte_1, 1);
    // }

    //}
}


/**
 * @brief  从机初始化
 */
void Slave_Init(void) {
    // 启动主机UART接收中断
     

    memset(ReceiveFromHost_buffer, 0, sizeof(ReceiveFromHost_buffer));
    memset(SendToMotor_buffer, 0, sizeof(SendToMotor_buffer));

    HAL_UART_Receive_IT(&huart1, &rx_host_byte, 1);
    
    // printf("Slave Ready - Forwarding motor commands\n");
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        // 重置接收状态
        rx_index_host = 0;
        // 重新启动接收
        HAL_UART_Receive_IT(huart, &rx_host_byte, 1);
    }
}

