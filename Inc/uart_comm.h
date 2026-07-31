#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"

// Biến toàn cục để main.c có thể lấy ra sử dụng

extern uint8_t robot_mode;
extern float joy_x;
extern float joy_y;
extern float target_x;
extern float target_y;
extern float max_v_limit;
extern int8_t turn_direction; // 1: Trái, -1: Phải

// Hàm khởi tạo
void UART_Comm_Init(UART_HandleTypeDef *huart);
void UART_Comm_Task(void);

#endif
