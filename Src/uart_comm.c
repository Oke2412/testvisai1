#include "uart_comm.h"
#include <string.h>
#include <stdlib.h>
#include "cmsis_os.h"

// Biến toàn cục
uint8_t robot_mode = 0;
float joy_x = 0.0f, joy_y = 0.0f;
float target_x = 0.0f, target_y = 0.0f;
int8_t turn_direction = 0; // 1: Trái, -1: Phải

#define RX_BUF_SIZE 64
static uint8_t rx_buffer[RX_BUF_SIZE];
static UART_HandleTypeDef *comm_huart;

void UART_Comm_Init(UART_HandleTypeDef *huart) {
    comm_huart = huart;
    // Bắt đầu nhận DMA bằng ngắt IDLE (nhận cả cụm cho đến khi rảnh)
    HAL_UARTEx_ReceiveToIdle_DMA(comm_huart, rx_buffer, RX_BUF_SIZE);
}

// Xử lý một chuỗi lệnh (chuỗi phải bắt đầu bằng '#' hoặc '*')
static void Process_Command(const char* cmd) {
    if (cmd[0] == '#') {
        if (cmd[1] == 'F') { // TIẾN
            robot_mode = 1;
            joy_x = 0.0f;
            joy_y = 100.0f;
        }
        else if (cmd[1] == 'B') { // LÙI
            robot_mode = 1;
            joy_x = 0.0f;
            joy_y = -100.0f;
        }
        else if (cmd[1] == 'L') { // XOAY TRÁI 90 ĐỘ
            robot_mode = 3;
            turn_direction = 1;
        }
        else if (cmd[1] == 'R') { // XOAY PHẢI 90 ĐỘ
            robot_mode = 3;
            turn_direction = -1;
        }
        else if (cmd[1] == 'S') { // DỪNG
            robot_mode = 0;
            joy_x = 0.0f;
            joy_y = 0.0f;
        }
    }
    else if (cmd[0] == '*') {
        if (cmd[1] == 'G') {
            // Copy chuỗi để không hỏng buffer gốc
            char temp_cmd[32];
            strncpy(temp_cmd, cmd, sizeof(temp_cmd) - 1);
            temp_cmd[sizeof(temp_cmd) - 1] = '\0';
            
            char *token = strtok(temp_cmd + 3, ","); // Bỏ qua "*G,"
            if (token != NULL) {
                target_x = atof(token);
                token = strtok(NULL, "#");
                if (token != NULL) {
                    target_y = atof(token);
                    robot_mode = 2; // Chuyển sang tự hành
                }
            }
        }
    }
}

extern osMessageQueueId_t UartCmdQueueHandle;

// Task xử lý lệnh (Được gọi liên tục trong StartTask04)
void UART_Comm_Task(void) {
    char cmd_buffer[32]; // Dùng mảng 32 bytes hứng tin nhắn từ Queue
    
    // Đứng chờ (Blocking) đến khi có tin nhắn trong Queue
    if (osMessageQueueGet(UartCmdQueueHandle, cmd_buffer, NULL, osWaitForever) == osOK) {
        Process_Command(cmd_buffer);
    }
}

// Callback khi DMA nhận xong hoặc có cờ IDLE (Chạy trong Ngắt)
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == comm_huart->Instance) {
        // Đảm bảo chuỗi kết thúc bằng NULL để xử lý như C-string
        rx_buffer[Size] = '\0';
        
        // Bắn vào Queue để Task lấy ra xử lý. Dùng 0 timeout vì đang ở trong Ngắt
        osMessageQueuePut(UartCmdQueueHandle, rx_buffer, 0, 0);

        // Khởi động lại DMA nhận lần tiếp theo
        HAL_UARTEx_ReceiveToIdle_DMA(comm_huart, rx_buffer, RX_BUF_SIZE);
    }
}

