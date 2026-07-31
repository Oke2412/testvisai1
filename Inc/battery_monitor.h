/*
 * battery_monitor.h
 *
 *  Created on: Jul 31, 2026
 *      Author: Asus
 */

#ifndef BATTERY_MONITOR_H
#define BATTERY_MONITOR_H

#include "main.h"
#include "motor_pid.h"

// Hàm khởi tạo: Lấy mẫu điện áp lúc mới bật nguồn làm chuẩn
void Battery_Init(ADC_HandleTypeDef *hadc);

// Hàm cập nhật: Đọc ADC và lọc nhiễu (Gọi mỗi 10ms)
void Battery_Update(void);

// Hàm tính toán bù Offset: Đưa Offset gốc vào, lấy Offset thực tế ra
void Battery_ApplyOffsetCompensation(Motor_Offset_t *base_L, Motor_Offset_t *base_R,
                                     Motor_Offset_t *real_L, Motor_Offset_t *real_R);

// Hàm lấy điện áp hiện tại (Dùng để gửi lên App / ROS)
float Battery_GetVoltage(void);

#endif
