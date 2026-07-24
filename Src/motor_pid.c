/*
 * motor_pid.c
 *
 *  Created on: Jul 24, 2026
 *      Author: Asus
 */


#include "motor_pid.h"

void PID_Init(PID_Controller_t *pid, float p, float i, float d, float min_out, float max_out) {
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->out_min = min_out;
    pid->out_max = max_out;
}

float PID_Compute(PID_Controller_t *pid, float setpoint, float measured, float dt) {
    float error = setpoint - measured;

    pid->integral += error * dt;

    // Khâu chống bão hòa tích phân (Anti-windup)
    if (pid->integral > pid->out_max) pid->integral = pid->out_max;
    else if (pid->integral < pid->out_min) pid->integral = pid->out_min;

    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;

    float output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);

    // Giới hạn đầu ra PWM từ -100% đến 100%
    if (output > pid->out_max) return pid->out_max;
    if (output < pid->out_min) return pid->out_min;

    return output;
}

void Motor_Init(TIM_HandleTypeDef *htim_pwm_L, TIM_HandleTypeDef *htim_pwm_R) {
    // Bật cả 4 kênh PWM (2 kênh cho bánh trái, 2 kênh cho bánh phải)
    HAL_TIM_PWM_Start(htim_pwm_L, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(htim_pwm_L, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(htim_pwm_R, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(htim_pwm_R, TIM_CHANNEL_4);
}

/*
 * Hàm điều khiển 2 chân PWM cho 1 động cơ
 * ch_fwd: Kênh PWM chạy tiến
 * ch_rev: Kênh PWM chạy lùi
 * percent: Từ -100.0 đến 100.0
 */
void Motor_SetPWM(TIM_HandleTypeDef *htim, uint32_t ch_fwd, uint32_t ch_rev, float percent) {
    // Giới hạn phần trăm
    if (percent > 100.0f) percent = 100.0f;
    if (percent < -100.0f) percent = -100.0f;

    // Lấy giá trị thanh ghi tự nạp lại (Auto-reload) của Timer để băm xung cho đúng
    uint32_t arr_val = __HAL_TIM_GET_AUTORELOAD(htim);
    uint32_t ccr_val = (uint32_t)((fabs(percent) / 100.0f) * arr_val);

    if (percent > 0.0f) {
        // Chạy tiến: Kênh tiến xuất xung, kênh lùi tắt (0)
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, ccr_val);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, 0);
    }
    else if (percent < 0.0f) {
        // Chạy lùi: Kênh lùi xuất xung, kênh tiến tắt (0)
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, 0);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, ccr_val);
    }
    else {
        // Dừng động cơ: Cả 2 kênh đều tắt
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, 0);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, 0);
    }
}
