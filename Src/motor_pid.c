/*
 * motor_pid.c
 *
 *  Created on: Jul 24, 2026
 *      Author: Asus
 */


#include "motor_pid.h"
#include "math.h"
#include <stdlib.h>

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
/*
 * HÀM ĐIỀU KHIỂN BÁM VẬN TỐC (DÙNG ENCODER ĐỘC LẬP CHO TỪNG BÁNH)
 */
void Robot_Drive_ClosedLoop(float target_v_mps, float target_w_radps,
                            RobotOdometry_t *odom, float dt,
                            PID_Controller_t *pid_L, PID_Controller_t *pid_R,
                            TIM_HandleTypeDef *htim_pwm_L, TIM_HandleTypeDef *htim_pwm_R,
                            uint32_t arr_L, uint32_t arr_R,
                            Motor_Offset_t *offset_L, Motor_Offset_t *offset_R)
{
    // --- 1. TÍNH VẬN TỐC 2 BÁNH TỪ V MÀ W ---
    float cmd_speed_L = target_v_mps - (target_w_radps * WHEEL_BASE_M / 2.0f);
    float cmd_speed_R = target_v_mps + (target_w_radps * WHEEL_BASE_M / 2.0f);

    if (target_v_mps == 0.0f && target_w_radps == 0.0f) {
        pid_L->integral = 0.0f;
        pid_R->integral = 0.0f;
    }

    // --- 2. TÍNH PID ĐẦU RA (TỶ LỆ %) ---
    float pwm_L = PID_Compute(pid_L, cmd_speed_L, odom->left.velocity_mps, dt);
    float pwm_R = PID_Compute(pid_R, cmd_speed_R, odom->right.velocity_mps, dt);

    // [BƯỚC PHANH CỨNG] Khi tốc độ đã tụt về gần 0 (< 0.05 m/s),
    // cắt điện hoàn toàn để xe không bị rít do PID bù trừ lắt nhắt.
    if (target_v_mps == 0.0f && target_w_radps == 0.0f &&
        fabs(odom->left.velocity_mps) < 0.05f && fabs(odom->right.velocity_mps) < 0.05f) {
        pwm_L = 0.0f;
        pwm_R = 0.0f;
    }

    // --- 3. XUẤT PWM ---
    Motor_SetPWM(htim_pwm_L, TIM_CHANNEL_3, TIM_CHANNEL_4, pwm_L, arr_L, offset_L);
    Motor_SetPWM(htim_pwm_R, TIM_CHANNEL_3, TIM_CHANNEL_4, pwm_R, arr_R, offset_R);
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
void Motor_SetPWM(TIM_HandleTypeDef *htim, uint32_t ch_fwd, uint32_t ch_rev, float percent, uint32_t arr_val, Motor_Offset_t *offset) {
    // Giới hạn phần trăm an toàn
    if (percent > 100.0f) percent = 100.0f;
    if (percent < -100.0f) percent = -100.0f;

    if (percent > 0.0f) {
        // Tốc độ tiến: Ánh xạ (Map) từ offset_fwd đến arr_val
        uint32_t ccr_val = offset->offset_fwd + (uint32_t)((percent / 100.0f) * (arr_val - offset->offset_fwd));
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, ccr_val);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, 0);
    }
    else if (percent < 0.0f) {
        // Tốc độ lùi: Ánh xạ (Map) từ offset_rev đến arr_val
        float abs_percent = fabs(percent);
        uint32_t ccr_val = offset->offset_rev + (uint32_t)((abs_percent / 100.0f) * (arr_val - offset->offset_rev));
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, 0);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, ccr_val);
    }
    else {
        // Dừng động cơ (0%)
        __HAL_TIM_SET_COMPARE(htim, ch_fwd, 0);
        __HAL_TIM_SET_COMPARE(htim, ch_rev, 0);
    }
}


/*
 * Hàm tự động dò tìm điểm nhúc nhích cho 1 chiều quay
 */
uint32_t Motor_AutoTuneSingleChannel(TIM_HandleTypeDef *htim_pwm, uint32_t ch_active, uint32_t ch_idle, TIM_HandleTypeDef *htim_enc, uint32_t arr_val) {
    uint32_t found_offset = 0;

    // Đảm bảo động cơ đang dừng hẳn trước khi test
    __HAL_TIM_SET_COMPARE(htim_pwm, ch_idle, 0);
    __HAL_TIM_SET_COMPARE(htim_pwm, ch_active, 0);
    HAL_Delay(50);

    // Bước nhảy tăng PWM: Mỗi lần tăng 1% dải ARR (Ramp-up từ từ)
    uint32_t step = arr_val / 100;
    if (step == 0) step = 1;

    // Quét CCR từ 0 đến 60% ARR (đề phòng motor bị rít mỡ bò)
    for (uint32_t pulse = 0; pulse <= (arr_val * 6 / 10); pulse += step) {

        // 1. Xuất PWM
        __HAL_TIM_SET_COMPARE(htim_pwm, ch_active, pulse);

        // 2. Đợi 30ms để cuộn dây động cơ nạp từ thông và phản ứng
        HAL_Delay(10);

        // 3. Đọc giá trị Encoder ban đầu (ép kiểu int16_t để tự xử lý tràn timer 0-65535)
        int16_t start_cnt = (int16_t)htim_enc->Instance->CNT;

        // 4. Đợi 50ms để xem bánh xe có nhúc nhích tạo ra xung không
        HAL_Delay(30);

        // 5. Đọc giá trị Encoder lúc sau
        int16_t end_cnt = (int16_t)htim_enc->Instance->CNT;

        // 6. Tính số xung sinh ra (Delta)
        int16_t delta = end_cnt - start_cnt;

        if (abs(delta) >= 3) { // Ngưỡng lọc nhiễu rung lắc: >= 3 xung
            /*
             * LƯU Ý VẬT LÝ: Lực ma sát nghỉ luôn LỚN HƠN lực ma sát trượt.
             * Nghĩa là PWM để "bắt đầu nhúc nhích" sẽ hơi dư so với PWM để "duy trì quay rất chậm".
             * Do đó, ta lùi lại 1 step để lấy đúng mép offset chân thực nhất.
             */
            if (pulse > step) {
                found_offset = pulse - step;
            } else {
                found_offset = pulse;
            }
            break;
        }
    }

    // Tắt PWM lập tức sau khi dò xong
    __HAL_TIM_SET_COMPARE(htim_pwm, ch_active, 0);
    HAL_Delay(150); // Nghỉ 200ms để triệt tiêu quán tính trước khi test chiều ngược lại

    return found_offset;
}

/*
 * Hàm tự động dò cả 2 chiều Tiến & Lùi cho 1 động cơ
 */
void Motor_AutoTune(TIM_HandleTypeDef *htim_pwm, uint32_t ch_fwd, uint32_t ch_rev, TIM_HandleTypeDef *htim_enc, uint32_t arr_val, Motor_Offset_t *out_offset) {
    // Dò chiều Tiến
    out_offset->offset_fwd = Motor_AutoTuneSingleChannel(htim_pwm, ch_fwd, ch_rev, htim_enc, arr_val);

    // Dò chiều Lùi
    out_offset->offset_rev = Motor_AutoTuneSingleChannel(htim_pwm, ch_rev, ch_fwd, htim_enc, arr_val);
}
