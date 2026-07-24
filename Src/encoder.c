#include "encoder.h"

void Encoder_Init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right) {
    HAL_TIM_Encoder_Start(htim_left, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(htim_right, TIM_CHANNEL_ALL);

    htim_left->Instance->CNT = 0;
    htim_right->Instance->CNT = 0;
}

void Encoder_Update(RobotOdometry_t *odom, TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right, float dt_seconds) {
    // 1. Đọc timer (ép kiểu int16_t để tự động xử lý tràn timer 16-bit 0-65535)
    int16_t cnt_left = (int16_t)htim_left->Instance->CNT;
    int16_t cnt_right = (int16_t)htim_right->Instance->CNT;

    // 2. Tính số xung chênh lệch so với lần đọc trước
    int16_t delta_left = cnt_left - odom->left.prev_cnt;
    int16_t delta_right = cnt_right - odom->right.prev_cnt;

    odom->left.prev_cnt = cnt_left;
    odom->right.prev_cnt = cnt_right;

    odom->left.total_pulses += delta_left;
    odom->right.total_pulses += delta_right;

    // 3. Tính toán RPM và vận tốc (m/s)
    if (dt_seconds > 0.0f) {
        odom->left.rpm = ((float)delta_left / PULSES_PER_REV) * (60.0f / dt_seconds);
        odom->right.rpm = ((float)delta_right / PULSES_PER_REV) * (60.0f / dt_seconds);

        odom->left.velocity_mps = ((float)delta_left * DISTANCE_PER_PULSE) / dt_seconds;
        odom->right.velocity_mps = ((float)delta_right * DISTANCE_PER_PULSE) / dt_seconds;

        // 4. Tính toán động học Robot (Kinematics)
        odom->robot_v = (odom->right.velocity_mps + odom->left.velocity_mps) / 2.0f;
        odom->robot_omega = (odom->right.velocity_mps - odom->left.velocity_mps) / WHEEL_BASE_M;
    }
}
