#include "encoder.h"

void Encoder_Init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right) {
    HAL_TIM_Encoder_Start(htim_left, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(htim_right, TIM_CHANNEL_ALL);

    htim_left->Instance->CNT = 0;
    htim_right->Instance->CNT = 0;
}

// Hàm này gọi trong vòng lặp 10ms ở main.c
void Odometry_Update(RobotOdometry_t *odom,
                     TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right,
                     float imu_gz_dps, float dt_seconds)
{
    // --- 1. ENCODER (Tính Quãng Đường và Vận Tốc) ---
    int16_t cnt_left = (int16_t)htim_left->Instance->CNT;
    int16_t cnt_right = (int16_t)htim_right->Instance->CNT;

    int16_t delta_left = cnt_left - odom->left.prev_cnt;
    int16_t delta_right = cnt_right - odom->right.prev_cnt;
    odom->left.prev_cnt = cnt_left;
    odom->right.prev_cnt = cnt_right;

    odom->left.velocity_mps = ((float)delta_left * DISTANCE_PER_PULSE) / dt_seconds;
    odom->right.velocity_mps = ((float)delta_right * DISTANCE_PER_PULSE) / dt_seconds;
    
    // Vận tốc tịnh tiến (v) từ Encoder (Rất đáng tin cậy cho tịnh tiến)
    odom->robot_v = (odom->right.velocity_mps + odom->left.velocity_mps) / 2.0f;
    
    // --- 2. SỬ DỤNG GYRO CHO GÓC (Khắc phục trượt bánh của Encoder) ---
    // Đổi Gyro Z sang Radian/s
    float gyro_w_rad = imu_gz_dps * (PI / 180.0f);
    odom->robot_omega = gyro_w_rad; 

    // --- 3. CẬP NHẬT TỌA ĐỘ VÀ GÓC (ODOMETRY CỦA ROS) ---
    float dS = odom->robot_v * dt_seconds;

    // Cập nhật góc Heading (Theta) bằng Gyro
    odom->theta += odom->robot_omega * dt_seconds;

    // Ép góc Theta chuẩn hóa [-PI, PI]
    if (odom->theta > PI)  odom->theta -= 2.0f * PI;
    if (odom->theta < -PI) odom->theta += 2.0f * PI;

    // Tính tọa độ X, Y trên Map
    odom->x += dS * cosf(odom->theta);
    odom->y += dS * sinf(odom->theta);
}
