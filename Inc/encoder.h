#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

// --- THÔNG SỐ CƠ KHÍ ---
#define WHEEL_DIAMETER_M      0.065f   // 65mm
#define WHEEL_BASE_M          0.175f   // 17.5cm (Khoảng cách 2 bánh)
#define GEAR_RATIO            47.5f    // Tỉ số truyền động cơ
#define ENCODER_PPR           11.0f    // Số xung trên 1 vòng trục động cơ

// Hệ số đọc Encoder: Timer Mode đang là TI1 (Chỉ đọc 1 kênh, 2 cạnh) -> Nhân 2.
// Nếu bạn đổi sang TI1 và TI2 (X4), hãy đổi số này thành 4.
#define ENCODER_MODE_MULT     2.0f

// Số xung cho 1 vòng quay của bánh xe = 11 * 2 * 47.5 = 1045
#define PULSES_PER_REV        (ENCODER_PPR * ENCODER_MODE_MULT * GEAR_RATIO)
#define DISTANCE_PER_PULSE    ((3.14159265f * WHEEL_DIAMETER_M) / PULSES_PER_REV)

typedef struct {
    int32_t total_pulses;
    int16_t prev_cnt;
    float rpm;
    float velocity_mps; // Vận tốc m/s
} MotorEncoder_t;

typedef struct {
    MotorEncoder_t left;
    MotorEncoder_t right;
    float robot_v;        // Vận tốc tịnh tiến (m/s)
    float robot_omega;    // Vận tốc góc (rad/s)
} RobotOdometry_t;

void Encoder_Init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right);
void Encoder_Update(RobotOdometry_t *odom, TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right, float dt_seconds);

#endif
