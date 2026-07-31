#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"
#include <math.h> // <--- ĐÃ THÊM THƯ VIỆN TOÁN HỌC

#define PI 3.14159265359f // <--- ĐÃ THÊM SỐ PI

// --- THÔNG SỐ CƠ KHÍ ---
#define WHEEL_DIAMETER_M      0.068f   // 68mm
#define WHEEL_BASE_M          0.175f   // 17.5cm (Khoảng cách 2 bánh)
#define GEAR_RATIO            47.5f    // Tỉ số truyền động cơ
#define ENCODER_PPR           11.0f    // Số xung trên 1 vòng trục động cơ
#define ENCODER_MODE_MULT     2.0f

#define PULSES_PER_REV        (ENCODER_PPR * ENCODER_MODE_MULT * GEAR_RATIO)
#define DISTANCE_PER_PULSE    ((PI * WHEEL_DIAMETER_M) / PULSES_PER_REV)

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

    // <--- ĐÃ THÊM TỌA ĐỘ VÀ GÓC CHO ROS
    float x;
    float y;
    float theta;
} RobotOdometry_t;

void Encoder_Init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right);
void Encoder_Update(RobotOdometry_t *odom, TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right, float dt_seconds);
void Odometry_Update(RobotOdometry_t *odom, TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right, float imu_gz_dps, float dt_seconds);

#endif
