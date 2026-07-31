#include "robot_control.h"
#include "uart_comm.h"
#include "motor_pid.h"
#include "encoder.h"
#include "icm20948.h"
#include "battery_monitor.h"
#include <stdbool.h>

// Biến ngoại tuyến từ main
extern RobotOdometry_t odom;
extern PID_Controller_t pid_left;
extern PID_Controller_t pid_right;
extern PID_Controller_t pid_heading;
extern ICM20948_Data_t imu_data;

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim5;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim8;

extern Motor_Offset_t offset_left_base, offset_right_base;
extern Motor_Offset_t offset_left_real, offset_right_real;
extern uint32_t arr_left, arr_right;

void RobotControl_Init(void) {
    // Để dự phòng cho các khởi tạo liên quan đến control sau này
}

void RobotControl_Update(float dt) {
    float cmd_v = 0.0f;
    float cmd_w = 0.0f;

    // 1. CẬP NHẬT ĐIỆN ÁP & TÍNH OFFSET BÙ TRỪ
    Battery_Update();
    Battery_ApplyOffsetCompensation(&offset_left_base, &offset_right_base,
                                    &offset_left_real, &offset_right_real);

    // 2. BỘ NÃO XỬ LÝ CHẾ ĐỘ HOẠT ĐỘNG
    if (robot_mode == 0) { // CHẾ ĐỘ DỪNG
        cmd_v = 0.0f;
        cmd_w = 0.0f;
    }
    else if (robot_mode == 1) { // CHẾ ĐỘ 5 NÚT BẤM
        float FIXED_SPEED_MPS = 0.6f;
        float FIXED_TURN_RADPS = 1.5f;

        cmd_v = (joy_y / 100.0f) * FIXED_SPEED_MPS;
        float raw_cmd_w = -(joy_x / 100.0f) * FIXED_TURN_RADPS;

        // --- HEADING HOLD ASSIST (Giữ thẳng hướng bằng IMU) ---
        static bool is_holding_heading = false;
        static float hold_angle = 0.0f;

        // Chỉ kích hoạt giữ hướng khi xe đang tiến/lùi và KHÔNG có lệnh rẽ
        if (fabs(cmd_v) > 0.01f && fabs(raw_cmd_w) < 0.01f) { 
            if (!is_holding_heading) {
                hold_angle = odom.theta; // Chốt góc ngay khoảnh khắc bắt đầu đi thẳng
                is_holding_heading = true;
            }
            
            float angle_error = hold_angle - odom.theta;
            while (angle_error > 3.14159f)  angle_error -= 2.0f * 3.14159f;
            while (angle_error < -3.14159f) angle_error += 2.0f * 3.14159f;
            
            // Dùng PID Heading để tính lượng bù
            cmd_w = PID_Compute(&pid_heading, 0.0f, -angle_error, dt);
            
            // Giới hạn lượng bù để tránh xe bị lạng lách gắt
            if (cmd_w > 0.8f) cmd_w = 0.8f;
            if (cmd_w < -0.8f) cmd_w = -0.8f;
        } else {
            // Đang bẻ lái hoặc đứng im -> Hủy chốt góc, rẽ theo lệnh Joystick
            is_holding_heading = false;
            cmd_w = raw_cmd_w;
        }
    }
    else if (robot_mode == 2) { // CHẾ ĐỘ ĐI TỚI TỌA ĐỘ A, B
        float dx = target_x - odom.x;
        float dy = target_y - odom.y;
        float distance = sqrtf(dx*dx + dy*dy);
        float target_heading = atan2f(dy, dx);
        float heading_error = target_heading - odom.theta;
        
        while (heading_error > 3.14159f)  heading_error -= 2.0f * 3.14159f;
        while (heading_error < -3.14159f) heading_error += 2.0f * 3.14159f;

        if (distance < 0.05f) {
            robot_mode = 0;
            cmd_v = 0.0f;
            cmd_w = 0.0f;
        }
        else {
            cmd_w = 2.0f * heading_error;
            if (cmd_w > 1.5f) cmd_w = 1.5f;
            if (cmd_w < -1.5f) cmd_w = -1.5f;

            if (fabs(heading_error) > 0.78f) {
                cmd_v = 0.0f;
            } else {
                cmd_v = 0.8f * distance;
                if (cmd_v > 0.4f) cmd_v = 0.4f;
            }
        }
    }
    else if (robot_mode == 3) { // CHẾ ĐỘ QUAY 90 ĐỘ (BÀN CỜ)
        static float target_angle = 0.0f;
        static uint8_t prev_mode = 0;
        
        if (prev_mode != 3) {
            // Tìm góc ô cờ gần nhất (0, 90, 180, 270)
            float current_grid = roundf(odom.theta / (3.14159f / 2.0f));
            target_angle = (current_grid + turn_direction) * (3.14159f / 2.0f);
        }
        
        float angle_error = target_angle - odom.theta;
        while (angle_error > 3.14159f)  angle_error -= 2.0f * 3.14159f;
        while (angle_error < -3.14159f) angle_error += 2.0f * 3.14159f;
        
        if (fabs(angle_error) < 0.05f) {
            robot_mode = 0;
            cmd_v = 0.0f;
            cmd_w = 0.0f;
        } else {
            cmd_v = 0.0f;
            cmd_w = PID_Compute(&pid_heading, 0.0f, -angle_error, dt);
            if (cmd_w > 1.5f) cmd_w = 1.5f;
            if (cmd_w < -1.5f) cmd_w = -1.5f;
        }
        prev_mode = robot_mode;
    }

    // 3. ĐƯA LỆNH CHUẨN XÁC XUỐNG PID ENCODER
    Robot_Drive_ClosedLoop(
        cmd_v, cmd_w,
        &odom, dt,
        &pid_left, &pid_right,
        &htim2, &htim5, arr_left, arr_right,
        &offset_left_base, &offset_right_base
    );
}
