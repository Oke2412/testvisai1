#ifndef ROBOT_CONTROL_H
#define ROBOT_CONTROL_H

#include "main.h"

// Khởi tạo hệ thống điều khiển
void RobotControl_Init(void);

// Cập nhật vòng lặp điều khiển (gọi mỗi 10ms)
void RobotControl_Update(float dt);

#endif // ROBOT_CONTROL_H
