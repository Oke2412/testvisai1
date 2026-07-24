#ifndef MOTOR_PID_H
#define MOTOR_PID_H

#include "main.h"
#include <math.h>

typedef struct {
    float kp;
    float ki;
    float kd;

    float integral;
    float prev_error;
    float out_min;
    float out_max;
} PID_Controller_t;

void PID_Init(PID_Controller_t *pid, float p, float i, float d, float min_out, float max_out);
float PID_Compute(PID_Controller_t *pid, float setpoint, float measured, float dt);

// Sửa lại hàm init và điều khiển motor
void Motor_Init(TIM_HandleTypeDef *htim_pwm_L, TIM_HandleTypeDef *htim_pwm_R);
void Motor_SetPWM(TIM_HandleTypeDef *htim, uint32_t ch_fwd, uint32_t ch_rev, float percent);

#endif
