#ifndef MOTOR_PID_H
#define MOTOR_PID_H

#include "main.h"
#include <math.h>
#include "encoder.h" // <--- QUAN TRỌNG: PHẢI INCLUDE ENCODER.H ĐỂ NÓ NHẬN DIỆN ĐƯỢC RobotOdometry_t

typedef struct {
    float kp;
    float ki;
    float kd;

    float integral;
    float prev_error;
    float out_min;
    float out_max;
} PID_Controller_t;

typedef struct {
    uint32_t offset_fwd;
    uint32_t offset_rev;
} Motor_Offset_t;

void PID_Init(PID_Controller_t *pid, float p, float i, float d, float min_out, float max_out);
float PID_Compute(PID_Controller_t *pid, float setpoint, float measured, float dt);

void Motor_Init(TIM_HandleTypeDef *htim_pwm_L, TIM_HandleTypeDef *htim_pwm_R);
void Motor_SetPWM(TIM_HandleTypeDef *htim, uint32_t ch_fwd, uint32_t ch_rev, float percent, uint32_t arr_val, Motor_Offset_t *offset);

uint32_t Motor_AutoTuneSingleChannel(TIM_HandleTypeDef *htim_pwm, uint32_t ch_active, uint32_t ch_idle, TIM_HandleTypeDef *htim_enc, uint32_t arr_val);
void Motor_AutoTune(TIM_HandleTypeDef *htim_pwm, uint32_t ch_fwd, uint32_t ch_rev, TIM_HandleTypeDef *htim_enc, uint32_t arr_val, Motor_Offset_t *out_offset);

// Hàm Điều Khiển Bám Vận Tốc Kín Bằng PID
void Robot_Drive_ClosedLoop(float target_v_mps, float target_w_radps,
                            RobotOdometry_t *odom, float dt,
                            PID_Controller_t *pid_L, PID_Controller_t *pid_R,
                            TIM_HandleTypeDef *htim_pwm_L, TIM_HandleTypeDef *htim_pwm_R,
                            uint32_t arr_L, uint32_t arr_R,
                            Motor_Offset_t *offset_L, Motor_Offset_t *offset_R);

#endif
