/*
 * battery_monitor.c
 *
 *  Created on: Jul 31, 2026
 *      Author: Asus
 */


#include "battery_monitor.h"

// Hệ số chia áp = (9k + 1k) / 1k = 10.0
#define K_ADC_TO_VOLT ((3.3f / 4095.0f) * 10.0f)


static ADC_HandleTypeDef *bat_hadc;

static float last_valid_voltage = 12.0f; // Lưu giá trị cũ, chống giật khi lỗi ADC
static float vbat_base = 12.0f;
static float filt_vbat = 12.0f;
static float v_ratio = 1.0f;

// Hàm nội bộ: Đọc ADC thô
static float Read_Raw_Voltage(void) {
    HAL_ADC_Start(bat_hadc);

    // Ép Timeout = 2ms để không ảnh hưởng vòng lặp PID
    if (HAL_ADC_PollForConversion(bat_hadc, 2) == HAL_OK) {
        uint32_t raw_adc = HAL_ADC_GetValue(bat_hadc);
        // Cập nhật giá trị mới nhất
        last_valid_voltage = (float)raw_adc * K_ADC_TO_VOLT;
    }
    HAL_ADC_Stop(bat_hadc);

    // Nếu lỗi Timeout, nó sẽ tự động trả về giá trị của lần đọc thành công trước đó!
    return last_valid_voltage;
}

void Battery_Init(ADC_HandleTypeDef *hadc) {
    bat_hadc = hadc;

    // Đọc nháp vài lần cho tụ điện xả/nạp ổn định
    for(int i = 0; i < 5; i++) {
        Read_Raw_Voltage();
        HAL_Delay(2);
    }

    // Chốt điện áp gốc
    vbat_base = Read_Raw_Voltage();
    if (vbat_base < 6.0f) vbat_base = 12.0f; // Bảo vệ nếu không cắm pin
    filt_vbat = vbat_base;
}

void Battery_Update(void) {
    float current_v = Read_Raw_Voltage();

    filt_vbat = (0.1f * current_v) + (0.9f * filt_vbat);

    // Tính hệ số bù (Feedforward Ratio)
    if (filt_vbat > 5.0f) {
        v_ratio = vbat_base / filt_vbat;
    } else {
        v_ratio = 1.0f; // Tránh chia cho 0
    }
}

void Battery_ApplyOffsetCompensation(Motor_Offset_t *base_L, Motor_Offset_t *base_R,
                                     Motor_Offset_t *real_L, Motor_Offset_t *real_R)
{
    real_L->offset_fwd = (uint32_t)(base_L->offset_fwd * v_ratio);
    real_L->offset_rev = (uint32_t)(base_L->offset_rev * v_ratio);

    real_R->offset_fwd = (uint32_t)(base_R->offset_fwd * v_ratio);
    real_R->offset_rev = (uint32_t)(base_R->offset_rev * v_ratio);
}

float Battery_GetVoltage(void) {
    return filt_vbat;
}
