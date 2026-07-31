#ifndef ICM20948_H
#define ICM20948_H

#include "main.h"
#include <math.h>
// I2C Address (AD0 = 0 -> 0x68, AD0 = 1 -> 0x69). Phải dịch trái 1 bit cho STM32 HAL.
#define ICM20948_ADDR         (0x68 << 1)

// --- REGISTERS QUAN TRỌNG ---
#define REG_BANK_SEL          0x7F
#define REG_PWR_MGMT_1        0x06  // Bank 0
#define REG_WHO_AM_I          0x00  // Bank 0
#define REG_ACCEL_XOUT_H      0x2D  // Bank 0
#define REG_GYRO_XOUT_H       0x33  // Bank 0

#define REG_GYRO_CONFIG_1     0x01  // Bank 2
#define REG_ACCEL_CONFIG      0x14  // Bank 2
#define REG_INT_PIN_CFG       0x0F  // Bank 0

typedef struct {
    float ax, ay, az; // Gia tốc (g)
    float gx, gy, gz; // Vận tốc góc (dps)
    float mx, my, mz; // Từ trường La bàn (uT) <--- ĐÃ THÊM Ở ĐÂY
} ICM20948_Data_t;

uint8_t ICM_Init(I2C_HandleTypeDef *hi2c);
void ICM_Calibrate(I2C_HandleTypeDef *hi2c);
void ICM_ReadAccelGyro(I2C_HandleTypeDef *hi2c, ICM20948_Data_t *data);
void ICM_ReadMag(I2C_HandleTypeDef *hi2c, ICM20948_Data_t *data);

#endif
