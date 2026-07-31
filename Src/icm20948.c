#include "icm20948.h"
#include <math.h>
// Hệ số chia (Scale factor)
#define ACCEL_SCALE 16384.0f
#define GYRO_SCALE  131.0f
#define MAG_ADDR    (0x0C << 1) // Địa chỉ La bàn AK09916
#define MAG_SCALE   0.15f      // 1 LSB = 0.15 uT

// --- THÔNG SỐ BỘ LỌC LPF ---
#define LPF_ALPHA_GYRO  0.15f  // Trọng số lọc Gyro
#define LPF_ALPHA_ACCEL 0.20f  // Trọng số lọc Accel

// Các biến lưu Offset chống trôi Gyro
static float gx_offset = 0.0f, gy_offset = 0.0f, gz_offset = 0.0f;

// Các biến trạng thái của Bộ lọc
static float filt_ax = 0.0f, filt_ay = 0.0f, filt_az = 1.0f;
static float filt_gx = 0.0f, filt_gy = 0.0f, filt_gz = 0.0f;

// ------------------------------------------------------------------
// CÁC HÀM CƠ BẢN
// ------------------------------------------------------------------
static void ICM_SelectBank(I2C_HandleTypeDef *hi2c, uint8_t bank) {
    uint8_t bank_reg = bank << 4;
    HAL_I2C_Mem_Write(hi2c, ICM20948_ADDR, REG_BANK_SEL, 1, &bank_reg, 1, 100);
}

static void ICM_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t bank, uint8_t reg, uint8_t val) {
    ICM_SelectBank(hi2c, bank);
    HAL_I2C_Mem_Write(hi2c, ICM20948_ADDR, reg, 1, &val, 1, 100);
}

uint8_t ICM_Init(I2C_HandleTypeDef *hi2c) {
    uint8_t whoami = 0;
    ICM_SelectBank(hi2c, 0);
    HAL_I2C_Mem_Read(hi2c, ICM20948_ADDR, REG_WHO_AM_I, 1, &whoami, 1, 100);
    if (whoami != 0xEA) return 0;

    ICM_WriteReg(hi2c, 0, REG_PWR_MGMT_1, 0x80);
    HAL_Delay(50);
    ICM_WriteReg(hi2c, 0, REG_PWR_MGMT_1, 0x01);
    HAL_Delay(50);
    ICM_WriteReg(hi2c, 2, REG_GYRO_CONFIG_1, 0x01);
    ICM_WriteReg(hi2c, 2, REG_ACCEL_CONFIG, 0x01);
    ICM_WriteReg(hi2c, 0, REG_INT_PIN_CFG, 0x02); // Bật Bypass Mode cho La bàn

    return 1;
}

// ------------------------------------------------------------------
// HÀM HIỆU CHUẨN GYRO (GỌI 1 LẦN TRONG MAIN)
// ------------------------------------------------------------------
void ICM_Calibrate(I2C_HandleTypeDef *hi2c) {
    int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
    uint8_t buf[6]; // Chỉ cần 6 byte là đủ
    int16_t raw_gx, raw_gy, raw_gz;

    // Reset offset cũ tránh cộng dồn sai
    gx_offset = 0.0f; gy_offset = 0.0f; gz_offset = 0.0f;

    // Đọc 500 mẫu để lấy trung bình cộng làm Offset
    for(int i = 0; i < 500; i++) {
        ICM_SelectBank(hi2c, 0);
        HAL_I2C_Mem_Read(hi2c, ICM20948_ADDR, REG_GYRO_XOUT_H, 1, buf, 6, 100);

        // Lấy đúng vị trí 0 đến 5 và ép kiểu (int16_t)
        raw_gx = (int16_t)((buf[0] << 8) | buf[1]);
        raw_gy = (int16_t)((buf[2] << 8) | buf[3]);
        raw_gz = (int16_t)((buf[4] << 8) | buf[5]);

        sum_gx += raw_gx;
        sum_gy += raw_gy;
        sum_gz += raw_gz;

        HAL_Delay(2); // Dừng để có mẫu mới
    }

    // Chốt sổ Offset
    gx_offset = ((float)sum_gx / 500.0f) / GYRO_SCALE;
    gy_offset = ((float)sum_gy / 500.0f) / GYRO_SCALE;
    gz_offset = ((float)sum_gz / 500.0f) / GYRO_SCALE;
}

// ------------------------------------------------------------------
// HÀM ĐỌC ACCEL & GYRO (CÓ TRỪ OFFSET VÀ LỌC NHIỄU)
// ------------------------------------------------------------------
void ICM_ReadAccelGyro(I2C_HandleTypeDef *hi2c, ICM20948_Data_t *data) {
    uint8_t buf[12]; // Chỉ cần đọc 12 bytes (6 bytes Accel + 6 bytes Gyro)
    int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;

    ICM_SelectBank(hi2c, 0);
    // Đọc 12 bytes bắt đầu từ ACCEL_XOUT_H (0x2D)
    HAL_I2C_Mem_Read(hi2c, ICM20948_ADDR, REG_ACCEL_XOUT_H, 1, buf, 12, 10);

    raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
    raw_ay = (int16_t)((buf[2] << 8) | buf[3]);
    raw_az = (int16_t)((buf[4] << 8) | buf[5]);

        // TRÊN ICM-20948, GYRO NẰM NGAY SAU ACCEL
    raw_gx = (int16_t)((buf[6] << 8) | buf[7]);
    raw_gy = (int16_t)((buf[8] << 8) | buf[9]);
    raw_gz = (int16_t)((buf[10] << 8) | buf[11]);
    // Chuyển đổi thô
    float act_ax = (float)raw_ax / ACCEL_SCALE;
    float act_ay = (float)raw_ay / ACCEL_SCALE;
    float act_az = (float)raw_az / ACCEL_SCALE;

    // Áp dụng TRỪ BÙ OFFSET cho Gyro
    float act_gx = ((float)raw_gx / GYRO_SCALE) - gx_offset;
    float act_gy = ((float)raw_gy / GYRO_SCALE) - gy_offset;
    float act_gz = ((float)raw_gz / GYRO_SCALE) - gz_offset;

    // --- DEAD BAND FILTER (Loại bỏ nhiễu rung lắc nhỏ) ---
    // Nếu biến thiên nhỏ hơn 1 độ/s thì coi như đang đứng im (ép về 0)
    float DEADBAND_DPS = 1.0f; 
    if (fabs(act_gx) < DEADBAND_DPS) act_gx = 0.0f;
    if (fabs(act_gy) < DEADBAND_DPS) act_gy = 0.0f;
    if (fabs(act_gz) < DEADBAND_DPS) act_gz = 0.0f;

    // Áp dụng Bộ lọc thông thấp (LPF - EMA)
    filt_ax = (LPF_ALPHA_ACCEL * act_ax) + ((1.0f - LPF_ALPHA_ACCEL) * filt_ax);
    filt_ay = (LPF_ALPHA_ACCEL * act_ay) + ((1.0f - LPF_ALPHA_ACCEL) * filt_ay);
    filt_az = (LPF_ALPHA_ACCEL * act_az) + ((1.0f - LPF_ALPHA_ACCEL) * filt_az);

    filt_gx = (LPF_ALPHA_GYRO * act_gx) + ((1.0f - LPF_ALPHA_GYRO) * filt_gx);
    filt_gy = (LPF_ALPHA_GYRO * act_gy) + ((1.0f - LPF_ALPHA_GYRO) * filt_gy);
    filt_gz = (LPF_ALPHA_GYRO * act_gz) + ((1.0f - LPF_ALPHA_GYRO) * filt_gz);

    // Xuất dữ liệu đã sạch nhiễu
    data->ax = filt_ax; data->ay = filt_ay; data->az = filt_az;
    data->gx = filt_gx; data->gy = filt_gy; data->gz = filt_gz;
}
// ------------------------------------------------------------------
// HÀM ĐỌC LA BÀN (THIẾT KẾ NON-BLOCKING ĐỂ KHÔNG TREO PID)
// ------------------------------------------------------------------
void ICM_ReadMag(I2C_HandleTypeDef *hi2c, ICM20948_Data_t *data) {
    uint8_t buf[8];
    uint8_t st1;

    // 1. Kiểm tra xem La bàn đo xong của lệnh đợt trước chưa?
    HAL_I2C_Mem_Read(hi2c, MAG_ADDR, 0x10, 1, &st1, 1, 10);

    if (st1 & 0x01) { // Data Ready!
        // Đọc data lập tức
        HAL_I2C_Mem_Read(hi2c, MAG_ADDR, 0x11, 1, buf, 7, 10);

        int16_t raw_mx = (buf[1] << 8) | buf[0];
        int16_t raw_my = (buf[3] << 8) | buf[2];
        int16_t raw_mz = (buf[5] << 8) | buf[4];

        data->mx = (float)raw_mx * MAG_SCALE;
        data->my = (float)raw_my * MAG_SCALE;
        data->mz = (float)raw_mz * MAG_SCALE;
    }

    // 2. Ra lệnh cho La bàn đo một nhịp MỚI (Single Measurement)
    // Để vòng lặp 10ms tiếp theo nó sẽ đo xong và ta thu hoạch
    uint8_t ctrl = 0x01;
    HAL_I2C_Mem_Write(hi2c, MAG_ADDR, 0x31, 1, &ctrl, 1, 10);

    // ĐÃ XÓA HAL_DELAY(10) TẠI ĐÂY!
}
