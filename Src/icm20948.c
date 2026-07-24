#include "icm20948.h"

// Hệ số chia (Scale factor) theo mặc định: Accel ±2g, Gyro ±250dps
#define ACCEL_SCALE 16384.0f
#define GYRO_SCALE  131.0f

static void ICM_SelectBank(I2C_HandleTypeDef *hi2c, uint8_t bank) {
    uint8_t bank_reg = bank << 4; // Format: bits[5:4] chọn bank 0-3
    HAL_I2C_Mem_Write(hi2c, ICM20948_ADDR, REG_BANK_SEL, 1, &bank_reg, 1, 100);
}

static void ICM_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t bank, uint8_t reg, uint8_t val) {
    ICM_SelectBank(hi2c, bank);
    HAL_I2C_Mem_Write(hi2c, ICM20948_ADDR, reg, 1, &val, 1, 100);
}

uint8_t ICM_Init(I2C_HandleTypeDef *hi2c) {
    uint8_t whoami = 0;

    // Check kết nối
    ICM_SelectBank(hi2c, 0);
    HAL_I2C_Mem_Read(hi2c, ICM20948_ADDR, REG_WHO_AM_I, 1, &whoami, 1, 100);
    if (whoami != 0xEA) return 0; // Thất bại (Mã 0xEA là định danh của ICM-20948 theo datasheet)

    // 1. Reset device (PWR_MGMT_1, bit 7)
    ICM_WriteReg(hi2c, 0, REG_PWR_MGMT_1, 0x80);
    HAL_Delay(50);

    // 2. Chọn clock tự động (PLL) và thoát chế độ Sleep (PWR_MGMT_1 = 0x01)
    ICM_WriteReg(hi2c, 0, REG_PWR_MGMT_1, 0x01);
    HAL_Delay(50);

    // 3. Cấu hình Gyro (±250 dps) và Bật DLPF (Lọc nhiễu) - Bank 2, 0x01
    // GYRO_CONFIG_1: DLPFCFG=0, FS_SEL=00 (±250 dps), FCHOICE=1 (Bật DLPF) -> val = 0x01
    ICM_WriteReg(hi2c, 2, REG_GYRO_CONFIG_1, 0x01);

    // 4. Cấu hình Accel (±2g) - Bank 2, 0x14
    // ACCEL_CONFIG: DLPFCFG=0, FS_SEL=00 (±2g), FCHOICE=1 -> val = 0x01
    ICM_WriteReg(hi2c, 2, REG_ACCEL_CONFIG, 0x01);

    // 5. Bật Bypass mode I2C để MCU có thể đọc trực tiếp La bàn (Magnetometer AK09916) nếu cần sau này
    // INT_PIN_CFG (Bank 0, 0x0F): bit 1 BYPASS_EN = 1
    ICM_WriteReg(hi2c, 0, REG_INT_PIN_CFG, 0x02);

    return 1; // Khởi tạo thành công
}

void ICM_ReadAccelGyro(I2C_HandleTypeDef *hi2c, ICM20948_Data_t *data) {
    uint8_t buf[14];
    int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;

    // Data nằm ở Bank 0
    ICM_SelectBank(hi2c, 0);

    // Đọc liên tiếp 14 bytes bắt đầu từ ACCEL_XOUT_H (0x2D) đến GYRO_ZOUT_L (0x38)
    HAL_I2C_Mem_Read(hi2c, ICM20948_ADDR, REG_ACCEL_XOUT_H, 1, buf, 14, 100);

    // Ghép 2 byte (High << 8 | Low)
    raw_ax = (buf[0] << 8) | buf[1];
    raw_ay = (buf[2] << 8) | buf[3];
    raw_az = (buf[4] << 8) | buf[5];
    // buf[6] và buf[7] là Nhiệt độ (bỏ qua)
    raw_gx = (buf[8] << 8) | buf[9];
    raw_gy = (buf[10] << 8) | buf[11];
    raw_gz = (buf[12] << 8) | buf[13];

    // Đổi sang thông số thực
    data->ax = (float)raw_ax / ACCEL_SCALE;
    data->ay = (float)raw_ay / ACCEL_SCALE;
    data->az = (float)raw_az / ACCEL_SCALE;

    data->gx = (float)raw_gx / GYRO_SCALE;
    data->gy = (float)raw_gy / GYRO_SCALE;
    data->gz = (float)raw_gz / GYRO_SCALE;
}
