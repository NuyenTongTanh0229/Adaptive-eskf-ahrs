/*
LSM6DSO16IS.c
phronomorphz
*/
#include "LSM6DSO16IS.h"

extern SPI_HandleTypeDef hspi2;
extern SPI_HandleTypeDef hspi3;

// SPI Read/Write functions
uint8_t LSM6_ReadReg(uint8_t reg){
    uint8_t tx[2];
    uint8_t rx[2];
    tx[0] = reg | 0x80; // Set MSB=1 for read
    tx[1] = 0x00;

    LSM6_CS_LOW();
    HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2, HAL_MAX_DELAY);
    LSM6_CS_HIGH();

    // LSM6_CS_LOW();
    // HAL_SPI_Transmit(&hspi2, &tx[0], 1, 300);
    // HAL_SPI_TransmitReceive(&hspi2, &tx[1], rx, 2, 300);
    // LSM6_CS_HIGH();

    return rx[1];
}

uint8_t LSM6_ReadReg2(uint8_t reg){
    uint8_t tx[2];
    uint8_t rx[2];
    tx[0] = reg | 0x80; // Set MSB=1 for read
    tx[1] = 0x00;

    LIS_CS_LOW();
    HAL_SPI_TransmitReceive(&hspi3, tx, rx, 2, HAL_MAX_DELAY);
    LIS_CS_HIGH();

    // LIS_CS_LOW();
    // HAL_SPI_Transmit(&hspi3, &tx[0], 1, 300);
    // HAL_SPI_TransmitReceive(&hspi3, &tx[1], rx, 2, 300);
    // LIS_CS_HIGH();

    return rx[1];
}

void LSM6_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len){
    uint8_t tx = reg | 0x80; // read mode
    LSM6_CS_LOW();
    HAL_SPI_Transmit(&hspi2, &tx, 1, HAL_MAX_DELAY);
    // HAL_Delay(1);
    HAL_SPI_Receive(&hspi2, data, len, HAL_MAX_DELAY);
    LSM6_CS_HIGH();
}

void LSM6_WriteReg(uint8_t reg, uint8_t value){
    uint8_t tx[2];
    tx[0] = reg & 0x7F; // Write mode
    tx[1] = value;

    LSM6_CS_LOW();
    HAL_SPI_Transmit(&hspi2, tx, 2, HAL_MAX_DELAY);
    LSM6_CS_HIGH();
}

// Initialization
uint8_t LSM6_Init(void){
    printf("Initializing LSM6DSO16IS...\r\n");
    uint8_t whoami = LSM6_ReadReg(LSM6_WHO_AM_I_REG);
    printf("LSM6DSO16IS WHO_AM_I: 0x%02X\r\n", whoami);
    if (whoami != LSM6_WHO_AM_I_VALUE) {
        printf("Do not regconize device\r\n");
        return 0; // Wrong device
    }

    /* BDU keeps each low/high byte pair coherent during asynchronous reads. */
    LSM6_WriteReg(LSM6_CTRL3_C, 0x44);
    // Configure accelerometer: ±16g, 1667Hz
    LSM6_WriteReg(LSM6_CTRL1_XL, 0x84); // ODR=1667Hz, FS=±16g
    // Configure gyroscope: ±1000 dps, 1667Hz (matches conversion in main_app).
    LSM6_WriteReg(LSM6_CTRL2_G,  0x88);
    printf("LSM6DSO16IS initialized %d\r\n", 13);
    return 1;
}

// Read accelerometer and gyro data
void LSM6_ReadAccelGyro(int16_t *accel, int16_t *gyro){
    uint8_t raw[12];
    float acc_f[3], gyro_f[3];
    int32_t acc_i32[3], gyro_i32[3];
    LSM6_ReadRegs(LSM6_OUTX_L_G, raw, 12);

    // Gyro
    gyro[0] = (int16_t)(raw[1] << 8 | raw[0]);
    gyro[1] = (int16_t)(raw[3] << 8 | raw[2]);
    gyro[2] = (int16_t)(raw[5] << 8 | raw[4]);

    // Accel
    accel[0] = (int16_t)(raw[7] << 8 | raw[6]);
    accel[1] = (int16_t)(raw[9] << 8 | raw[8]);
    accel[2] = (int16_t)(raw[11] << 8 | raw[10]);

    // acc_f[0] = accel[0] * LSM6_LSB_16G / 1000.0f; // in g
    // acc_f[1] = accel[1] * LSM6_LSB_16G / 1000.0f;
    // acc_f[2] = accel[2] * LSM6_LSB_16G / 1000.0f;

    // gyro_f[0] = gyro[0] * LSM6_LSB_2000DPS / 1000.0f; // in dps
    // gyro_f[1] = gyro[1] * LSM6_LSB_2000DPS / 1000.0f;
    // gyro_f[2] = gyro[2] * LSM6_LSB_2000DPS / 1000.0f;

    // acc_i32[0] = (int32_t)(acc_f[0] * 1000); // in mg
    // acc_i32[1] = (int32_t)(acc_f[1] * 1000);
    // acc_i32[2] = (int32_t)(acc_f[2] * 1000);   

    // gyro_i32[0] = (int32_t)(gyro_f[0] * 1000); // in mdps
    // gyro_i32[1] = (int32_t)(gyro_f[1] * 1000);
    // gyro_i32[2] = (int32_t)(gyro_f[2] * 1000);


    // printf("accel value: %d, %d, %d\r\ngyro value: %d, %d, %d\r\n\r\n", accel[0], accel[1], accel[2], gyro[0], gyro[1], gyro[2]);
    // printf("accel mg: %ld, %ld, %ld\r\ngyro mdps: %ld, %ld, %ld\r\n\r\n", acc_i32[0], acc_i32[1], acc_i32[2], gyro_i32[0], gyro_i32[1], gyro_i32[2]);
}
