/*
LIS2MDL.c
phronomorphz
*/

#include "LIS2MDL.h"
extern SPI_HandleTypeDef hspi3;

// SPI Read/Write functions
uint8_t LIS_ReadReg(uint8_t reg){
    uint8_t tx = reg | 0x80;  // Set MSB=1 for read
    uint8_t rx = 0;

    LIS_CS_LOW();
    HAL_SPI_Transmit(&hspi3, &tx, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi3, &rx, 1, HAL_MAX_DELAY);
    LIS_CS_HIGH();
    return rx;
}

void LIS_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len){
    uint8_t tx = reg | 0x80; // read mode
    LIS_CS_LOW();
    HAL_SPI_Transmit(&hspi3, &tx, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi3, data, len, HAL_MAX_DELAY);
    LIS_CS_HIGH();
}

void LIS_WriteReg(uint8_t reg, uint8_t value){
    uint8_t tx[2];
    tx[0] = reg & 0x7F; // Write mode
    tx[1] = value;

    LIS_CS_LOW(); 
    HAL_SPI_Transmit(&hspi3, tx, 2, HAL_MAX_DELAY);
    LIS_CS_HIGH();
}

// Initialization
uint8_t LIS2MDL_Init(void){
    // write register config
    static uint8_t test = 0;
    if(test == 0){
        uint8_t data = 0x34;
        LIS_WriteReg(LIS2MDL_CFG_REG_C, data);
        //Set opeating mode
        /* Match ee-sensors: preserve CFG_REG_A settings, enable continuous mode. */
        uint8_t readback = LIS_ReadReg(LIS2MDL_CFG_REG_A);
        readback = readback & 0xfc;
        LIS_WriteReg(LIS2MDL_CFG_REG_A, readback);
        test = 1;
        printf("Wrote 0x%02X to LIS2MDL_CFG_REG_C\r\n", data);
    }

    printf("Initializing LIS2MDL...\r\n");
    uint8_t whoami2 = LIS_ReadReg(LIS2MDL_WHO_AM_I);
    printf("LIS2MDL WHO_AM_I: 0x%02X\r\n", whoami2);

    if(whoami2 != LIS2MDL_WHO_AM_I_VALUE){
        printf("LIS2MDL not detected!\r\n");
        return 0;
    }
    printf("LIS2MDL initialized successfully.\r\n");
    return 1;
}

// Read magnetometer raw data (counts).
// mag must point to an array of 3 int16_t values.
// This reads OUTX_L..OUTZ_H (6 bytes) and returns raw little-endian values.
void LIS_ReadMag(int16_t *mag){
    uint8_t raw[6] = {0};

    // Read 6 bytes starting at OUTX_L (registers are little-endian: L then H)
    LIS_ReadRegs(LIS2MDL_OUTX_L_REG, raw, 6);

    // Combine into signed 16-bit values
    mag[0] = (int16_t)((raw[1] << 8) | raw[0]); // X
    mag[1] = (int16_t)((raw[3] << 8) | raw[2]); // Y
    mag[2] = (int16_t)((raw[5] << 8) | raw[4]); // Z
    // printf("LIS2MDL Raw Mag: X=%d Y=%d Z=%d\r\n", mag[0], mag[1], mag[2]);
}

// Read magnetometer and convert to float (microtesla)
void LIS_ReadMag_f(float *mag_uT, float sensitivity_uT_per_lsb)
{
    int16_t raw[3] = {0};
    // Reuse existing raw reader
    LIS_ReadMag(raw);

    // Convert raw counts -> microtesla (µT)
    mag_uT[0] = (float)raw[0] * sensitivity_uT_per_lsb;
    mag_uT[1] = (float)raw[1] * sensitivity_uT_per_lsb;
    mag_uT[2] = (float)raw[2] * sensitivity_uT_per_lsb;
}