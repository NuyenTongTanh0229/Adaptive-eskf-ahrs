/*
LSM6DSO16.h
phronomorphz
*/

#ifndef LSM6DSO16IS_H_
#define LSM6DSO16IS_H_

#include "main.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>

// Define SPI CS pin and port
#define LSM6_CS_PORT GPIOB
#define LSM6_CS_PIN  GPIO_PIN_12

#define LIS_CS_PORT GPIOA
#define LIS_CS_PIN  GPIO_PIN_15

// LSM6DSO16IS Register Map
#define LSM6_WHO_AM_I_REG     0x0F
#define LSM6_CTRL1_XL         0x10
#define LSM6_CTRL2_G          0x11
#define LSM6_CTRL3_C          0x12
#define LSM6_OUTX_L_G         0x22
#define LSM6_OUTX_L_A         0x28
#define LSM6_WHO_AM_I_VALUE   0x22

#define LSM6_LSB_2G             0.061   // mg/LSB for ±2g 
#define LSM6_LSB_4G             0.122   // mg/LSB for ±4g
#define LSM6_LSB_8G             0.244   // mg/LS   
#define LSM6_LSB_16G            0.488   // mg/LSB for ±16g

#define LSM6_LSB_125DPS         4.375    // mdps/LSB for ±125 dps
#define LSM6_LSB_250DPS         8.75    // mdps/LSB for ±250 dps
#define LSM6_LSB_500DPS         17.50   // mdps/LSB for ±500 dps
#define LSM6_LSB_1000DPS        35.0    // mdps/LSB for ±1000 dps
#define LSM6_LSB_2000DPS        70.0    // mdps/LSB for ±2000 dps

// Helper macros
#define LSM6_CS_LOW()  HAL_GPIO_WritePin(LSM6_CS_PORT, LSM6_CS_PIN, GPIO_PIN_RESET)
#define LSM6_CS_HIGH() HAL_GPIO_WritePin(LSM6_CS_PORT, LSM6_CS_PIN, GPIO_PIN_SET)

#define LIS_CS_LOW()  HAL_GPIO_WritePin(LIS_CS_PORT, LIS_CS_PIN, GPIO_PIN_RESET)
#define LIS_CS_HIGH() HAL_GPIO_WritePin(LIS_CS_PORT, LIS_CS_PIN, GPIO_PIN_SET)

// SPI Read/Write functions
uint8_t LSM6_ReadReg(uint8_t reg);
void LSM6_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len);

void LSM6_WriteReg(uint8_t reg, uint8_t value);
// Initialization
uint8_t LSM6_Init(void);

// Read accelerometer and gyro data
void LSM6_ReadAccelGyro(int16_t *accel, int16_t *gyro);



#endif /* LSM6DSO16IS_H_ */
