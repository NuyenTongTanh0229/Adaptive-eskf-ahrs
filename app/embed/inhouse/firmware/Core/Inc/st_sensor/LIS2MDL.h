/*
LIS2MDL.h
phronomorphz
*/

#ifndef LIS2MDL_H
#define LIS2MDL_H


#include "main.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>

// Define SPI CS pin and port

#define LIS_CS_PORT GPIOA
#define LIS_CS_PIN  GPIO_PIN_15

// Register map
#define LIS2MDL_OFFSET_X_REG_L          0x45U
#define LIS2MDL_OFFSET_X_REG_H          0x46U
#define LIS2MDL_OFFSET_Y_REG_L          0x47U
#define LIS2MDL_OFFSET_Y_REG_H          0x48U
#define LIS2MDL_OFFSET_Z_REG_L          0x49U
#define LIS2MDL_OFFSET_Z_REG_H          0x4AU
#define LIS2MDL_WHO_AM_I                0x4FU
#define LIS2MDL_CFG_REG_A               0x60U
#define LIS2MDL_CFG_REG_B               0x61U
#define LIS2MDL_CFG_REG_C               0x62U
#define LIS2MDL_INT_CRTL_REG            0x63U
#define LIS2MDL_INT_SOURCE_REG          0x64U
#define LIS2MDL_INT_THS_L_REG           0x65U
#define LIS2MDL_INT_THS_H_REG           0x66U
#define LIS2MDL_STATUS_REG              0x67U
#define LIS2MDL_OUTX_L_REG              0x68U
#define LIS2MDL_OUTX_H_REG              0x69U
#define LIS2MDL_OUTY_L_REG              0x6AU
#define LIS2MDL_OUTY_H_REG              0x6BU
#define LIS2MDL_OUTZ_L_REG              0x6CU
#define LIS2MDL_OUTZ_H_REG              0x6DU
#define LIS2MDL_TEMP_OUT_L_REG          0x6EU
#define LIS2MDL_TEMP_OUT_H_REG          0x6FU

#define LIS2MDL_WHO_AM_I_VALUE          0x40U

#define LIS2MDL_SENSITIVITY_4GAUSS      0.15f  // µT/LSB or 1.5mgauss/LSB
// Helper macros
#define LIS_CS_LOW()  HAL_GPIO_WritePin(LIS_CS_PORT, LIS_CS_PIN, GPIO_PIN_RESET)
#define LIS_CS_HIGH() HAL_GPIO_WritePin(LIS_CS_PORT, LIS_CS_PIN, GPIO_PIN_SET)

// SPI Read/Write functions
uint8_t LIS_ReadReg(uint8_t reg);
void LIS_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len);

void LIS_WriteReg(uint8_t reg, uint8_t value);
// Initialization
uint8_t LIS2MDL_Init(void);

// Read magnetometer data
void LIS_ReadMag(int16_t *mag);

//Read magnetometer data in float (µT)
void LIS_ReadMag_f(float *mag_uT, float sensitivity_uT_per_lsb);
#endif
