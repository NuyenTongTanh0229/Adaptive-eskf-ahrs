#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "bmi270.h"
#include "stm32h7xx_hal.h"

/* ── Hardware config ─────────────────────────────────────────── */
#define BMI270_SPI               SPI1
#define BMI270_SPI_HANDLE        hspi1        /* extern declared below   */
#define BMI270_CS_PORT           GPIOA
#define BMI270_CS_PIN            GPIO_PIN_4
#define BMI270_SPI_TIMEOUT_MS    10u

/* ── Accel / Gyro range & ODR (edit to taste) ────────────────── */
/* BMI270 has no exact 1 kHz ODR step; 1600 Hz is the nearest one above
 * the ~1 kHz main-loop read rate, so every read gets a fresh sample. */
#define BMI270_ACCEL_RANGE       BMI2_ACC_RANGE_8G
#define BMI270_ACCEL_ODR         BMI2_ACC_ODR_1600HZ
#define BMI270_GYRO_RANGE        BMI2_GYR_RANGE_2000
#define BMI270_GYRO_ODR          BMI2_GYR_ODR_1600HZ

/* Fixed ranges used by the firmware EKF and the existing USB/ROS frame. */
#define BMI270_ACCEL_G_PER_LSB (8.0f / 32768.0f)
#define BMI270_GYRO_DPS_PER_LSB (2000.0f / 32768.0f)

/* ── Global range state (for dynamic configuration) ──────────── */
extern uint8_t BMI270_CurrentAccelRange;
extern uint8_t BMI270_CurrentGyroRange;

/* ── Public types ─────────────────────────────────────────────── */
typedef struct {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
} BMI270_Data_t;

/* ── Public API ───────────────────────────────────────────────── */
/**
 * @brief  Initialise the BMI270.  Call once after HAL_Init() / MX_SPI1_Init().
 * @return BMI2_OK (0) on success, negative error code otherwise.
 */
int8_t BMI270_Init(void);

/**
 * @brief  Read latest accel + gyro data.
 * @param  out  Pointer to result structure (physical units).
 * @return BMI2_OK on success.
 */
int8_t BMI270_ReadData(BMI270_Data_t *out);

/**
 * @brief  Read latest accel + gyro data as raw LSB counts (drop-in
 *         replacement for the previous LSM6_ReadAccelGyro() call).
 * @param  accel  Pointer to array of 3 int16_t (X, Y, Z), in LSB.
 * @param  gyro   Pointer to array of 3 int16_t (X, Y, Z), in LSB.
 * @return BMI2_OK on success.
 */
int8_t BMI270_ReadAccelGyro(int16_t *accel, int16_t *gyro);

/**
 * @brief  Change the accelerometer measurement range.
 * @param  range  One of: BMI2_ACC_RANGE_2G, BMI2_ACC_RANGE_4G, 
 *                        BMI2_ACC_RANGE_8G, BMI2_ACC_RANGE_16G
 * @return BMI2_OK on success, negative error code otherwise.
 */
int8_t BMI270_SetAccelRange(uint8_t range);

/**
 * @brief  Change the gyroscope measurement range.
 * @param  range  One of: BMI2_GYR_RANGE_125, BMI2_GYR_RANGE_250,
 *                        BMI2_GYR_RANGE_500, BMI2_GYR_RANGE_1000, BMI2_GYR_RANGE_2000
 * @return BMI2_OK on success, negative error code otherwise.
 */
int8_t BMI270_SetGyroRange(uint8_t range);

/* Bosch SensorAPI callback signatures — implemented in bmi270_port.c */
BMI2_INTF_RETURN_TYPE bmi270_spi_read(uint8_t reg_addr,
                                       uint8_t *reg_data,
                                       uint32_t length,
                                       void    *intf_ptr);

BMI2_INTF_RETURN_TYPE bmi270_spi_write(uint8_t        reg_addr,
                                        const uint8_t *reg_data,
                                        uint32_t       length,
                                        void          *intf_ptr);

void bmi270_delay_us(uint32_t period, void *intf_ptr);

/* Provided by CubeMX-generated main.c / spi.c */
extern SPI_HandleTypeDef hspi1;

#ifdef __cplusplus
}
#endif