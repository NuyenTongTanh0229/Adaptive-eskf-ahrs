/*
main_app.c
phronomorphz
*/

#include "main_app.h"
#include "LIS2MDL.h"
#include "bmi270_port.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "fusion_task.h"
#include <string.h>
volatile uint32_t cnt = 0;

static bool mag_available = false;
int16_t acc[3] = {0};
int16_t gyro[3] = {0};
int16_t mag[3] = {0};

float acc_f[3] = {0}, gyro_f[3] = {0};

extern TIM_HandleTypeDef htim6;
extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart7;

uint8_t tx_data[50];

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) ++cnt;
}

imu_data imu_raw;

void app_initial(void){
  printf("Initial IMU application...\r\n");
  imu_raw.header = HEADER;
  imu_raw.accel[0] = 0;
  imu_raw.accel[1] = 0;
  imu_raw.accel[2] = 0;
  imu_raw.gyro[0] = 0;
  imu_raw.gyro[1] = 0;
  imu_raw.gyro[2] = 0;
  imu_raw.mag[0] = 0;
  imu_raw.mag[1] = 0;
  imu_raw.mag[2] = 0;
  imu_raw.q[0] = 1.0;
  imu_raw.q[1] = 0.0;
  imu_raw.q[2] = 0.0;
  imu_raw.q[3] = 0.0;
  //initial sensor
  int8_t bmi_status = BMI270_Init();
  if (bmi_status != BMI2_OK) {
    printf("BMI270 initialization failed: %d\r\n", bmi_status);
    Error_Handler();
  }
  mag_available = LIS2MDL_Init() != 0;
  if (!mag_available) printf("Magnetometer unavailable: using 6D fusion\r\n");
}

void init_timer(TIM_HandleTypeDef *htim){
  HAL_TIM_Base_Start_IT(htim);
  HAL_TIM_Base_Start(htim);
}
/* Static context avoids consuming the MCU main stack. */
_Static_assert(sizeof(imu_data) == 52, "ROS USB packet must be 52 bytes");
static fusion_task_t task;
static uint32_t last_imu_tick;

static bool read_sample(void *user, fusion_sample_t *sample)
{
    (void)user;
    uint32_t now = cnt;
    uint32_t elapsed = now - last_imu_tick;
    if (elapsed < 4) return false;
    if (BMI270_ReadAccelGyro(acc, gyro) != BMI2_OK) return false;
    last_imu_tick = now;
    sample->dt_s = elapsed * 0.00025f;
    sample->mag_fresh = mag_available &&
        (LIS_ReadReg(LIS2MDL_STATUS_REG) & 0x08U) != 0;
    if (sample->mag_fresh) LIS_ReadMag(mag);
    for (int i = 0; i < 3; ++i) {
        /* Preserve the existing board axis mapping and sensor scales. */
        sample->accel_g[i] = acc[i] * BMI270_ACCEL_G_PER_LSB;
        sample->gyro_rad_s[i] = gyro[i] * BMI270_GYRO_DPS_PER_LSB * DEG2RAD;
        sample->mag_body[i] = mag[i];
        imu_raw.accel[i] = acc[i];
        imu_raw.gyro[i] = gyro[i];
        imu_raw.mag[i] = mag[i];
    }
    return true;
}

static void publish(void *user, const fusion_result_t *result)
{
    (void)user;
    for (int i = 0; i < 4; ++i) imu_raw.q[i] = result->quaternion[i];
    /* The USB function copies into its owned buffer only when idle. */
    (void)CDC_Transmit_HS((uint8_t *)&imu_raw, sizeof(imu_raw));
}

void main_app(void)
{
    app_initial();
    fusion_options_t options;
    options_default(&options);
    if (fusion_task_init(&task, &options, read_sample, publish, NULL)) {
        Error_Handler();
        return;
    }
    init_timer(&htim1);
    last_imu_tick = cnt;
    while (1) {
        (void)fusion_task_poll(&task);
    }
}
