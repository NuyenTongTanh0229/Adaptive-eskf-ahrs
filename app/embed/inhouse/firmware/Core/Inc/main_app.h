/*
main_app.h
phronomorphz
*/

#ifndef MAIN_APP_H
#define MAIN_APP_H

#include "main.h"
#include <stdbool.h>

#define HEADER 0x5AA5
#define LSM6_LSB_2G             0.061   // mg/LSB for ±2g 
#define LSM6_LSB_4G             0.122   // mg/LSB for ±4g
#define LSM6_LSB_8G             0.244   // mg/LS   
#define LSM6_LSB_16G            0.488   // mg/LSB for ±16g

#define LSM6_LSB_125DPS         4.375    // mdps/LSB for ±125 dps
#define LSM6_LSB_250DPS         8.75    // mdps/LSB for ±250 dps
#define LSM6_LSB_500DPS         17.50   // mdps/LSB for ±500 dps
#define LSM6_LSB_1000DPS        35.0    // mdps/LSB for ±1000 dps
#define LSM6_LSB_2000DPS        70.0    // mdps/LSB for ±2000 dps

#define DEG2RAD                 3.14159265358979323846 / 180.0


#pragma pack(push,1)
typedef struct {
    int16_t header;
    int16_t accel[3];
    int16_t gyro[3];
    int16_t mag[3];
    double q[4];
}imu_data;
#pragma pack(pop)

extern imu_data imu_raw;

void app_initial(void);
void init_timer(TIM_HandleTypeDef *htim);
void main_app(void);



#endif /* MAIN_APP_H */
