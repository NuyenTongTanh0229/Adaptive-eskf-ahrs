/*
define.h
phronomorphz
*/

#ifndef DEFINES_H
#define DEFINES_H

// Define any necessary constants or macros here
#define IMU_FILTER_COMPLEMENTARY    0
#define IMU_FILTER_MAHONY           1
#define IMU_FILTER_MADGWICK         2
#define IMU_FILTER_EKF              3
#define IMU_FILTER_EKF_TUNED        4
#define IMU_FILTER_NONE             10

#define QUAT_FILTER_MA              0
#define QUAT_FILTER_EMA             1

#endif // DEFINES_H