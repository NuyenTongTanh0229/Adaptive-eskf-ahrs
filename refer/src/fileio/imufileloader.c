#include "loader.h"
#include "geometry.h"
#include "utils_math.h"


void process_imu_data(
    double *imu_data,      // array [1..9]
    double *IMU_ORI,       // roll_I2R, pitch_I2R, yaw_I2R
    double *attitude,      // quaternion [4]
    double gravity,
    double *acc_out,             // output vec3
    double *gyro_out             // output vec3
)
{
    // ================================
    // 1. Extract yaw_estimated
    // ================================
    double euler_att[3];
    get_euler_angles(attitude, euler_att);
    double yaw_estimated = euler_att[2];

    // ================================
    // 2. Extract IMU raw measurements
    // ================================
    double ax = imu_data[1];
    double ay = imu_data[2];
    double az = imu_data[3];
    double wx = imu_data[4];
    double wy = imu_data[5];
    double wz = imu_data[6];
    double roll  = imu_data[7];
    double pitch = imu_data[8];

    double acc_m[3]  = {ax, ay, az};
    double gyro_m[3] = {wx, wy, wz};

    // ================================
    // 3. Compute IMU→Robot rotation
    // ================================
    double roll_I2R  = IMU_ORI[0];
    double pitch_I2R = IMU_ORI[1];
    double yaw_I2R   = IMU_ORI[2];

    double R_I2R[9];
    get_rotation_euler_matrix(roll_I2R, pitch_I2R, yaw_I2R, R_I2R);

    // ================================
    // 4. Compute World→IMU rotation
    // ================================
    double R_W2I_raw[9];
    get_rotation_euler_matrix(roll, pitch, yaw_estimated + yaw_I2R, R_W2I_raw);

    // Transpose: because Python uses .T
    double R_W2I[9];
    matrix_transpose(R_W2I_raw, R_W2I, 3, 3);

    // ================================
    // 5. Compute gravity term: R_W2I * [0,0,-g]
    // ================================
    double gvec[3] = {0.0, 0.0, -gravity};
    double g_body[3];
    
    matrix_multiply(R_W2I, gvec, g_body, 3,3,1);

    // ================================
    // 6. acc_m + g_body
    // ================================
    double acc_sum[3];
    matrix_add(acc_m, g_body, acc_sum, 3,1);

    // ================================
    // 7. acc = R_I2R * (acc_m + g_term)
    // ================================
    matrix_multiply(R_I2R, acc_sum, acc_out, 3,3,1);

    // ================================
    // 8. gyro = R_I2R * gyro_m
    // ================================
    matrix_multiply(R_I2R, gyro_m, gyro_out, 3,3,1);
}