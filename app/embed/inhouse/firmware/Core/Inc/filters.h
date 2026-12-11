#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include "utils_math.h"
#include "adaptive_noise.h"

#define MATH_PI 3.141592653589793
#define EPSILON 1e-12
#define N 6
#ifndef LIB_H
#define LIB_H

typedef struct{
    // dimention
    int dim_state;
    int dim_obs_acc;
    int dim_obs_mag;
    // state
    float x[6];
    float u[3];
    float F[36];
    float P[36];
    float Q[36];
    float bias[3];
    float q[4];
    float C[9];
    float CT[9];
    // obs
    float R_acc[9];
    float R_mag[9];
    float R_fus[36];
    float a_ref[3];
    float m_ref[3];
    bool attitude_initialized;
    bool mag_sample_fresh; /* caller sets false when reusing a magnetic sample */
    bool gyro_bias_initialized;
    float bias_startup_time, bias_mag_age;
    float bias_startup_sum[3], bias_startup_gyro[3];
    float bias_startup_acc[3], bias_startup_mag[3], bias_startup_mag_norm;
    AdaptiveNoise noise; /* learned variances, rest and magnetic disturbance state */
} Filter;


void init_params(Filter* filter);
/* Complete IMU step: initialize bias, estimate movement, predict and fuse.
 * Correlated compensated gravity is excluded from attitude observation rows.
 * Supply unnormalized accel in g, gyro in rad/s and body-frame magnetometer.
 * Q/R are updated automatically from filter->noise. Returns false for invalid input.
 */
bool filter_step(Filter *filter, const float accel[3], const float gyro[3],
                 const float mag[3], float dt);
void update_filter_noise(Filter *filter, const float accel[3], const float gyro[3],
                         const float mag[3], float dt);
void skew_symmetric(float x,float y,float z,float *w_out);
void dcm(float qw, float qx, float qy, float qz, float *C_out);
void F_matrix(Filter* filter,float w_x,float w_y,float w_z,float dt);
void H_acc_matrix(Filter* filter, float *H_out);
void H_mag_matrix(Filter* filter,float *H_out) ;
void predict(Filter* filter, float dt);
void update(Filter* filter,float* H, float *z, float* R, float *y);
void observation_acc(Filter* filter,float *innov_out,float *z,float *ref) ;
                

void H_fus_matrix(Filter* filter,float *H_out) ; 
void update_fus(Filter* filter,float* H, float *z, float* R,float *y);
void observation_fus(Filter* filter,float *innov_out, float *z);
#endif
