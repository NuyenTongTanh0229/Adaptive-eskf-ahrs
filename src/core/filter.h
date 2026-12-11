#ifndef LIB_H
#define LIB_H

#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "utils_math.h"


#define MATH_PI                              3.141592653589793
#define EPSILON                              1e-12
#define N                                    6


#include "adaptive_noise.h"

/* Fixed statistical policy, numerical guards and operating limits.
 * Runtime tuning lives in config/config.conf and fusion_options_t.
 * No auxiliary motion acceleration filter is used. */
#define CHI2_90_1D                           2.705543454f
#define CHI2_99_1D                           6.634896601f
#define CHI2_99_2D                           9.210340372f
#define CHI2_99_3D                           11.34486673f
#define BIAS_RATE_LIMIT                      0.05f
#define BIAS_MAG_MAX_AGE                     0.1f
#define MAG_MAX_AGE                          0.1f
#define MAX_SAMPLE_DT                        0.1f
#define HEADING_HORIZONTAL_MIN_SQ            0.01f
#define HEADING_VARIANCE_FLOOR               1e-6f
#define HEADING_INNOVATION_MAX_R_SCALE        100.0f


/* Fixed upper bounds for learned sensor variances; not signal amplitudes. */
#define GYRO_CEILING                         1.0f
#define ACCEL_CEILING                        1.0f
#define MAG_CEILING                          1.0f

typedef struct {
    int dim_state, dim_obs_acc, dim_obs_mag;

    /* Six-state right-error ESKF: attitude error followed by gyro bias. */
    float x[6], u[3];
    float F[36], P[36], Q[36];
    float bias[3], q[4];
    float C[9], CT[9];
    float R_acc[9], R_mag[9], R_fus[36];
    float a_ref[3], m_ref[3];
    bool Mag; /* Whether the last step used an accepted fresh heading. */

    float gravity_gyro_q[4]; /* Gyro-only frame, independent of corrections. */
    NoiseLowPass gravity_observation_filter;

    /* Startup bias qualification is distinct from ongoing rest detection. */
    bool gyro_bias_initialized;
    float bias_startup_time, bias_mag_age;
    float bias_startup_sum[3], bias_startup_gyro[3];
    float bias_startup_acc[3], bias_startup_mag[3], bias_startup_mag_norm;
    float bias_startup_acc_norm;
    float bias_startup_gyro_var[3], bias_startup_acc_var[3], bias_startup_mag_var[3];
    fusion_options_t options;
    AdaptiveNoise noise;
    bool attitude_initialized;
    bool mag_sample_fresh; /* Caller sets false for a held magnetic sample. */
} Filter;

void init_params(Filter* filter);
int filter_init(Filter *filter, const fusion_options_t *options);
/* Single step for both 6DoF and 9DoF. options.dof=6 ignores mag entirely
 * (NULL is allowed); in 9DoF pass a zero vector when mag is absent.
 * Invalid active inputs (including overflowing vector norms) are rejected
 * before changing filter state. Set mag_sample_fresh=false for a held sample.
 * Mag reports whether this step actually used an accepted magnetic heading. */
bool filter_step(Filter *filter, const float accel[3], const float gyro[3], const float mag[3], float dt);
void skew_symmetric(float x,float y,float z,float *w_out);
void dcm(float qw, float qx, float qy, float qz, float *C_out);
void F_matrix(Filter* filter,float w_x,float w_y,float w_z,float dt);
void predict(Filter* filter, float dt);
void H_matrix(Filter *filter, float *H_out);
void observation(Filter *filter, float *innov_out, float *z);
void update(Filter* filter,float* H, float *z, float* R, float *y);

#endif


