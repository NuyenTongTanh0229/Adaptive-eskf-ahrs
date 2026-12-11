#ifndef ADAPTIVE_NOISE_H
#define ADAPTIVE_NOISE_H

#include <stdbool.h>
#include "fusion_options.h"

typedef struct {
    double x1[3], x2[3], y1[3], y2[3], sum[3];
    float elapsed;
} NoiseLowPass;
void noise_lowpass_update(NoiseLowPass *s, const float x[3], float tau, float dt, float y[3]);

typedef struct {
    AdaptiveNoiseParams params;
    NoiseLowPass rest_gyro_filter, rest_accel_filter, mag_shape_filter, rest_mag_filter;
    float gyro_lp[3], accel_lp[3], gyro_bias[3];
    /* Raw samples collected only after rest qualification, never LPF tails. */
    double rest_gyro_sum[3];
    float rest_bias[3], rest_bias_time;
    bool rest_bias_valid;
    double variance_sum[3][3];
    float variance_time[3];
    bool variance_learned[3];
    bool mag_sample_fresh;
    float mag_elapsed;
    float rest_mag_anchor[3];
    bool rest_mag_anchor_valid;
    float gyro_variance[3], accel_variance[3], mag_variance[3];
    float rest_time, clean_time, reject_time, candidate_time;
    float mag_ref_norm, mag_ref_dip, candidate_norm, candidate_dip;
    float mag_gyro_weight; /* 1 when rotating fast enough to learn a new reference */
    float mag_innovation_weight; /* scalar heading NIS confidence */
    float mag_norm, mag_dip;
    float bias_process_variance, bias_rest_variance;
    float accel_r[3], mag_r[3], mag_weight;
    bool rest_detected, mag_disturbed, mag_reference_valid;
} AdaptiveNoise;

void adaptive_noise_init(AdaptiveNoise *noise);
void adaptive_noise_init_config(AdaptiveNoise *noise, const AdaptiveNoiseParams *params);
/* VQF Algorithms 2/3 + rest-only sensor variance learning (EKF extension).
 * gyro: rad/s, accel/linear: g, gravity: unit body gravity vector.
 * Set gravity_valid only after stationary gravity initialization succeeds.
 */
void adaptive_noise_update(AdaptiveNoise *noise, const float gyro[3],
    const float accel[3], const float mag[3], const float gravity[3],
    bool gravity_valid, const float linear[3], float dt);

#endif
