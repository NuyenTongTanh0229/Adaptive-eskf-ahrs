#ifndef ADAPTIVE_NOISE_H
#define ADAPTIVE_NOISE_H

#include <stdbool.h>

typedef struct {
    double x1[3], x2[3], y1[3], y2[3], sum[3];
    float elapsed;
} NoiseLowPass;

typedef struct {
    float rest_tau, rest_min_time, rest_gyro_threshold, rest_accel_threshold;
    float bias_clip, bias_forgetting_time, bias_sigma_init, bias_sigma_rest;
    /* learn_tau is the duration of a finite qualified-rest variance window. */
    float learn_tau, gyro_floor, accel_floor, mag_floor;
    float mag_current_tau, mag_ref_tau, mag_norm_threshold, mag_dip_threshold;
    float mag_clean_time, mag_new_time, mag_new_min_gyro;
    float mag_max_reject_time, mag_rejection_factor;
} AdaptiveNoiseParams;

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
    float mag_norm, mag_dip;
    float bias_process_variance, bias_rest_variance;
    float accel_r[3], mag_r[3], mag_weight;
    bool rest_detected, mag_disturbed, mag_reference_valid;
} AdaptiveNoise;

void adaptive_noise_init(AdaptiveNoise *noise);
/* VQF Algorithms 2/3 + rest-only sensor variance learning (EKF extension).
 * gyro: rad/s, accel/linear: g, gravity: unit body gravity vector.
 * Set gravity_valid only after stationary gravity initialization succeeds.
 */
void adaptive_noise_update(AdaptiveNoise *noise, const float gyro[3],
    const float accel[3], const float mag[3], const float gravity[3],
    bool gravity_valid, const float linear[3], float dt);

#endif
