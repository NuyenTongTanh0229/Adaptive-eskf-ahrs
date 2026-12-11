#ifndef FILTER_INTERNAL_H
#define FILTER_INTERNAL_H

#include "adaptive_noise.h"
#include "utils_math.h"

/* Validated sensor values shared by the stages of one filter step. */
typedef struct {
    const float *accel, *gyro, *mag;
    float dt, accel_norm_sq, accel_norm, mag_norm;
    float accel_unit[3], mag_unit[3];
} ImuSample;

static inline bool imu_sample_prepare(ImuSample *out, const float accel[3],
    const float gyro[3], const float mag[3], float dt, float max_dt)
{
    if (!out || !accel || !gyro || !mag || !isfinite(dt) ||
        dt <= 0 || dt > max_dt) return false;
    float accel_sq = 0, gyro_sq = 0, mag_sq = 0;
    for (int i=0; i<3; ++i) {
        if (!isfinite(accel[i]) || !isfinite(gyro[i]) || !isfinite(mag[i]))
            return false;
        accel_sq += accel[i]*accel[i];
        gyro_sq += gyro[i]*gyro[i];
        mag_sq += mag[i]*mag[i];
    }
    float accel_norm = sqrtf(accel_sq), mag_norm = sqrtf(mag_sq);
    if (!isfinite(accel_norm) || !isfinite(gyro_sq) || !isfinite(mag_norm))
        return false;
    out->accel = accel;
    out->gyro = gyro;
    out->mag = mag;
    out->dt = dt;
    out->accel_norm_sq = accel_sq;
    out->accel_norm = accel_norm;
    out->mag_norm = mag_norm;
    for (int i=0; i<3; ++i) {
        out->accel_unit[i] = accel_norm > 0 ? accel[i]/accel_norm : 0;
        out->mag_unit[i] = mag_norm > 1e-8f ? mag[i]/mag_norm : 0;
    }
    return true;
}

/* Diagonal sensor covariance model. Double arithmetic keeps very small valid
 * configured floors from underflowing during residual normalization. */
static inline double sensor_residual_nis(const float residual[3], const float variance[3])
{
    double nis = 0;
    for (int i=0; i<3; ++i) nis += (double)residual[i]*residual[i]/variance[i];
    return nis;
}

static inline double accel_norm_variance(const float unit[3], const float variance[3])
{
    double value = 0;
    for (int i=0; i<3; ++i) value += (double)unit[i]*unit[i]*variance[i];
    return value;
}

/* Two independent unit-vector observations have two tangent degrees of freedom.
 * Use the largest axis variance as an isotropic upper covariance bound. This
 * gives a conservative small-angle gate, also for anisotropic sensor noise.
 * mag_variance is already in normalized vector units. */
static inline double direction_pair_nis(const float a[3], const float b[3], const float variance[3])
{
    double v = fmaxf(variance[0],fmaxf(variance[1],variance[2]));
    double distance = 0;
    for (int i=0; i<3; ++i) {
        double d = (double)a[i]-b[i];
        distance += d*d;
    }
    return distance/(2*v);
}

/* Pair covariance includes uncertainty of the saved anchor. Acceleration
 * variance is raw (g^2): normalization has Jacobian (I-u*u^T)/norm.
 * Its largest eigenvalue is bounded by max(axis variance)/norm^2.
 * Magnetic variance is learned in unit-vector coordinates already. */
static inline double direction_anchor_nis(const float a[3], const float b[3],
    const float variance[3], const float anchor_variance[3],
    float norm, float anchor_norm)
{
    double v=fmaxf(variance[0],fmaxf(variance[1],variance[2]));
    double anchor_v=fmaxf(anchor_variance[0],fmaxf(anchor_variance[1],anchor_variance[2]));
    double covariance=v/((double)norm*norm)+anchor_v/((double)anchor_norm*anchor_norm);
    double distance=0;
    for (int i=0;i<3;++i) {
        double d=(double)a[i]-b[i];
        distance+=d*d;
    }
    return distance/covariance;
}


/* Internal entry points consume one prepared sample without revalidating it. */
void adaptive_noise_update_sample(AdaptiveNoise *noise, const ImuSample *sample,
    const float gravity[3], bool gravity_valid, const float linear[3]);




#endif
