#include "adaptive_noise.h"
#include <math.h>
#include <string.h>

#define RAD_PER_DEG 0.017453292519943295f
#define GRAVITY_MPS2 9.81f

static float dot3(const float a[3], const float b[3])
{
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}

static float limit(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

/* Second-order Butterworth, fc=sqrt(2)/(2*pi*tau), paper Eq. (8).
 * Average startup measurements for tau seconds, then initialize at steady state.
 * Double histories avoid cancellation at high sample rates and long tau.
 */
static void lowpass(NoiseLowPass *s, const float x[3], float tau, float dt, float y[3])
{
    if (s->elapsed < tau) {
        s->elapsed += dt;
        for (int i=0; i<3; ++i) {
            s->sum[i] += x[i]*dt;
            y[i] = (float)(s->sum[i]/s->elapsed);
            s->x1[i] = s->x2[i] = s->y1[i] = s->y2[i] = y[i];
        }
        return;
    }
    double c = tan(0.7071067811865475*(double)dt/tau);
    double d = 1.0+sqrt(2.0)*c+c*c;
    double b = c*c/d, a1 = 2.0*(c*c-1.0)/d;
    double a2 = (1.0-sqrt(2.0)*c+c*c)/d;
    for (int i=0; i<3; ++i) {
        double out = b*(x[i]+2.0*s->x1[i]+s->x2[i])-a1*s->y1[i]-a2*s->y2[i];
        s->x2[i] = s->x1[i]; s->x1[i] = x[i];
        s->y2[i] = s->y1[i]; s->y1[i] = out;
        y[i] = (float)out;
    }
}

void adaptive_noise_init(AdaptiveNoise *s)
{
    memset(s, 0, sizeof(*s));
    s->params = (AdaptiveNoiseParams){
        .rest_tau=0.5f, .rest_min_time=1.5f,
        .rest_gyro_threshold=2.0f*RAD_PER_DEG, .rest_accel_threshold=0.5f/GRAVITY_MPS2,
        .bias_clip=5.0f*RAD_PER_DEG, .bias_forgetting_time=100.0f,
        .bias_sigma_init=0.5f*RAD_PER_DEG, .bias_sigma_rest=0.03f*RAD_PER_DEG,
        .learn_tau=5.0f, .gyro_floor=1e-8f, .accel_floor=1e-6f, .mag_floor=1e-6f,
        .mag_current_tau=0.05f, .mag_ref_tau=20.0f,
        .mag_norm_threshold=0.1f, .mag_dip_threshold=10.0f*RAD_PER_DEG,
        .mag_clean_time=0.5f, .mag_new_time=20.0f, .mag_new_min_gyro=20.0f*RAD_PER_DEG,
        .mag_max_reject_time=60.0f, .mag_rejection_factor=2.0f
    };
    for (int i=0; i<3; ++i) {
        s->gyro_variance[i] = 0.000025f;
        s->accel_variance[i] = 0.05f;
        s->mag_variance[i] = 0.05f;
    }
    s->mag_disturbed = true;
    s->mag_sample_fresh = true;
}

static bool same_field(const AdaptiveNoise *s, float n, float dip, float ref_n, float ref_dip)
{
    return ref_n > 1e-8f && fabsf(n-ref_n) < s->params.mag_norm_threshold*ref_n &&
        fabsf(dip-ref_dip) < s->params.mag_dip_threshold;
}

/* Update variance at each completed qualified-rest window. */
static void learn_window(AdaptiveNoise *s, int sensor, const float residual[3],
                         float dt, float variance[3], float floor, float ceiling)
{
    s->variance_time[sensor] += dt;
    for (int i=0; i<3; ++i) s->variance_sum[sensor][i] += residual[i]*residual[i]*dt;
    if (s->variance_time[sensor] < s->params.learn_tau) return;
    float candidate[3];
    for (int i=0; i<3; ++i) {
        candidate[i]=limit(s->variance_sum[sensor][i]/s->variance_time[sensor],floor,ceiling);
        variance[i]=candidate[i];
    }
    s->variance_learned[sensor]=true;
    s->variance_time[sensor]=0;
    memset(s->variance_sum[sensor],0,sizeof(s->variance_sum[sensor]));
}

void adaptive_noise_update(AdaptiveNoise *s, const float gyro[3],
    const float accel[3], const float mag[3], const float gravity[3],
    bool gravity_valid, const float linear[3], float dt)
{
    if (!isfinite(dt) || dt <= 0 || dt > 0.1f) return;
    const AdaptiveNoiseParams *p = &s->params;
    lowpass(&s->rest_gyro_filter, gyro, p->rest_tau, dt, s->gyro_lp);
    lowpass(&s->rest_accel_filter, accel, p->rest_tau, dt, s->accel_lp);
    float gd[3], ad[3];
    bool gyro_small = true;
    for (int i=0; i<3; ++i) {
        gd[i] = gyro[i]-s->gyro_lp[i];
        ad[i] = accel[i]-s->accel_lp[i];
        if (fabsf(s->gyro_lp[i]-s->gyro_bias[i]) > p->rest_gyro_threshold) gyro_small = false;
    }
    /* A constant yaw rate has small gyro residuals. Check magnetic direction
     * over the rest interval before interpreting the gyro mean as bias. */
    float mag_n = sqrtf(dot3(mag,mag));
    bool direction_stable=true;
    if (mag_n>1e-8f && s->mag_sample_fresh) {
        if (!s->rest_mag_anchor_valid) {
            for (int i=0; i<3; ++i) s->rest_mag_anchor[i]=mag[i]/mag_n;
            s->rest_mag_anchor_valid=true;
        } else {
            float deviation=0;
            for (int i=0; i<3; ++i) {
                float d=mag[i]/mag_n-s->rest_mag_anchor[i];
                deviation+=d*d;
            }
            direction_stable=deviation<0.000025f;
        }
    }
    if (direction_stable && dot3(gd,gd) < p->rest_gyro_threshold*p->rest_gyro_threshold &&
        dot3(ad,ad) < p->rest_accel_threshold*p->rest_accel_threshold && gyro_small)
        s->rest_time += dt;
    else {
        s->rest_time = 0;
        s->rest_mag_anchor_valid=false;
    }
    s->rest_detected = s->rest_time >= p->rest_min_time;

    /* VQF Eqs. (49),(51), in (rad/s)^2; recompute for actual dt. */
    float sigma = 0.1f*RAD_PER_DEG;
    s->bias_process_variance = sigma*sigma*dt/p->bias_forgetting_time;
    float sr2 = p->bias_sigma_rest*p->bias_sigma_rest;
    s->bias_rest_variance = sr2*sr2/s->bias_process_variance+sr2;
    if (s->rest_detected) {
        s->rest_bias_time += dt;
        for (int i=0; i<3; ++i) {
            s->rest_gyro_sum[i] += gyro[i]*dt;
        }
        if (s->rest_bias_time >= 2.0f) {
            for (int i=0; i<3; ++i) s->rest_bias[i]=s->rest_gyro_sum[i]/s->rest_bias_time;
            s->rest_bias_valid=true;
            s->rest_bias_time=0;
            memset(s->rest_gyro_sum,0,sizeof(s->rest_gyro_sum));
        }
        learn_window(s,0,gd,dt,s->gyro_variance,p->gyro_floor,0.01f);
        learn_window(s,1,ad,dt,s->accel_variance,p->accel_floor,1.0f);
    } else {
        s->rest_bias_time=0;
        s->rest_bias_valid=false;
        memset(s->rest_gyro_sum,0,sizeof(s->rest_gyro_sum));
        memset(s->variance_sum,0,sizeof(s->variance_sum));
        memset(s->variance_time,0,sizeof(s->variance_time));
    }

    s->mag_elapsed += dt;
    if (gravity_valid && mag_n > 1e-8f && s->mag_sample_fresh) {
        float mag_dt = fminf(s->mag_elapsed,0.1f);
        s->mag_elapsed = 0;

        float shape[3] = {mag_n, asinf(limit(dot3(mag,gravity)/mag_n,-1,1)), 0};
        float filtered[3];
        lowpass(&s->mag_shape_filter, shape, p->mag_current_tau, mag_dt, filtered);
        s->mag_norm = filtered[0]; s->mag_dip = filtered[1];
        float kref = -expm1f(-mag_dt/p->mag_ref_tau);
        /* Establish a stable norm/dip reference independently of gyro rest.
         * Only fresh magnetic samples contribute to this startup interval. */
        if (!s->mag_reference_valid) {
            if (same_field(s,s->mag_norm,s->mag_dip,s->candidate_norm,s->candidate_dip))
                s->candidate_time += mag_dt;
            else {
                s->candidate_time = 0;
                s->candidate_norm = s->mag_norm;
                s->candidate_dip = s->mag_dip;
            }
            if (s->candidate_time >= p->mag_clean_time) {
                s->mag_ref_norm = s->mag_norm;
                s->mag_ref_dip = s->mag_dip;
                s->mag_reference_valid = true;
                s->candidate_time = 0;
            }
        }
        if (s->mag_reference_valid && same_field(s,s->mag_norm,s->mag_dip,s->mag_ref_norm,s->mag_ref_dip)) {
            s->clean_time += mag_dt;
            if (s->clean_time >= p->mag_clean_time) {
                s->mag_disturbed = false;
                s->mag_ref_norm += kref*(s->mag_norm-s->mag_ref_norm);
                s->mag_ref_dip += kref*(s->mag_dip-s->mag_ref_dip);
            }
        } else {
            s->mag_disturbed = true;
            s->clean_time = 0;
        }
        if (s->mag_reference_valid && same_field(s,s->mag_norm,s->mag_dip,s->candidate_norm,s->candidate_dip)) {
            if (sqrtf(dot3(s->gyro_lp,s->gyro_lp)) >= p->mag_new_min_gyro)
                s->candidate_time += mag_dt;
            s->candidate_norm += kref*(s->mag_norm-s->candidate_norm);
            s->candidate_dip += kref*(s->mag_dip-s->candidate_dip);
            if (s->mag_disturbed && s->candidate_time >= p->mag_new_time) {
                s->mag_ref_norm = s->candidate_norm;
                s->mag_ref_dip = s->candidate_dip;
                s->mag_reference_valid = true;
                s->mag_disturbed = false;
                s->clean_time = p->mag_clean_time;
            }
        } else if (s->mag_reference_valid) {
            s->candidate_time = 0;
            s->candidate_norm = s->mag_norm;
            s->candidate_dip = s->mag_dip;
        }
        float unit_mag[3], mag_lp[3];
        for (int i=0; i<3; ++i) unit_mag[i] = mag[i]/mag_n;
        lowpass(&s->rest_mag_filter, unit_mag, p->rest_tau, mag_dt, mag_lp);
        if (s->rest_detected && !s->mag_disturbed) {
            float md[3];
            for (int i=0; i<3; ++i) md[i]=unit_mag[i]-mag_lp[i];
            learn_window(s,2,md,mag_dt,s->mag_variance,p->mag_floor,1.0f);
        } else {
            s->variance_time[2]=0;
            memset(s->variance_sum[2],0,sizeof(s->variance_sum[2]));
        }
    } else if (!gravity_valid || mag_n <= 1e-8f || s->mag_elapsed > 0.1f) {
        s->mag_disturbed = true;
        s->clean_time = 0;
        /* Missing samples must not retain old LPF histories across a gap. */
        memset(&s->mag_shape_filter,0,sizeof(s->mag_shape_filter));
        memset(&s->rest_mag_filter,0,sizeof(s->rest_mag_filter));
        s->candidate_time = 0;
        s->variance_time[2]=0;
        memset(s->variance_sum[2],0,sizeof(s->variance_sum[2]));
    }
    s->mag_weight = 1;
    if (s->mag_disturbed) {
        s->mag_weight = s->reject_time < p->mag_max_reject_time ? 0 : 1/p->mag_rejection_factor;
        s->reject_time += dt;
    } else s->reject_time = fmaxf(0,s->reject_time-p->mag_rejection_factor*dt);
    if (!s->mag_reference_valid || !gravity_valid || mag_n <= 1e-8f || s->mag_elapsed > 0.1f) s->mag_weight = 0;

    /* EKF extension: movement is uncertainty, not stationary sensor noise.
     * Inflate normalized accel R even when |accel| happens to remain 1 g. */
    float deviation = sqrtf(dot3(accel,accel))-1;
    float movement = gravity_valid ? dot3(linear,linear) : 0;
    for (int i=0; i<3; ++i) {
        s->accel_r[i] = s->accel_variance[i]+deviation*deviation+movement;
        s->mag_r[i] = s->mag_weight > 0 ? s->mag_variance[i]/s->mag_weight : 1e6f;
    }
}
