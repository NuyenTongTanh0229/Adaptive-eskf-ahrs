#include "fusion_pipeline.h"

static bool calibration_valid(const fusion_calibration_t *s, const AdaptiveNoiseParams *p) {
    if (!s || !isfinite(s->mag_norm) || s->mag_norm<=1e-8f ||
        !isfinite(s->mag_dip) || fabsf(s->mag_dip)>MATH_PI/2) return false;
    for (int i=0;i<3;++i) {
        if (!isfinite(s->gyro_bias[i]) || fabsf(s->gyro_bias[i])>BIAS_RATE_LIMIT ||
            !isfinite(s->gyro_variance[i]) || s->gyro_variance[i]<p->gyro_floor || s->gyro_variance[i]>GYRO_CEILING ||
            !isfinite(s->accel_variance[i]) || s->accel_variance[i]<p->accel_floor || s->accel_variance[i]>ACCEL_CEILING ||
            !isfinite(s->mag_variance[i]) || s->mag_variance[i]<p->mag_floor || s->mag_variance[i]>MAG_CEILING) return false;
    }
    return true;
}

bool fusion_calibration_export(const fusion_context_t *ctx, fusion_calibration_t *state) {
    if (!ctx || !state) return false;
    const Filter *f=&ctx->filter;
    const AdaptiveNoise *n=&f->noise;
    if (!f->gyro_bias_initialized || !n->rest_detected || !n->rest_bias_valid ||
        !n->mag_sample_fresh || !n->mag_reference_valid || n->mag_disturbed ||
        !n->variance_learned[0] || !n->variance_learned[1] || !n->variance_learned[2]) return false;
    fusion_calibration_t s;
    memcpy(s.gyro_bias,f->bias,sizeof(s.gyro_bias));
    memcpy(s.gyro_variance,n->gyro_variance,sizeof(s.gyro_variance));
    memcpy(s.accel_variance,n->accel_variance,sizeof(s.accel_variance));
    memcpy(s.mag_variance,n->mag_variance,sizeof(s.mag_variance));
    s.mag_norm=n->mag_ref_norm; s.mag_dip=n->mag_ref_dip;
    if (!calibration_valid(&s,&f->options.adaptive)) return false;
    *state=s;
    return true;
}

int fusion_calibration_restore(fusion_context_t *ctx, const fusion_calibration_t *s) {
    if (!ctx || ctx->filter.attitude_initialized || !calibration_valid(s,&ctx->filter.options.adaptive)) return -1;
    Filter *f=&ctx->filter;
    memcpy(f->bias,s->gyro_bias,sizeof(f->bias));
    memcpy(f->noise.gyro_bias,s->gyro_bias,sizeof(f->noise.gyro_bias));
    memcpy(f->noise.gyro_variance,s->gyro_variance,sizeof(s->gyro_variance));
    memcpy(f->noise.accel_variance,s->accel_variance,sizeof(s->accel_variance));
    memcpy(f->noise.mag_variance,s->mag_variance,sizeof(s->mag_variance));
    f->noise.mag_ref_norm=s->mag_norm; f->noise.mag_ref_dip=s->mag_dip;
    f->noise.mag_reference_valid=true;
    return 0;
}
