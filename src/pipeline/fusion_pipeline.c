#include "fusion_pipeline.h"

int fusion_context_init(fusion_context_t *ctx, const fusion_options_t *options) {
    fusion_options_t copy;
    if (!ctx) return -1;
    if (options) copy=*options; else options_default(&copy);
    return filter_init(&ctx->filter,&copy);
}
int fusion_context_reset(fusion_context_t *ctx) {
    if (!ctx) return -1;
    return fusion_context_init(ctx,&ctx->filter.options);
}
bool fusion_process(fusion_context_t *ctx, const fusion_sample_t *s,
                    fusion_result_t *out) {
    if (!ctx || !s || !out) return false;
    bool previous_fresh=ctx->filter.mag_sample_fresh;
    ctx->filter.mag_sample_fresh=s->mag_fresh;
    if (!filter_step(&ctx->filter,s->accel_g,s->gyro_rad_s,s->mag_body,s->dt_s)) {
        ctx->filter.mag_sample_fresh=previous_fresh;
        return false;
    }
    const Filter *f=&ctx->filter;
    memcpy(out->quaternion,f->q,sizeof(out->quaternion));
    memcpy(out->gyro_bias,f->bias,sizeof(out->gyro_bias));
    out->heading_used=f->Mag;
    out->rest_detected=f->noise.rest_detected;
    out->gyro_bias_initialized=f->gyro_bias_initialized;
    return true;
}
