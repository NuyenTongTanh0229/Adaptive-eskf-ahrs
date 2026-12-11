#include "filter.h"
#include "filter_internal.h"
#include <assert.h>

static void settled(AdaptiveNoise *s, float variance)
{
    fusion_options_t o;
    options_default(&o);
    o.adaptive.gyro_floor=variance;
    adaptive_noise_init_config(s,&o.adaptive);
    const float gyro[3]={0}, accel[3]={0,0,1}, mag[3]={0}, linear[3]={0};
    for (int i=0;i<200;++i)
        adaptive_noise_update(s,gyro,accel,mag,accel,true,linear,0.01f);
    assert(s->rest_detected);
}

static void startup_gate(float variance, bool accepted)
{
    fusion_options_t o;
    options_default(&o);
    o.adaptive.gyro_floor=variance;
    Filter f;
    assert(filter_init(&f,&o)==0);
    const float accel[3]={0,0,1}, mag[3]={0,1,0}, zero[3]={0};
    const float changed[3]={0.02f,0,0};
    assert(filter_step(&f,accel,zero,mag,0.01f));
    assert(f.bias_startup_time>0);
    assert(filter_step(&f,accel,changed,mag,0.01f));
    assert((f.bias_startup_time>0)==accepted);
}

int main(void)
{
    const float variance[3]={1e-4f,4e-4f,9e-4f};
    const float residual[3]={0.01f,0.02f,0.03f};
    assert(fabs(sensor_residual_nis(residual,variance)-3)<1e-5);
    const float unit[3]={0,0,1};
    assert(fabs(accel_norm_variance(unit,variance)-9e-4)<1e-10);
    const float tilted[3]={0.01f,0,sqrtf(1-0.0001f)};
    assert(direction_pair_nis(unit,tilted,variance)<CHI2_99_2D);
    const float opposite[3]={0,0,-1};
    assert(direction_pair_nis(unit,opposite,variance)>CHI2_99_2D);

    const float accel[3]={0,0,1}, mag[3]={0}, linear[3]={0};
    AdaptiveNoise s;
    settled(&s,1e-4f);
    const float small[3]={0.02f,0,0};
    adaptive_noise_update(&s,small,accel,mag,accel,true,linear,0.01f);
    assert(s.rest_detected);
    settled(&s,1e-4f);
    const float large[3]={0.04f,0,0};
    adaptive_noise_update(&s,large,accel,mag,accel,true,linear,0.01f);
    assert(!s.rest_detected);
    /* The same residual is plausible for a noisier sensor. */
    settled(&s,4e-4f);
    adaptive_noise_update(&s,large,accel,mag,accel,true,linear,0.01f);
    assert(s.rest_detected);
    startup_gate(1e-8f,false);
    startup_gate(1e-3f,true);
    /* Both anchor covariance and raw-acceleration normalization matter. */
    float anchor_var[3]={4e-4f,4e-4f,4e-4f};
    double original=direction_anchor_nis(unit,tilted,variance,anchor_var,1,1);
    double scaled=direction_anchor_nis(unit,tilted,variance,anchor_var,2,2);
    assert(fabs(scaled/original-4)<1e-10);
    const float uncertain_anchor[3]={0.004f,0.004f,0.004f};
    assert(direction_anchor_nis(unit,tilted,variance,uncertain_anchor,1,1)<original);
    return 0;
}
