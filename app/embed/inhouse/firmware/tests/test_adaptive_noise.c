#include "adaptive_noise.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static float gyro[3]={0}, acc[3]={0,0,-1}, mag[3]={80,0,-60};
static const float gravity[3]={0,0,-1}, linear[3]={0};
static void step(AdaptiveNoise *s, int count, float dt)
{
    for (int i=0;i<count;++i) adaptive_noise_update(s,gyro,acc,mag,gravity,true,linear,dt);
}
int main(void)
{
    AdaptiveNoise s;
    adaptive_noise_init(&s);
    step(&s,1400,0.001f);
    assert(!s.rest_detected);
    step(&s,1100,0.001f);
    assert(s.rest_detected && !s.mag_disturbed && s.mag_weight==1);
    step(&s,50000,0.001f);
    assert(s.gyro_variance[0]<1e-7f && s.accel_variance[0]<1e-5f);
    assert(s.mag_variance[0]<1e-5f);
    float baseline=s.accel_r[0];
    float frozen=s.accel_variance[0];
    for (int i=0; i<12000; ++i) {
        acc[0]=i%2 ? 0.0005f : -0.0005f;
        adaptive_noise_update(&s,gyro,acc,mag,gravity,true,linear,0.001f);
    }
    assert(s.accel_variance[0]==frozen);
    assert(s.rest_bias_valid && fabsf(s.rest_bias[0])<1e-7f);
    for (int i=0;i<15000;++i) {
        gyro[0]=(i%2 ? 0.01f : -0.01f);
        acc[0]=(i%2 ? 0.02f : -0.02f);
        adaptive_noise_update(&s,gyro,acc,mag,gravity,true,linear,0.001f);
    }
    assert(s.rest_detected);
    assert(s.gyro_variance[0]>5e-5f && s.accel_variance[0]>2e-4f);
    assert(s.accel_r[0]>baseline*10);
    gyro[0]=0.5f; acc[0]=0;
    float learned=s.accel_variance[0];
    step(&s,3000,0.001f);
    assert(!s.rest_detected && s.accel_variance[0]==learned);
    gyro[0]=0;
    step(&s,3000,0.001f);
    /* Same magnitude, different dip: must be rejected. */
    mag[0]=100; mag[2]=0;
    step(&s,500,0.001f);
    assert(s.mag_disturbed && s.mag_weight==0 && s.mag_r[0]>=1e6f);
    step(&s,61000,0.001f);
    assert(s.mag_disturbed && s.mag_weight==0.5f);
    /* No rotation: a disturbed field must not become the new reference. */
    assert(fabsf(s.mag_ref_norm-100)<1 && s.mag_ref_dip>0.5f);
    mag[0]=80; mag[2]=-60;
    step(&s,1200,0.001f);
    assert(!s.mag_disturbed && s.mag_weight==1);
    mag[0]=mag[2]=0;
    step(&s,1000,0.001f);
    assert(s.mag_disturbed && s.mag_weight==0);
    /* Persistent new field is accepted only after enough rotation. */
    mag[0]=160; mag[2]=-120; gyro[2]=0.5f;
    step(&s,23000,0.001f);
    assert(!s.mag_disturbed && fabsf(s.mag_ref_norm-200)<1);
    gyro[2]=0;
    AdaptiveNoise a,b;
    adaptive_noise_init(&a); adaptive_noise_init(&b);
    adaptive_noise_update(&a,gyro,acc,mag,gravity,true,linear,0.001f);
    adaptive_noise_update(&b,gyro,acc,mag,gravity,true,linear,0.002f);
    assert(fabsf(b.bias_process_variance/a.bias_process_variance-2)<1e-6f);
    float sr2=a.params.bias_sigma_rest*a.params.bias_sigma_rest;
    assert(fabsf((a.bias_rest_variance-sr2)/(b.bias_rest_variance-sr2)-2)<1e-5f);
    float movement[3]={0.4f,0.3f,0};
    adaptive_noise_update(&a,gyro,acc,mag,gravity,true,movement,0.001f);
    assert(a.accel_r[0]>=a.accel_variance[0]+0.249f);
    puts("Adaptive noise: rest/motion, variance learning, dip rejection, recovery, timeout, new field and dt scaling PASS");
}
