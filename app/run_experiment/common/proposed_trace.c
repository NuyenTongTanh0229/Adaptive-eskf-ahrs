/* Diagnostic replay. No ground truth, saved calibration, or filter changes. */
#include "fusion.h"
#include "options_file.h"
#include <stdio.h>
int trace_proposed(const char *config, unsigned long n, const double *dt,
 const double *acc, const double *gyro, const double *mag, const unsigned char *fresh,
 double *q, double *trace) {
 fusion_options_t o;options_default(&o);char error[256];
 if(options_load_file(config,&o,error,sizeof(error))) {fprintf(stderr,"%s\n",error);return -1;}
 fusion_context_t ctx;if(fusion_context_init(&ctx,&o))return -2;
 for(unsigned long i=0;i<n;++i){
  fusion_sample_t s={0};s.dt_s=dt[i];s.mag_fresh=fresh[i];
  for(int j=0;j<3;++j){s.accel_g[j]=acc[3*i+j];s.gyro_rad_s[j]=gyro[3*i+j];s.mag_body[j]=mag[3*i+j];}
  fusion_result_t r;if(!fusion_process(&ctx,&s,&r))return (int)i+1;
  Filter *f=&ctx.filter;double *t=trace+16*i;
  for(int j=0;j<4;++j)q[4*i+j]=r.quaternion[j];
  for(int j=0;j<3;++j)t[j]=r.gyro_bias[j];
  t[3]=r.rest_detected;t[4]=r.gyro_bias_initialized;t[5]=r.heading_used;
  t[6]=f->noise.mag_weight;t[7]=f->noise.mag_disturbed;
  for(int j=0;j<3;++j){t[8+j]=f->noise.gyro_variance[j];t[11+j]=f->noise.mag_variance[j];}
  t[14]=f->noise.rest_time;
  t[15]=f->P[0]+f->P[7]+f->P[14];
 }
 return 0;
}
