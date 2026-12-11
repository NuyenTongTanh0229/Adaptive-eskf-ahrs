#include "fusion.h"
#include "options_file.h"
#include <stdio.h>
int run_proposed(const char *config, unsigned long n, const double *dt,
 const double *acc, const double *gyro, const double *mag, const unsigned char *fresh,
 double *q) {
 fusion_options_t options; options_default(&options);
 char error[256];
 if(options_load_file(config,&options,error,sizeof(error))) {fprintf(stderr,"%s\n",error);return -1;}
 if(options.frame!=FUSION_FRAME_ENU || options.dof!=9) return -2;
 fusion_context_t ctx; if(fusion_context_init(&ctx,&options)) return -3;
 for(unsigned long i=0;i<n;i++) {
  fusion_sample_t s={0}; s.dt_s=dt[i];s.mag_fresh=fresh[i];
  for(int j=0;j<3;j++){s.accel_g[j]=acc[3*i+j];s.gyro_rad_s[j]=gyro[3*i+j];s.mag_body[j]=mag[3*i+j];}
  fusion_result_t r;if(!fusion_process(&ctx,&s,&r)) return (int)i+1;
  for(int j=0;j<4;j++)q[4*i+j]=r.quaternion[j];
 }
 return 0;
}
