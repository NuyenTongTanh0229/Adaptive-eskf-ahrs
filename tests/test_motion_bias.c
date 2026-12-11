#include "filter.h"
#include <stdio.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"FAIL %s at %d\n",#x,__LINE__);return 1;}}while(0)
int main(void){
 fusion_options_t o;options_default(&o);o.dof=FUSION_DOF_6;
 /* Keep raw rotation above the stationary gyro bound even at maximum bias. */
 Filter f;CHECK(filter_init(&f,&o)==0);
 float a[3]={0,0,1},g[3]={.2f,0,0};
 for(int k=0;k<2000;++k){CHECK(filter_step(&f,a,g,NULL,.01f));CHECK(!f.noise.rest_detected);CHECK(!f.gyro_bias_initialized);}
 CHECK(isfinite(f.bias[0]));CHECK(fabsf(f.bias[0])>.0001f);CHECK(fabsf(f.bias[0])<=BIAS_RATE_LIMIT);
 printf("PASS: gravity corrects bias without rest/startup: %.9g rad/s\n",f.bias[0]);
 options_default(&o);CHECK(filter_init(&f,&o)==0);
 f.P[6*2+5]=f.P[6*5+2]=.001f;f.dim_obs_acc=1;
 float H[6]={0,0,1,0,0,0},r[1]={.1f},y[1]={.01f},z[1]={0};
 update(&f,H,z,r,y);CHECK(f.bias[2]>0);CHECK(isfinite(f.bias[2]));
 CHECK(fabsf(f.q[1])<1e-8f && fabsf(f.q[2])<1e-8f);
 printf("PASS: accepted heading retains bias gain and world-Z attitude projection: %.9g rad/s\n",f.bias[2]);
 return 0;
}
