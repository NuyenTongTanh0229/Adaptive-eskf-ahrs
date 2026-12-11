#include "filter.h"
#include "../src/core/Eskf.c"
#include <stdio.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x);return 1;}}while(0)
int main(void){
 fusion_options_t o;options_default(&o);Filter f;CHECK(filter_init(&f,&o)==0);
 memset(f.P,0,sizeof(f.P));for(int i=0;i<6;i++)f.P[6*i+i]=.001f;
 float h[6]={0,0,1,0,0,0};CHECK(heading_innovation_r_scale(&f,h,.01f,.01f)==1);
 float a=heading_innovation_r_scale(&f,h,.01f,.2f),b=heading_innovation_r_scale(&f,h,.01f,1);
 CHECK(a>1 && b>a);CHECK(fabsf(a-(CHI2_99_1D-CHI2_90_1D)/(CHI2_99_1D-(.04f/.011f)))<1e-5f);
 f.P[14]=1;CHECK(heading_innovation_r_scale(&f,h,.01f,1)==1);
 f.P[14]=0;CHECK(heading_innovation_r_scale(&f,h,1e-6f,3.14f)==HEADING_INNOVATION_MAX_R_SCALE);
 CHECK(filter_init(&f,&o)==0);for(int i=0;i<36;i++)f.P[i]=0;for(int i=0;i<6;i++)f.P[6*i+i]=.001f;
 f.P[2*6+5]=f.P[5*6+2]=.0005f;f.noise.mag_weight=1;for(int i=0;i<3;i++)f.noise.mag_r[i]=.001f;
 Filter weighted=f;
 ImuSample sample={0};sample.mag_norm=1;sample.mag_unit[0]=1;
 float baseline_r=.001f,baseline_residual=(float)MATH_PI/2;
 update_measurement(&f,h,&baseline_r,&baseline_residual,1,true);
 CHECK(correct_heading(&weighted,&sample));
 CHECK(fabsf(weighted.q[3])<fabsf(f.q[3]));CHECK(fabsf(weighted.bias[2])<fabsf(f.bias[2]));
 for(int i=0;i<36;i++)CHECK(isfinite(weighted.P[i]));
 puts("PASS: NIS formula, monotone influence, state uncertainty, bounded R, monotone reference-style heading/bias correction");return 0;
}
