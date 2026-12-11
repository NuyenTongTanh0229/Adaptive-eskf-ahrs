#include "filter.h"
#include "../src/core/adaptive_noise.c"
#include <stdio.h>
#define CHECK(x) do{if(!(x)){fprintf(stderr,"FAIL line %d\n",__LINE__);return 1;}}while(0)
int main(void){fusion_options_t o;options_default(&o);
 AdaptiveNoise n;adaptive_noise_init_config(&n,&o.adaptive);float v[3]={.1,.1,.1},a[3]={.5,.5,.5};
 learn_window(&n,0,a,o.adaptive.rest_window_duration/2,v,.001,1);CHECK(v[0]==.1f);
 learn_window(&n,0,a,o.adaptive.rest_window_duration/2,v,.001,1);CHECK(fabsf(v[0]-.25f)<1e-6);CHECK(n.variance_learned[0]);
 float b[3]={.1,.1,.1};learn_window(&n,0,b,o.adaptive.rest_window_duration,v,.001,1);CHECK(fabsf(v[0]-.01f)<1e-6);
 learn_window(&n,0,a,o.adaptive.rest_window_duration/2,v,.001,1);reset_noise_window(&n,0);learn_window(&n,0,a,o.adaptive.rest_window_duration/2,v,.001,1);CHECK(fabsf(v[0]-.01f)<1e-6);
 puts("PASS: complete-window update, immediate next-window change, interrupted-window reset");return 0;}
