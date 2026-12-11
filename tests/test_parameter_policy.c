/* Parameter contracts after complete auxiliary acceleration-filter removal. */
#include "filter.h"
#include "options_file.h"
#include <stdio.h>
#define CHECK(x) do {if(!(x)){fprintf(stderr,"CHECK failed: %s\n",#x);return 1;}}while(0)
int main(void){
 fusion_options_t o;options_default(&o);CHECK(!options_validate(&o));
 o.adaptive.gyro_floor=GYRO_CEILING*2;CHECK(options_validate(&o));
 options_default(&o);o.adaptive.mag_norm_threshold=.05f;
 AdaptiveNoise strict,wide;adaptive_noise_init_config(&strict,&o.adaptive);
 o.adaptive.mag_norm_threshold=.2f;adaptive_noise_init_config(&wide,&o.adaptive);
 strict.mag_reference_valid=wide.mag_reference_valid=true;
 strict.clean_time=wide.clean_time=o.adaptive.mag_clean_time;
 strict.mag_ref_norm=wide.mag_ref_norm=1;
 float gyro[3]={0},acc[3]={0,0,1},mag[3]={0,1.1f,0},gravity[3]={0,0,1},linear[3]={0};
 adaptive_noise_update(&strict,gyro,acc,mag,gravity,true,linear,.01f);
 adaptive_noise_update(&wide,gyro,acc,mag,gravity,true,linear,.01f);
 CHECK(strict.mag_disturbed);CHECK(!wide.mag_disturbed);
 puts("PASS: retained parameter validation and magnetic threshold control");return 0;
}
