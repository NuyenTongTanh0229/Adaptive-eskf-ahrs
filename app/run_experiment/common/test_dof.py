"""Compile/run DOF configuration and sensor-isolation regression checks."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[3]
CODE = r'''
#include "filter.h"
#include "options_file.h"
#include <assert.h>
#include <stdio.h>

static void config(const char *path,const char *text) {
    FILE *f=fopen(path,"w"); assert(f); assert(fputs(text,f)>=0); assert(fclose(f)==0);
}
static void same_estimate(const Filter *a,const Filter *b) {
    assert(!memcmp(a->q,b->q,sizeof(a->q)));
    assert(!memcmp(a->bias,b->bias,sizeof(a->bias)));
    assert(!memcmp(a->P,b->P,sizeof(a->P)));
}
static void stable_covariance(const Filter *f) {
    double l[36]={0};
    for(int i=0;i<6;++i) for(int j=0;j<=i;++j) {
        assert(isfinite(f->P[6*i+j]));
        assert(fabsf(f->P[6*i+j]-f->P[6*j+i])<1e-6f);
        /* Float covariance may be semidefinite to rounding in unobservable
         * yaw. Test PSD with the same 1e-7 absolute tolerance as replay checks. */
        double value=f->P[6*i+j]+(i==j ? 1e-7 : 0);
        for(int k=0;k<j;++k)value-=l[6*i+k]*l[6*j+k];
        if(i==j) {assert(value>0);l[6*i+j]=sqrt(value);}
        else l[6*i+j]=value/l[6*j+j];
    }
}
int main(int argc,char **argv) {
    assert(argc==2); char path[1024],error[256];
    snprintf(path,sizeof(path),"%s/options.conf",argv[1]);
    fusion_options_t o;options_default(&o);assert(o.dof==FUSION_DOF_9);
    config(path,"ekf.DOF = 6 # accel + gyro\n");
    assert(!options_load_file(path,&o,error,sizeof(error)));assert(o.dof==FUSION_DOF_6);
    fusion_options_t previous=o;
    const char *bad[]={"7","0","-6","6.5","nan","inf","9junk",""};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);++i) {
        char text[256];snprintf(text,sizeof(text),"ekf.frame = NED\nekf.DOF = %s\n",bad[i]);
        config(path,text);assert(options_load_file(path,&o,error,sizeof(error))<0);
        assert(!memcmp(&o,&previous,sizeof(o)));
    }
    const char *removed[]={"bias.gyro_delta_max","bias.acc_direction_delta_sq",
        "bias.mag_direction_delta_sq","gyro_delta_max","acc_direction_delta_sq",
        "mag_direction_delta_sq"};
    for(unsigned i=0;i<sizeof(removed)/sizeof(removed[0]);++i) {
        char text[256];snprintf(text,sizeof(text),"%s = 0.01\n",removed[i]);
        config(path,text);assert(options_load_file(path,&o,error,sizeof(error))<0);
        assert(!memcmp(&o,&previous,sizeof(o)));
    }
    config(path,"ekf.DOF = 9\n");assert(!options_load_file(path,&o,error,sizeof(error)));
    assert(o.dof==FUSION_DOF_9);
    o.dof=(FusionDof)7;assert(options_validate(&o));
    for(int frame=0;frame<2;++frame) {
        Filter f[4],legacy,north,rotated;
        options_default(&o);o.frame=(FusionFrame)frame;o.dof=FUSION_DOF_6;
        for(int k=0;k<4;++k)assert(!filter_init(&f[k],&o));
        o.dof=FUSION_DOF_9;assert(!filter_init(&legacy,&o));
        assert(!filter_init(&north,&o));assert(!filter_init(&rotated,&o));
        int accepted=0;
        for(int i=0;i<3000;++i) {
            float a[3]={0,0,1},w[3]={0,0,.2f},zero[3]={0},badmag[3]={NAN,INFINITY,-INFINITY};
            float t=.01f*i,angle=.2f*t;
            float m[3]={.8660254f*sinf(angle),.8660254f*cosf(angle),-.5f};
            float m2[3]={.5f*m[0]-.8660254f*m[1],.8660254f*m[0]+.5f*m[1],m[2]};
            const float *inputs[4]={zero,m,badmag,NULL};
            for(int k=0;k<4;++k) {
                f[k].mag_sample_fresh=k!=0;
                assert(filter_step(&f[k],a,w,inputs[k],.01f));assert(!f[k].Mag);
                if(k)same_estimate(&f[0],&f[k]);
            }
            legacy.mag_sample_fresh=false;assert(filter_step(&legacy,a,w,zero,.01f));
            same_estimate(&legacy,&f[0]);
            north.mag_sample_fresh=rotated.mag_sample_fresh=true;
            assert(filter_step(&north,a,w,m,.01f));assert(filter_step(&rotated,a,w,m2,.01f));
            accepted+=north.Mag;
            float norm=0;for(int j=0;j<4;++j)norm+=f[0].q[j]*f[0].q[j];
            assert(fabsf(norm-1)<1e-5f);
        }
        assert(accepted>100);
        float dot=0;for(int j=0;j<4;++j)dot+=north.q[j]*rotated.q[j];
        assert(2*acosf(fminf(1,fabsf(dot)))>.2f);
        Filter before=north;
        float a[3]={0,0,1},w[3]={0},badmag[3]={NAN,0,0};
        assert(!filter_step(&north,a,w,badmag,.01f));assert(!memcmp(&north,&before,sizeof(north)));
    }
    /* Gravity observations remain available without a separate estimator,
     * including inverted startup, both world frames and filtered/raw modes. */
    const float poses[3][3]={{0,0,1},{0,0,-1},{.6f,0,.8f}};
    for(int frame=0;frame<2;++frame) for(int filtered=0;filtered<2;++filtered)
        for(int pose=0;pose<3;++pose) {
            options_default(&o);o.frame=(FusionFrame)frame;o.dof=FUSION_DOF_6;
            /* Use the shipped config.conf sensor-noise floors for this
             * covariance fixture, rather than generic near-zero priors. */
            o.adaptive.gyro_floor=.001f;o.adaptive.accel_floor=.04f;o.adaptive.mag_floor=.1f;
            o.eskf.gravity_observation_tau=(float)filtered;
            Filter f;assert(!filter_init(&f,&o));float w[3]={0};
            for(int i=0;i<500;++i) {
                assert(filter_step(&f,poses[pose],w,NULL,.01f));
                if(i%100==0)stable_covariance(&f);
            }
            float c[9];dcm(f.q[0],f.q[1],f.q[2],f.q[3],c);
            for(int j=0;j<3;++j)assert(fabsf(c[6+j]*f.a_ref[2]-poses[pose][j])<1e-4f);
        }
    puts("PASS: DOF defaults/parser validation, transactional rejection, 6-axis magnetic isolation, legacy zero-mag equivalence, 9-axis heading, ENU/NED.");
    return 0;
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix='erf-dof-') as tmp:
        tmp = Path(tmp); source = tmp/'check.c'; exe = tmp/'check'
        source.write_text(CODE)
        includes = ('src', 'src/core', 'src/math', 'src/config', 'app/run_experiment/common')
        sources = ('src/core/Eskf.c', 'src/core/adaptive_noise.c',
                   'src/config/fusion_options.c', 'src/math/utils_math.c', 'app/run_experiment/common/options_file.c')
        subprocess.run(['cc', '-std=c11', '-O2', '-Wall', '-Wextra',
                        *['-I'+str(ROOT/p) for p in includes], str(source),
                        *[str(ROOT/p) for p in sources], '-lm', '-o', str(exe)], check=True)
        subprocess.run([str(exe), str(tmp)], check=True)


if __name__ == '__main__':
    main()
