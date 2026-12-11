#define _POSIX_C_SOURCE 200809L
#include "calibration_file.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

/* Explicit version and field order; do not serialize struct padding. */
static void fields(fusion_calibration_t *s, float *v[14]) {
    for (int i=0;i<3;++i) {
        v[i]=&s->gyro_bias[i]; v[i+3]=&s->gyro_variance[i];
        v[i+6]=&s->accel_variance[i]; v[i+9]=&s->mag_variance[i];
    }
    v[12]=&s->mag_norm; v[13]=&s->mag_dip;
}
int fusion_calibration_file_load(const char *path, fusion_context_t *ctx) {
    if (!path || !ctx) return -1;
    FILE *file=fopen(path,"r");
    if (!file) return errno==ENOENT ? 0 : -1;
    fusion_calibration_t s; float *v[14]; fields(&s,v);
    char magic[64]; int version;
    bool valid=fscanf(file,"%63s %d",magic,&version)==2 &&
        !strcmp(magic,"ERF_CALIBRATION") && version==1;
    for (int i=0;i<14 && valid;++i) valid=fscanf(file,"%f",v[i])==1;
    char extra;
    if (valid && fscanf(file," %c",&extra)!=EOF) valid=false;
    if (ferror(file)) valid=false;
    if (fclose(file)) valid=false;
    return valid && fusion_calibration_restore(ctx,&s)==0 ? 1 : -1;
}
static bool changed(fusion_calibration_t a, fusion_calibration_t b,
                    const AdaptiveNoiseParams *p) {
    for (int i=0;i<3;++i) {
        if (fabsf(a.gyro_bias[i]-b.gyro_bias[i])>=p->bias_sigma_rest) return true;
    }
    float *av[14], *bv[14]; fields(&a,av); fields(&b,bv);
    for (int i=3;i<13;++i)
        if (fabsf(*av[i]-*bv[i])>=0.05f*fabsf(*bv[i])) return true;
    return fabsf(a.mag_dip-b.mag_dip)>=0.25f*p->mag_dip_threshold;
}
static int save(const char *path, fusion_calibration_t s) {
    size_t length=strlen(path)+12;
    char *temporary=malloc(length);
    if (!temporary) return -1;
    snprintf(temporary,length,"%s.tmp.XXXXXX",path);
    int fd=mkstemp(temporary);
    if (fd<0) {free(temporary); return -1;}
    FILE *file=fdopen(fd,"w");
    if (!file) {close(fd); unlink(temporary); free(temporary); return -1;}
    bool ok=fprintf(file,"ERF_CALIBRATION 1\n")>0;
    float *v[14]; fields(&s,v);
    for (int i=0;i<14;++i)
        if (fprintf(file,"%.9g\n",(double)*v[i])<0) ok=false;
    if (fflush(file)) ok=false;
    if (ok && fsync(fd)) ok=false;
    if (fclose(file)) ok=false;
    if (ok && rename(temporary,path)) ok=false;
    if (!ok) unlink(temporary);
    free(temporary);
    return ok ? 0 : -1;
}
int fusion_calibration_file_update(const char *path, fusion_calibration_file_t *store,
                                  const fusion_context_t *ctx, float dt) {
    if (!path || !store || !ctx || !isfinite(dt) || dt<=0) return -1;
    store->elapsed+=dt;
    fusion_calibration_t s;
    if (store->saved_this_run && store->elapsed<30) return 0;
    if (!fusion_calibration_export(ctx,&s)) return 0;
    if (store->saved_this_run && !changed(s,store->last,&ctx->filter.options.adaptive)) return 0;
    if (save(path,s)) return -1;
    store->last=s; store->saved_this_run=true; store->elapsed=0;
    return 1;
}
