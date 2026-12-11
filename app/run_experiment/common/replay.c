#include "fusion.h"
#include "options_file.h"
#include "calibration_file.h"
#include "dataset_csv.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
static bool same_file(const char *a, const char *b) {
    struct stat sa, sb;
    return stat(a,&sa)==0 && stat(b,&sb)==0 &&
        sa.st_dev==sb.st_dev && sa.st_ino==sb.st_ino;
}
static int usage(const char *program) {
    fprintf(stderr,"Usage: %s --input samples.csv --output result.csv [--config fusion.conf] [--calibration calibration.def]\n",program);
    return 2;
}
int main(int argc, char **argv) {
    const char *input=NULL, *output=NULL, *config=NULL, *calibration=NULL;
    for (int i=1;i<argc;++i) {
        if (i+1>=argc) return usage(argv[0]);
        const char *key=argv[i], *value=argv[++i];
        if (!strcmp(key,"--input") && !input) input=value;
        else if (!strcmp(key,"--output") && !output) output=value;
        else if (!strcmp(key,"--config") && !config) config=value;
        else if (!strcmp(key,"--calibration") && !calibration) calibration=value;
        else return usage(argv[0]);
    }
    if (!input || !output) return usage(argv[0]);
    char error[256]="output write error";
    fusion_options_t options; options_default(&options);
    if (config && options_load_file(config,&options,error,sizeof(error))) {
        fprintf(stderr,"%s\n",error); return 1;
    }
    fusion_context_t ctx;
    if (fusion_context_init(&ctx,&options)) return 1;
    char *default_calibration=NULL;
    if (!calibration) {
        const char *base=config ? config : "config/fusion.conf";
        size_t length=strlen(base)+sizeof(".calibration.def");
        default_calibration=malloc(length);
        if (!default_calibration) return 1;
        snprintf(default_calibration,length,"%s.calibration.def",base);
        calibration=default_calibration;
    }
    if (!strcmp(calibration,input) || !strcmp(calibration,output) ||
        (config && !strcmp(calibration,config))) {
        fprintf(stderr,"Calibration must have its own file path\n");
        free(default_calibration); return 1;
    }
    int restored=fusion_calibration_file_load(calibration,&ctx);
    if (restored<0) {
        fprintf(stderr,"Cannot read valid calibration: %s\n",calibration);
        free(default_calibration); return 1;
    }
    if (restored) fprintf(stderr,"Restored calibration: %s\n",calibration);
    fusion_calibration_file_t store={0};
    fusion_dataset_reader_t reader;
    if (fusion_dataset_open(&reader,input,error,sizeof(error))) {
        fprintf(stderr,"%s\n",error); free(default_calibration); return 1;
    }
    /* Exclusive creation also prevents accidentally truncating an input file. */
    FILE *out=fopen(output,"wx");
    if (!out) {
        fprintf(stderr,"Cannot create output (must be a new file): %s\n",output);
        fusion_dataset_close(&reader); free(default_calibration); return 1;
    }
    if (same_file(calibration,input) || same_file(calibration,output) ||
        (config && same_file(calibration,config))) {
        fprintf(stderr,"Calibration must have its own file path\n");
        fclose(out); fusion_dataset_close(&reader); free(default_calibration); return 1;
    }
    int failed=0, status;
    unsigned long count=0;
    double time_s; fusion_sample_t sample;
    if (fprintf(out,"time_s,qw,qx,qy,qz,bx_rad_s,by_rad_s,bz_rad_s,heading_used,rest_detected,bias_initialized,mag_gyro_reference_weight,mag_innovation_weight,mag_eligible\n")<0) failed=1;
    while (!failed && (status=fusion_dataset_next(&reader,&time_s,&sample,error,sizeof(error)))>0) {
        fusion_result_t r;
        if (!fusion_process(&ctx,&sample,&r)) {
            snprintf(error,sizeof(error),"filter rejected sample at CSV line %lu",reader.line);
            failed=1; break;
        }
        int saved=fusion_calibration_file_update(calibration,&store,&ctx,sample.dt_s);
        if (saved<0) {
            snprintf(error,sizeof(error),"cannot save calibration: %s",calibration);
            failed=1; break;
        }
        if (saved) fprintf(stderr,"Saved qualified calibration: %s\n",calibration);
        if (fprintf(out,"%.17g",time_s)<0) {failed=1; break;}
        const float *arrays[]={r.quaternion,r.gyro_bias};
        const int sizes[]={4,3};
        for (int a=0;a<2;++a) for (int j=0;j<sizes[a];++j)
            if (fprintf(out,",%.9g",(double)arrays[a][j])<0) failed=1;
        const AdaptiveNoise *noise=&ctx.filter.noise;
        if (fprintf(out,",%d,%d,%d,%.9g,%.9g,%.9g\n",r.heading_used,r.rest_detected,
                    r.gyro_bias_initialized,(double)noise->mag_gyro_weight,
                    (double)noise->mag_innovation_weight,(double)noise->mag_weight)<0) failed=1;
        ++count;
    }
    if (!failed && status<0) failed=1;
    if (failed) fprintf(stderr,"Replay failed: %s (output may be partial)\n",
                        ferror(out) ? "output write error" : error);
    if (!failed && !count) {fprintf(stderr,"Dataset has no samples\n");failed=1;}
    fusion_dataset_close(&reader);
    if (fclose(out)) {fprintf(stderr,"Error writing output\n");failed=1;}
    if (!failed) fprintf(stderr,"Processed %lu samples -> %s\n",count,output);
    free(default_calibration);
    return failed ? 1 : 0;
}
