#include "dataset_csv.h"
#include <ctype.h>
#include <errno.h>
#include <float.h>
#include <stdlib.h>
#include <string.h>
static int fail(fusion_dataset_reader_t *r, char *error, size_t size,
                const char *reason) {
    if (error && size) snprintf(error,size,"CSV line %lu: %s",r->line,reason);
    return -1;
}
static void chomp(char *s) { s[strcspn(s,"\r\n")]=0; }
int fusion_dataset_open(fusion_dataset_reader_t *r, const char *path,
                        char *error, size_t size) {
    if (!r || !path) return -1;
    *r=(fusion_dataset_reader_t){0};
    r->file=fopen(path,"r");
    if (!r->file) return fail(r,error,size,"cannot open input");
    char line[1024]; r->line=1;
    if (!fgets(line,sizeof(line),r->file)) {
        fusion_dataset_close(r); return fail(r,error,size,"missing header");
    }
    chomp(line);
    if (strcmp(line,FUSION_DATASET_HEADER)) {
        fusion_dataset_close(r); return fail(r,error,size,"unexpected canonical header");
    }
    return 0;
}
int fusion_dataset_next(fusion_dataset_reader_t *r, double *time_s,
                        fusion_sample_t *sample, char *error, size_t size) {
    if (!r || !r->file || !time_s || !sample) return -1;
    char line[1024];
    if (!fgets(line,sizeof(line),r->file))
        return ferror(r->file) ? fail(r,error,size,"read error") : 0;
    ++r->line;
    if (!strchr(line,'\n') && !feof(r->file)) return fail(r,error,size,"line too long");
    double v[12]; char *p=line;
    for (int i=0;i<12;++i) {
        char *end; errno=0; v[i]=strtod(p,&end);
        if (p==end || errno || !isfinite(v[i])) return fail(r,error,size,"invalid number");
        while (isspace((unsigned char)*end)) ++end;
        if (i<11) {
            if (*end!=',') return fail(r,error,size,"expected 12 columns");
            p=end+1;
        } else if (*end) return fail(r,error,size,"extra data");
    }
    if (v[1]<=0 || v[1]>FLT_MAX || (float)v[1]<=0 ||
        (r->have_time && v[0]<=r->last_time))
        return fail(r,error,size,"invalid dt or non-increasing timestamp");
    for (int i=2;i<11;++i)
        if (fabs(v[i])>FLT_MAX) return fail(r,error,size,"sensor value exceeds float range");
    if (v[11]!=0 && v[11]!=1) return fail(r,error,size,"mag_fresh must be 0 or 1");
    fusion_sample_t s={0};
    s.dt_s=(float)v[1]; s.mag_fresh=v[11]!=0;
    for (int i=0;i<3;++i) {
        s.accel_g[i]=(float)v[2+i]; s.gyro_rad_s[i]=(float)v[5+i];
        s.mag_body[i]=(float)v[8+i];
    }
    r->last_time=v[0]; r->have_time=true;
    *time_s=v[0]; *sample=s;
    return 1;
}
void fusion_dataset_close(fusion_dataset_reader_t *r) {
    if (r && r->file) { fclose(r->file); r->file=NULL; }
}
