#ifndef FUSION_DATASET_CSV_H
#define FUSION_DATASET_CSV_H
#include <stdio.h>
#include "fusion_pipeline.h"
/* Canonical numeric CSV, exact header below. time_s is output metadata; dt_s
 * is explicit, including the first sample. No calibration or resampling. */
#define FUSION_DATASET_HEADER "time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh"
typedef struct {
    FILE *file;
    unsigned long line;
    double last_time;
    bool have_time;
} fusion_dataset_reader_t;
int fusion_dataset_open(fusion_dataset_reader_t *r, const char *path,
                        char *error, size_t size);
/* 1: sample, 0: EOF, -1: malformed data or I/O error. */
int fusion_dataset_next(fusion_dataset_reader_t *r, double *time_s,
                        fusion_sample_t *sample, char *error, size_t size);
void fusion_dataset_close(fusion_dataset_reader_t *r);
#endif
