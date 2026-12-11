#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <yaml.h>

#ifndef READ_CSV_H
#define READ_CSV_H

#define MAX_LINE_LENGTH 6144
typedef struct {
    double time;
    double *value;
    size_t nb_values;
} DataTuple;

DataTuple *read_csv(const char *filename, int *size, const char **column_names, int num_columns, int has_header, int use_column_index);
void free_csv_data(DataTuple *data, int size);
void save_params_to_csv(const char *filename, double *x, int x_size, int step, const char **column_names);
#endif 