#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <yaml.h>

#ifndef LOADER_H
#define LOADER_H
#include "utils_math.h"
#include "loader.h"
#include "csv_reader.h"
#include "filters.h"
#include "geometry.h"

#define PI 3.141592653589793
// GNSS processing
typedef struct {
    double value;
    double std;
} Heading;

typedef struct {
    double timestamp;
    double *imu_data;
    double *gnss_data;
    double *odo_data;
    double heading;
    double heading_std;
} SensorData;

typedef struct {
    SensorData *items;
    int size;
} SensorDataList;

void process_gnss_data(double *gnss_data,double *attitude,
        double *gnss_ref_pos,double *measurement_vector,double *measurement_noise);
void build_gnss_covariance_matrix(double *noise_vec,double *cov_out, int dim);
// imu processing
void process_imu_data( double *imu_data, double *IMU_ORI, double *attitude, double gravity,double *acc_out, double *gyro_out);
// pdometry processing
void compute_odometry_covariance(double roll,double pitch,double yaw, double *Vb,
                                double delta_t_odo, double *cov_odo,double factor,double *cov_out);
void process_odometry_data( double *odo_data, double *attitude,double delta_t,
                           int dim_obs,double *z_odo_out,double *measurement_cov_out);
// Load data
SensorDataList synchronize_data( double **imu_data,    int imu_size,
        double **gnss_data, int gnss_size,double **odo_data,double **headings_gnss,double sync_threshold);
double **convert_tuple_to_array(DataTuple *data, int size);
void load_data(Filter *filter,const char *Trajectory,DataTuple **gnss_data, int *gnss_size,DataTuple **headings_gnss, int *headings_size,
               DataTuple **imu_data,  int *imu_size, DataTuple **imu_data_projected, DataTuple **odo_data,  int *odo_size,double *heading_init);
SensorDataList load_and_sync_all(Filter *filter,const char *Trajectory,double sync_threshold,double *heading_init,int *out_gnss_size);
void save_result(Filter * filter,char *save_ori,char *save_pro,int i, double time);
#endif 