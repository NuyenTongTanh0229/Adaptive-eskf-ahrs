#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <yaml.h>


#ifndef GEOMETRY_H
#define GEOMETRY_H
#include "geometry.h"
#include "utils_math.h"

void lla2ecef(double lat, double lon, double alt,double *result);
void enu2ecef(double lat, double lon, double *result);
void ecef2ned_matrix(double lat, double lon, double *result);
void ecef2ned(double lat_ref, double lon_ref, double alt_ref,
                 double x, double y, double z,
                 double *ned_output);
void ned2ecef(double lat, double lon, double alt,
                 double north, double east, double down,
                 double *ecef_output);
void skew_matrix(double *q, double *result);
void quaternion_product(double *q1, double *q2, double *out);
void quaternion_normalize(const double *q, double *result);
void get_quat(double roll, double pitch, double yaw, double *q_out);
void get_transformation_matrix(const double *q, double *T);
void quaternion_rotation(const double *q, const double *v, double *out);
void quaternion_jacobian_rotation(const double *q, const double *v, double *J, int normalize);
void get_euler_angles(const double *q, double *euler_out);
void get_rotation_euler_matrix(double roll, double pitch, double yaw, double *R_out);
void get_dR_dyaw(double roll, double pitch, double yaw, double *dR_out);
double normalize_angle(double angle, double min_angle, double max_angle);


#endif 