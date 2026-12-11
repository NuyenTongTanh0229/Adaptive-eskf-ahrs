#include <stdlib.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <yaml.h>

#ifndef FILTER_H
#define FILTER_H
#include "utils_math.h"
#include "geometry.h"
#define ALPHA_GRAD 0.99
#define ALPHA_PARAM 0.9
#define AVERAGE_PARAM true
#define AVERAGE_GRAD false
#define NORM_GRAD false

#define GNSS 0
#define IMU 1
#define ODO 2
#define FUS 3
#define ODOFUS 4
#define GNSSFUS 5
#define IMUFUS 6

#define Nominal 0
#define Empirical 1
#define Blended 2

#define PI 3.141592653589793
#define MAX_LINE_LENGTH 6144
#define MAX_PATH 512
#define MAX_Q 16
#define EPSILON 1e-12

typedef struct {
    // Dimensions
    int n;
    int dim_state;
    int n_bias;
    int dim_obs_gnss;
    int dim_obs_imu;
    int dim_obs_odo;
    int presteps;
    bool Apply_KF;
    int innovations_K;
    int KF_index;
    int N_KF;
    int KF_iterations;
    // optimize cov
    int num_innov;
    double anpha_cov;

    double *x;
    double *attitude;
    double *u;
    double *F;
    double *Q;
    double *R_GNSS;
    double *R_FUS;
    double *R_ODO;

    double *k_imu;
    double *k_odo;
    double *k_gnss;
    double *k_imufus;
    double *k_odofus;
    double *k_gnssfus;
    double *P;
    double *M;
    // estimate_Q
    bool estimate_Q;
    int Q_store_size;
    double alpha_Q;
    // check_gnss_innovation
    bool check_gnss_innovation;
    double gnss_pos_threshold;

    // check_gnss_noise
    bool check_gnss_noise;
    double gnss_noise_threshold;
    double gnss_noise_tau;
    int R_store_size;
    // orientation_correction
    bool orientation_correction;
    // Covariance 
    // SPSA
    bool Switch_KF;
    double spsa_a;
    double spsa_c;
    double spsa_lb;
    double spsa_ub;
    bool average_param;
    double average_param_factor;
    bool optimize_param_factor;
    bool average_grad;
    double average_grad_factor;
    bool normalize_grad;
    bool optimize_grad_factor;
    // data
    char base_path[MAX_PATH];
    char save_path[MAX_PATH];
    char gnss_file[MAX_PATH];
    char odo_file[MAX_PATH];
    char imu_file[MAX_PATH];
    char gnss_corrected_file[MAX_PATH];
    char imu_projected_file[MAX_PATH];
    double Q_diag[MAX_Q];
    size_t Q_len;
    double tracker_pos[3];
    double IMU_POS[3];
    double IMU_ORI[3];
    double GNSS_POS[3];
    double x_init[3];
    size_t  tracker_len;
} Filter;

// RESULTS
typedef struct {
    double **innovs_gnss;
    double **innovs_odo;
    double **innovs_fus;
    double **x_prediction;
    double **P_store;
    double **x_store;
    int size;
} Results;

typedef struct {
    double *param;
    double *grad;
    double *delta;
    double param_lb;
    double param_ub;
    double pr;
    double lr;
    int time;
    int size;
} SPSAParams;

typedef struct {
    double *x_pre;
    double *measurements_gnss;
    double *measurements_odo;
    double *measurements_fus;
    int n;
    int dim_state;
    int dim_observation;
    double *H_odo;
    double *H_gnss;
    double *H_fus;
    double *u;
} Paramsk;

// Filter
void init_params(Filter * filter);
void F_matrix(Filter* filter);
void get_H_gnss(Filter* filter, double* H_out);
void get_H_odo(Filter* filter, double* H_out);
void get_H_fus(Filter* filter, double* H_out);
void update_attitude(double *gyro,double *attitude,  
                    double dt,double *attitude_out);
void observation(Filter* filter,double *H,double *innov_out,double *obser,int flag);
void predict(Filter* filter, double *x_out, double *attitude_pred);
void update_state(Filter* filter,double *H, double *innov,  double *R,int dim_r,int k) ;
void af(Filter* filter,double *x_pred,double *lambda, double *K0, double *innov, double *y_out);
void update_lambda(SPSAParams *lambda_params, Paramsk *paramsk_plus, Paramsk *paramsk_minus,
    void (*J)(Paramsk *paramsk, double *result, double *H, int flag),
    double init_lr, double init_pr,double *H,int flag);
void J(Paramsk *paramsk, double *result, double *H, int flag);
void perturbation(Filter *filter, double *x_pred, SPSAParams* lambda_params,
    double *innov, double *K0, double *x_plus_out, double *x_minus_out);

// Fusion data
void contextual_fusion(Filter* filter, double *x_pred, 
    double **innov_gnss_list, double **innov_odo_list,double **innov_fus_list, double *H_gnss, double *H_odo, 
    int k,double deltat, double **gnss_noises,
    SPSAParams* lambda_params_odo,
    SPSAParams* lambda_params_gnss,
    SPSAParams* lambda_params_odofus,
    SPSAParams* lambda_params_gnssfus);
float membership_function(float q);
void filter_fus(Filter* filter,Paramsk *paramsk,Results *results, double **perturbations_gnss,double **perturbations_odo, 
    double **perturbations_odofus,double **perturbations_gnssfus,double deltat,int k_af, int k,
    SPSAParams* lambda_params_odo,SPSAParams* lambda_params_gnss,SPSAParams* lambda_params_odofus,SPSAParams* lambda_params_gnssfus,
    double **gnss_noises);

// SPSA
double update_param(double a, double b, double c, double time);
void generate_delta(double* delta, int numel);
void perturb(SPSAParams* params, double* param_minus, double* param_plus);
void SPSA_step(double loss_plus,double loss_minus,SPSAParams* lambda_params,double init_lr,double init_pr);
SPSAParams init_spsa(int dim_state, double lb, double ub, double pr, double lr);
void prepare_paramsk_pair(Filter* filter,const double* x_plus,const double* x_minus,int dim_state,
    int dim_observation,int n,double* x_plus_pred,double* x_minus_pred,double* observation_gnss,
    double* observation_odo,double* observation_fus,Paramsk* paramsk_plus,Paramsk* paramsk_minus);
#endif  