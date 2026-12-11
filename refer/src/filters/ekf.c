#include "filters.h"
#include "geometry.h"

void init_params(Filter* filter) {
    int dim_state = filter->dim_state;
    int dim_obs_gnss = filter->dim_obs_gnss;
    int dim_obs_odo = filter->dim_obs_odo;
    filter->x = zeros(dim_state);
    filter->x[0] =filter->x_init[0];
    filter->x[1] =filter->x_init[1];
    filter->x[2] =filter->x_init[2];
    filter->attitude = zeros(4);
    filter->u = zeros(11);
    filter->F = eye(dim_state * dim_state);
    filter->Q = zeros(dim_state * dim_state);
    filter->P = eye(dim_state * dim_state);
    filter->M = eye(dim_state * dim_state);
    filter->R_GNSS = calloc(dim_obs_gnss * dim_obs_gnss, sizeof(double));
    filter->R_FUS = calloc(dim_obs_gnss * dim_obs_gnss, sizeof(double));
    filter->R_ODO = calloc(dim_obs_odo * dim_obs_odo, sizeof(double));
    filter->k_gnss = zeros(dim_state * dim_obs_gnss);
    filter->k_odo = zeros(dim_state * dim_obs_odo);
    filter->k_gnssfus = zeros(dim_state * dim_obs_gnss);
    filter->k_odofus = zeros(dim_state * dim_obs_odo);
}

void update_attitude(
    double *gyro,        // [3]
    double *attitude,    // [4]
    double dt,
    double *attitude_out       // [4]
)
{
    // dq = [1, 0.5*w*dt, 0.5*w*dt, 0.5*w*dt]
    double dq[4];
    dq[0] = 1.0;
    dq[1] = 0.5 * gyro[0] * dt;
    dq[2] = 0.5 * gyro[1] * dt;
    dq[3] = 0.5 * gyro[2] * dt;
    double q_temp[4];
    quaternion_product(dq, attitude, q_temp);
    quaternion_normalize(q_temp, attitude_out);
}
// x [px, py, pz, vx, vy, vz, psi, bax, bay, baz, bwz]
// u [acc(3), attitude_quat(4), gyro(3), dt]

void predict(Filter* filter, double *x_out, double *attitude_pred)
{
    int n = filter->dim_state;
    double *x_prev = filter->x;
    double *F = filter->F;
    // ==============================================
    // 1. COPY FULL STATE (x.clone() trong Python)
    // ==============================================
    memcpy(x_out, x_prev, n * sizeof(double));
    double u[11];
    matrix_cpy(u, filter->u, 11);
    // ==============================================
    // 2. Extract inputs u
    // ==============================================
    double *acc = &u[0];       // acc[0:3]
    double *attitude = &u[3];  // quat[0:4]
    double *gyro = &u[7];      // gyro[0:3]
    double dt = u[10];
    // Biases
    const double *acc_bias = &x_prev[7];
    double bwz = x_prev[10];
    // ==============================================
    // 3. Heading propagation  (giống Python)
    // ==============================================
    double wz_corr = gyro[2] - bwz;
    double heading_pred = x_prev[6] + wz_corr * dt;
    x_out[6] = heading_pred;    // update entry 6

    // ==============================================
    // 4. Attitude update  (giống Python)
    // gyro_corr = gyro.clone(); gyro_corr[2] -= bwz
    // ==============================================
    double gyro_corr[3];
    gyro_corr[0] = gyro[0];
    gyro_corr[1] = gyro[1];
    gyro_corr[2] = gyro[2] - bwz;

    update_attitude(gyro_corr, attitude, dt, attitude_pred);
    matrix_cpy(filter->attitude, attitude_pred, 4);

    // ==============================================
    // 5. Correct accelerometer (acc - acc_bias)
    // ==============================================
    double acc_corr[3];
    acc_corr[0] = acc[0] - acc_bias[0];
    acc_corr[1] = acc[1] - acc_bias[1];
    acc_corr[2] = acc[2] - acc_bias[2];

    // ==============================================
    // 6. Rotate acc to ENU (quaternion_rotation)
    // ==============================================
    double acc_enu[3];
    quaternion_rotation(attitude, acc_corr, acc_enu);

    // ==============================================
    // 7. Integrate position (0..2)
    // ==============================================
    x_out[0] = x_prev[0] + dt * x_prev[3] + 0.5 * dt * dt * acc_enu[0];
    x_out[1] = x_prev[1] + dt * x_prev[4] + 0.5 * dt * dt * acc_enu[1];
    x_out[2] = x_prev[2] + dt * x_prev[5] + 0.5 * dt * dt * acc_enu[2];
    // ==============================================
    // 8. Integrate velocity (3..5)
    // ==============================================
    
    x_out[3] = x_prev[3] + dt * acc_enu[0];
    x_out[4] = x_prev[4] + dt * acc_enu[1];
    x_out[5] = x_prev[5] + dt * acc_enu[2];

    double FP[n * n];
    double FPFT[n * n];
    double FT[n * n];
    double M_term[n * n];
    matrix_multiply(F, filter->P, FP, n, n, n);
    matrix_transpose(F, FT, n, n);
    matrix_multiply(FP, FT, FPFT, n, n, n);
    matrix_add(FPFT, filter->Q, M_term, n, n);
    matrix_cpy(filter->M, M_term, n*n);
}
void F_matrix(Filter* filter)
{
    int n = filter->dim_state;
    // Pre-processing
    // --- Extract inputs ---
    double attitude[4];
    for (int i = 0; i < 4; i++) {
        attitude[i] = filter->u[3 + i];
    }
    double gyro[3];
    for (int i = 0; i < 3; i++) {
        gyro[i] = filter->u[7 + i];
    }
    double dt = filter->u[10];
    // --- Biases ---
    double bwz = filter->x[10];
    // --- Corrected gyro for attitude ---
    gyro[2] -= bwz;
    // --- Attitude prediction (for rotation matrix) ---
    double R_be[9];
    get_transformation_matrix(attitude,R_be);

    // --- Position block ---
    // --- w.r.t velocity ---
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            int idx = i * n + (3 + j);   // Phi[i][3+j]
            filter->F[idx] = (i == j) ? dt : 0.0;
        }
    }
    // --- w.r.t accel bias ---
    double facr1 = 0.5*dt*dt;
    double accel_bias[9];
    matrix_factor(R_be,accel_bias,3, 3, -facr1);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            int idx = i * n + (7 + j); 
            filter->F[idx] = accel_bias[i*3+j];
        }
    }
    // --- Velocity block ---
    // --- w.r.t accel bias ---
    double vel_bias[9];
    matrix_factor(R_be,vel_bias,3, 3, -dt);
        
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            int idx = (i+3) * n + (7 + j);   // Phi[i][3+j]
            filter->F[idx] = vel_bias[i*3+j];
        }
    }
    filter->F[6 * n + 10] = -dt; 
    
}

void get_H_gnss(Filter* filter, double* H_out)
{
    int rows = filter->dim_obs_gnss;   // DIM_OBS
    int cols = filter->dim_state;      // DIM_STATE


    H_out[0 * cols + 0] = 1.0;
    H_out[1 * cols + 1] = 1.0;
    H_out[2 * cols + 2] = 1.0; 

    // 3) Set H[6,6] = 1
    H_out[6 * cols + 6] = 1.0;
}

void get_H_odo(Filter* filter, double* H_out){
    int rows = filter->dim_obs_odo;
    int cols = filter->dim_state;
    H_out[3 * cols + 3] = 1.0;
    H_out[4 * cols + 4] = 1.0;
    H_out[5 * cols + 5] = 1.0;
    H_out[6 * cols + 6] = 1.0;
};

void get_H_fus(Filter* filter, double* H_out){
    int rows = filter->dim_obs_odo;
    int cols = filter->dim_state;
    H_out[0 * cols + 0] = 1.0;
    H_out[1 * cols + 1] = 1.0;
    H_out[2 * cols + 2] = 1.0; 
    H_out[3 * cols + 3] = 1.0;
    H_out[4 * cols + 4] = 1.0;
    H_out[5 * cols + 5] = 1.0;
    H_out[6 * cols + 6] = 1.0;
};

void observation(Filter* filter,
    double *H,
    double *innov_out,
    double *obser,
    int flag){
    int dim_state = filter->dim_state;
    
    double y[dim_state];
    matrix_cpy(y, filter->x,dim_state);
    int dim_r;
    if (flag == GNSS) {
        dim_r = filter->dim_obs_gnss;
    }else if (flag == FUS||ODOFUS||FUS) {
        dim_r = filter->dim_obs_gnss;
    }else if (flag == ODO) {
        dim_r = filter->dim_obs_odo;
    } else {
        return;
    }
    
    double y_pre[dim_r];
    matrix_multiply(H, y, y_pre, dim_r, dim_state,1);
    difference_term_to_term(obser, y_pre, innov_out,dim_r);

};



void update_state(Filter* filter,
                  double *H, 
                  double *innov,  
                  double *R,      
                  int dim_r,
                  int k)         
{
    int dim_state = filter->dim_state;

    
    double HT[dim_state * dim_r];         
    double PHT[dim_state * dim_r];          
    double HPHT[dim_r * dim_r];          
    double S[dim_r * dim_r];               
    double S_inv[dim_r * dim_r];       
    double K[dim_state * dim_r]; 
    double x_predict[dim_state];
    matrix_cpy(x_predict, filter->x,dim_state);
    // 1. HT = H^T
    matrix_transpose(H, HT, dim_r, dim_state);

    // 2. PHT = P * H^T
    matrix_multiply(filter->P, HT, PHT, dim_state, dim_state, dim_r);

    // 3. HPHT = H * P * H^T
    matrix_multiply(H, PHT, HPHT, dim_r, dim_state, dim_r);

    // 4. S = HPHT + R
    matrix_add(HPHT, R, S, dim_r, dim_r);

    // 5. S_inv = inverse(S)
    matrix_inverse(S, S_inv, dim_r);

    // 6. K = PHT * S^{-1}
    matrix_multiply(PHT, S_inv, K, dim_state, dim_r, dim_r);

    // 7. Update state: x = x + K * innovation
    double dx[dim_state];
    matrix_multiply(K, innov, dx, dim_state, dim_r, 1);


    matrix_add(filter->x, dx, filter->x, dim_state, 1);
    // 8. Update covariance: P = (I - K*H) * P
    double KH[dim_state * dim_state];
    double I_KH[dim_state * dim_state];
    double*I = eye(dim_state * dim_state);
    matrix_multiply(K, H, KH, dim_state, dim_r, dim_state); // K * H
    difference_term_to_term(I, KH, I_KH,dim_state*dim_state);     // I - K * H
    double newP[dim_state * dim_state];
    matrix_multiply(I_KH, filter->P, newP, dim_state, dim_state, dim_state);
    matrix_cpy(filter->P, newP, dim_state * dim_state);

    double x_xpred[dim_state], x_xpredt[dim_state];
    double process_noise_estimated[dim_state*dim_state]; 
    double newQ[dim_state*dim_state];
    double Q_[dim_state*dim_state];
    double Q_new[dim_state*dim_state];
    double Q_new_[dim_state*dim_state];
    double process_noise[dim_state];

    if (filter->estimate_Q && k >= filter->presteps+ filter->Q_store_size) {
        difference_term_to_term(filter->x, x_predict, x_xpred, dim_state);
        matrix_elementwise_mul(x_xpred, x_xpred, process_noise_estimated, 1, dim_state);
        create_diagonal_matrix(process_noise_estimated,dim_state, newQ);
        double o = 1.0 -filter->alpha_Q;
        matrix_factor(newQ,Q_new_, dim_state, dim_state, o);
        matrix_factor(filter->Q,Q_, dim_state, dim_state, filter->alpha_Q);
        matrix_add(Q_, Q_new_, Q_new, dim_state, dim_state);
        matrix_cpy(filter->Q, Q_new, dim_state*dim_state);
    }

}

void af(Filter* filter,double *x_pred,double *lambda, double *K0, double *innov, double *y_out){
    int n = filter->n;
    int rows = filter->dim_obs_gnss;
    int dim_state = filter->dim_state;
    for (int i = 0; i < dim_state; i++) {
        y_out[i] = x_pred[i];
        for (int j = 0; j < rows; j++) {
            y_out[i] += K0[i * rows + j] * lambda[i] * innov[j]; // + K * innov
        }
    }
}

void update_lambda(SPSAParams *lambda_params, Paramsk *paramsk_plus, Paramsk *paramsk_minus,
    void (*J)(Paramsk *paramsk, double *result, double *H, int flag),
    double init_lr, double init_pr,double *H,int flag){
    double loss_plus; double loss_minus;
    J(paramsk_plus, &loss_plus,H,flag);
    J(paramsk_minus, &loss_minus,H,flag);
    SPSA_step(loss_plus, loss_minus, lambda_params, init_lr, init_pr);
};

void J(Paramsk *paramsk, double *result, double *H, int flag){
    double *z = NULL;
    if (flag == ODO) {
        z = paramsk->measurements_odo;
    } else if (flag == GNSS) {
        z = paramsk->measurements_gnss;
    }else if (flag == FUS) {
        z = paramsk->measurements_fus;}

    double y[paramsk->dim_observation];
    matrix_cpy(y, paramsk->x_pre, paramsk->dim_state);
    double y_pre[paramsk->dim_observation];
    matrix_multiply(H, y, y_pre, paramsk->dim_observation, paramsk->dim_state,1);
    double innov_bis[paramsk->dim_observation];
    difference_term_to_term(z, y_pre, innov_bis, paramsk->dim_observation);
    *result = norm_vec(innov_bis, paramsk->dim_observation) * norm_vec(innov_bis, paramsk->dim_observation);
}

void perturbation(Filter *filter, double *x_pred, SPSAParams* lambda_params,
    double *innov, double *K0, double *x_plus_out, double *x_minus_out){
    int dim_state = filter->dim_state;
    double param_plus[dim_state], param_minus[dim_state];
    perturb(lambda_params, param_minus, param_plus);
    af(filter, x_pred,param_plus,K0, innov, x_plus_out);
    af(filter, x_pred,param_minus,K0, innov, x_minus_out);
}
