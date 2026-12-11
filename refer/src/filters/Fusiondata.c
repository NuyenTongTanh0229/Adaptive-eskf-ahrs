
#include "filters.h"

float membership_function(float q) {
    if (q <= 6.251389f) {
        return 1.0f;
    } else if (q > 6.251389f && q <= 11.344867f) {
        return (11.344867f - q) / (11.344867f - 6.251389f);
    } else {
        return 1.0f;
    }
}

void contextual_fusion(Filter* filter, double *x_pred, 
    double **innov_gnss_list, double **innov_odo_list,double **innov_fus_list, double *H_gnss, double *H_odo, 
    int k,double deltat, double **gnss_noises,
    SPSAParams* lambda_params_odo,
    SPSAParams* lambda_params_gnss,
    SPSAParams* lambda_params_odofus,
    SPSAParams* lambda_params_gnssfus){
    int n = filter->n;
    int rows = filter->dim_obs_gnss;
    int dim_state = filter->dim_state;
    int dim_r = filter->dim_obs_gnss;
    double H_odoT[dim_state * dim_r]; // Transpose of H
    matrix_transpose(H_odo, H_odoT, dim_r, dim_state);
    double H_gnssT[dim_state * dim_r]; // Transpose of H
    matrix_transpose(H_gnss, H_gnssT, dim_r, dim_state);
    double *P_prev = filter->M;
    

    double P_inv[dim_state * dim_state];
    matrix_inverse(P_prev, P_inv, dim_state);
    double *innov_gnss = innov_gnss_list[k];
    double *innov_odo = innov_odo_list[k];
    double *innov_fus = innov_fus_list[k];

    double gnss_pos_threshold = filter->gnss_pos_threshold;
    if (filter->check_gnss_innovation && k > 3) {
        clip(innov_gnss, n, -gnss_pos_threshold,gnss_pos_threshold);
        clip(innov_fus, n, -gnss_pos_threshold,gnss_pos_threshold);
    }
    double x_gnss[dim_state];
    double x_odo[dim_state];
    double x_fus_odo[dim_state];
    double x_fus_gnss[dim_state];
    double x_fus[dim_state];
    double x_odo_gnss[dim_state];
    // ***********GNSS**************
    double R_gnss_inv[dim_r * dim_r];
    double P_gnss_inv[dim_state * dim_state];
    double P_gnss[dim_state * dim_state];
    double K_gnss[dim_state * dim_r];
    matrix_inverse(filter->R_GNSS, R_gnss_inv, dim_r);
    double temp1[dim_state * dim_r]; 
    double temp1_[dim_state * dim_state]; 
    matrix_multiply(H_gnssT, R_gnss_inv, temp1, dim_state, dim_r, dim_r); 
    matrix_multiply(temp1, H_gnss, temp1_, dim_state, dim_r, dim_state); 
    matrix_add(P_inv, temp1_, P_gnss_inv, dim_state, dim_state);
    matrix_inverse(P_gnss_inv, P_gnss, dim_state);
    double temp2[dim_state * dim_r];
    matrix_multiply(P_gnss, H_gnssT, temp2, dim_state, dim_state, dim_r);  
    matrix_multiply(temp2, R_gnss_inv, K_gnss, dim_state, dim_r, dim_r);
    double temp3[dim_state];

    matrix_multiply(K_gnss, innov_gnss, temp3, dim_state, dim_r,1);
    // ***********odo**************
    double R_odo_inv[dim_r * dim_r];
    double P_odo_inv[dim_state * dim_state];
    double P_odo[dim_state * dim_state];
    double K_odo[dim_state * dim_r];
    matrix_inverse(filter->R_ODO, R_odo_inv, dim_r);
    double temp4[dim_state * dim_r]; 
    double temp4_[dim_state * dim_state]; 
    matrix_multiply(H_odoT, R_odo_inv, temp4, dim_state, dim_r, dim_r); 
    matrix_multiply(temp4, H_odo, temp4_, dim_state, dim_r, dim_state);
    matrix_add(P_inv, temp4_, P_odo_inv, dim_state, dim_state);
    matrix_inverse(P_odo_inv, P_odo, dim_state);
    double temp5[dim_state * dim_state];
    matrix_multiply(P_odo, H_odoT, temp5, dim_state, dim_state, dim_r);   
    matrix_multiply(temp5, R_odo_inv, K_odo, dim_state, dim_r, dim_r);    
    double temp6[dim_state];
    matrix_multiply(K_odo, innov_odo, temp6, dim_state, dim_r,1);
    // ***********Fushion**************
    double P_gnss_odo_inv[dim_state * dim_state];
    double P_gnss_odo[dim_state * dim_state];
    double K_gnss_fus[dim_state * dim_r];
    double K_odo_fus[dim_state * dim_r];
    double temp7[dim_state * dim_state];
    matrix_add(temp1_, temp4_, temp7, dim_state, dim_state);
    matrix_add(P_inv, temp7, P_gnss_odo_inv, dim_state, dim_state);
    matrix_inverse(P_gnss_odo_inv, P_gnss_odo, dim_state);
    matrix_multiply(P_gnss_odo, temp1, K_gnss_fus, dim_state, dim_state, dim_r); 
    matrix_multiply(P_gnss_odo, temp4, K_odo_fus, dim_state, dim_state, dim_r);
    double S_gnss[dim_r * dim_r];
    double S_odo[dim_r * dim_r];

    if (filter->Apply_KF){
        matrix_add(x_pred, temp3, x_gnss, dim_state, 1);
        matrix_add(x_pred, temp6, x_odo, dim_state, 1);
        matrix_multiply(K_odo_fus, innov_odo, x_fus_odo, dim_state, dim_r,1);
        matrix_multiply(K_gnss_fus, innov_gnss, x_fus_gnss, dim_state, dim_r,1);
        matrix_add(x_fus_gnss, x_fus_odo, x_odo_gnss, dim_state, 1);
        matrix_add(x_pred, x_odo_gnss, x_fus, dim_state, 1);
        // S_gnss
        double temp8[dim_state * dim_r];
        matrix_multiply(H_gnss, P_prev, temp8, dim_r, dim_state, dim_state);  
        matrix_multiply(temp8, H_gnssT, S_gnss, dim_r, dim_state, dim_r); 
        matrix_add(S_gnss, filter->R_GNSS, S_gnss, dim_r, dim_r);
        // S_odo
        double temp9[dim_state * dim_r];
        matrix_multiply(H_odo, P_prev, temp9, dim_r, dim_state, dim_state);  
        matrix_multiply(temp9, H_odoT, S_odo, dim_r, dim_state, dim_r); 
        matrix_add(S_odo, filter->R_ODO, S_odo, dim_r, dim_r);
    }else if (!filter->Apply_KF){
        matrix_cpy(filter->k_gnss, K_gnss, dim_state*dim_r);
        matrix_cpy(filter->k_odo, K_odo, dim_state*dim_r);
        matrix_cpy(filter->k_odofus, K_odo_fus, dim_state*dim_r);
        matrix_cpy(filter->k_gnssfus, K_gnss_fus, dim_state*dim_r);
        af(filter, x_pred,lambda_params_odo->param,filter->k_odo, innov_odo, x_odo);
        af(filter, x_pred,lambda_params_gnss->param,filter->k_gnss, innov_gnss, x_gnss);
        af(filter, x_pred,lambda_params_odofus->param,filter->k_odofus, innov_fus, x_fus_odo);
        af(filter, x_pred,lambda_params_gnssfus->param,filter->k_gnssfus, innov_fus, x_fus_gnss);
        matrix_add(x_fus_odo, x_fus_gnss, x_odo_gnss, dim_state, 1);
        difference_term_to_term(x_odo_gnss, x_pred, x_fus, dim_state);

        double S_sum_gnss_step[dim_r*dim_r];
        double S_sum_odo_step[dim_r*dim_r];
        double *S_sum_odo = zeros(dim_r*dim_r);
        double *S_sum_gnss = zeros(dim_r*dim_r);
        double *S_add = eye(dim_r*dim_r);
        matrix_factor(S_add,S_add, dim_r, dim_r, 1e-6);
        for ( int m = k-10; m < k; m++) {
            matrix_multiply(innov_gnss_list[m], innov_gnss_list[m], S_sum_gnss_step, dim_r, 1, dim_r); 
            matrix_multiply(innov_odo_list[m], innov_odo_list[m], S_sum_odo_step, dim_r, 1, dim_r); 
            matrix_add(S_sum_odo,S_sum_odo_step, S_sum_odo, dim_r, dim_r);
            matrix_add(S_sum_gnss,S_sum_gnss_step, S_sum_gnss, dim_r, dim_r);
        }
        matrix_factor(S_sum_gnss,S_sum_gnss, dim_r, dim_r, (1.0/filter->innovations_K));
        matrix_factor(S_sum_odo,S_sum_odo, dim_r, dim_r, (1.0/filter->innovations_K));
        matrix_add(S_sum_gnss,S_add,S_gnss, dim_r, dim_r);
        matrix_add(S_sum_odo,S_add, S_odo, dim_r, dim_r);
    }

    double S_odo_inv[dim_r * dim_r];
    double S_gnss_inv[dim_r * dim_r];
    matrix_inverse(S_gnss, S_gnss_inv, dim_r);
    matrix_inverse(S_odo, S_odo_inv, dim_r);
    double beta_gnss,beta_odo,beta_fus,beta0; 
    double q_gnss[1];
    double q_odo[1];
    double temp10[dim_r];
    matrix_multiply(innov_gnss, S_gnss_inv, temp10, 1, dim_r,dim_r);
    matrix_multiply(temp10, innov_gnss, q_gnss, 1, dim_r,1);
    double temp11[dim_r];
    matrix_multiply(innov_odo, S_odo_inv, temp11, 1, dim_r,dim_r);
    matrix_multiply(temp11, innov_odo, q_odo, 1, dim_r,1);
    bool cond_gnssnoise = false;
    if (k < 3) {
        beta0 = 0.0;
        beta_gnss = 1.0;
        beta_odo = 0.0;
        beta_fus = 0.0;
    } else {
        double odo1 = membership_function(q_odo[0]);
        double gnss1 = membership_function(q_gnss[0]);
        beta_gnss  = gnss1*(1-odo1);
        beta_odo   = odo1*(1-gnss1);
        beta_fus = odo1*gnss1;
        beta0 = 1 - beta_gnss - beta_odo - beta_fus;
        double gnss_noise[dim_r];
        double mean[dim_r];
        double std[dim_r];

        if (filter->check_gnss_noise){
            get_diagonal(filter->R_GNSS, dim_r, gnss_noise);
            if (k > filter->presteps && k < filter->presteps + filter->R_store_size){
                int idx = ((int)(k - filter->presteps-1)) % (int)(filter->R_store_size);
                for (int i = 0; i < dim_r; i++) {
                    gnss_noises[idx][i] = gnss_noise[i];
                }
            }
            else if (k >= filter->presteps + filter->R_store_size){
                int n;
                if (k > filter->presteps + filter->R_store_size){
                    n = filter->R_store_size;
                }else{
                    n = filter->R_store_size-1;
                }
                for (int j = 0; j < dim_r; j++) {
                    mean[j] = 0;
                    for (int i = 0; i < n; i++) {
                        mean[j] += gnss_noises[i][j];
                    }
                    mean[j] /= (n);
                }
                for (int j = 0; j < dim_r; j++) {
                    std[j] = 0;
                    for (int i = 0; i < n; i++) {
                        std[j] += pow(gnss_noises[i][j] - mean[j], 2);
                    }
                    std[j] = sqrt(std[j] / (n-1))+ 1e-6;
                }
                for (int i = 0; i < dim_r; i++) {
                    if (gnss_noise[i] > mean[i] + filter->gnss_noise_threshold * std[i] || 
                        gnss_noise[i] < mean[i] - filter->gnss_noise_threshold * std[i]) {
                        cond_gnssnoise = true;
                        break;  
                    }
                }
                if (cond_gnssnoise && (beta_fus > 0 || beta_gnss > 0)) {
                    double diff = 0.0;
                    for (int i = 0; i < dim_r; i++) {
                        double delta = mean[i] - gnss_noise[i];
                        diff += delta * delta;
                    }
                    diff = sqrt(diff);
                    double factor = (1 - (beta_odo)) * (1 - exp(-diff / filter->gnss_noise_tau));
                    beta0 = 0;
                    beta_gnss = 0;
                    beta_odo += factor;
                    beta_fus = 1 - (beta_odo);
                }else{
                    if (k == filter->presteps + filter->R_store_size){
                        for (int j = 0; j < dim_r; j++) {
                            gnss_noises[filter->R_store_size-1][j] = gnss_noise[j];
                        }
                    }else if (k > filter->presteps + filter->R_store_size){               
                        for (int i = 0; i < filter->R_store_size - 1; i++) {
                            for (int j = 0; j < filter->dim_obs_gnss; j++) {
                                gnss_noises[i][j] = gnss_noises[i + 1][j];
                            }
                        }
                        for (int j = 0; j < dim_r; j++) {
                            gnss_noises[filter->R_store_size-1][j] = gnss_noise[j];
                        }
                    }
                }
            }  
        }
    }

    double x_estimate[dim_state];
    double bx_pred[dim_state];
    double bx_odo[dim_state];
    double bx_gnss[dim_state];
    double bx_fus[dim_state];
    matrix_factor(x_pred,bx_pred, dim_state, 1, beta0);
    matrix_factor(x_odo,bx_odo, dim_state, 1, beta_odo);
    matrix_factor(x_gnss,bx_gnss, dim_state, 1, beta_gnss);
    matrix_factor(x_fus,bx_fus, dim_state, 1, beta_fus);
    matrix_add(bx_pred, bx_odo, x_estimate, dim_state, 1);
    matrix_add(x_estimate, bx_gnss, x_estimate, dim_state, 1);
    matrix_add(x_estimate, bx_fus, x_estimate, dim_state, 1);
    
    if (filter->Apply_KF){
        double xx_gnss[dim_state];  
        double xx_odo[dim_state];  
        double xx_fus[dim_state];
        difference_term_to_term(x_estimate, x_gnss, xx_gnss, dim_state);
        difference_term_to_term(x_estimate, x_odo, xx_odo, dim_state);
        difference_term_to_term(x_estimate, x_fus, xx_fus, dim_state);
        double xx_gnss_[1];  
        double xx_odo_[1];  
        double xx_fus_[1];
        matrix_multiply(xx_gnss, xx_gnss, xx_gnss_, 1, dim_state, 1);
        matrix_multiply(xx_odo, xx_odo, xx_odo_, 1, dim_state, 1);
        matrix_multiply(xx_fus, xx_fus, xx_fus_, 1, dim_state, 1);
        matrix_factor_plus(P_gnss, dim_state, dim_state, xx_gnss_[0] );
        matrix_factor_plus(P_odo, dim_state, dim_state,  xx_odo_[0]);
        matrix_factor_plus(P_gnss_odo, dim_state, dim_state, xx_fus_[0]);
        double Pgnss[dim_state*dim_state];  
        double Podo[dim_state*dim_state];  
        double Pfus[dim_state*dim_state];
        double P_0[dim_state*dim_state];
        matrix_factor(P_gnss,Pgnss, dim_state, dim_state, beta_gnss);
        matrix_factor(P_odo,Podo, dim_state, dim_state, beta_odo);
        matrix_factor(P_gnss_odo,Pfus, dim_state, dim_state, beta_fus);
        matrix_factor(P_prev,P_0, dim_state, dim_state, beta0);
        double P_new[dim_state*dim_state];
        matrix_add(Pgnss, Podo, P_new, dim_state, dim_state);
        matrix_add(P_new, Pfus, P_new, dim_state, dim_state);
        matrix_add(P_new, P_0, P_new, dim_state, dim_state);
        matrix_cpy(filter->P, P_new, dim_state*dim_state);
        
    }

    double x_xpred[dim_state], x_xpredt[dim_state];
    double process_noise_estimated[dim_state*dim_state]; 
    double newQ[dim_state*dim_state];
    double Q_[dim_state*dim_state];
    double Q_new[dim_state*dim_state];
    double Q_new_[dim_state*dim_state];
    double process_noise[dim_state];
    if (filter->estimate_Q && k >= filter->presteps+ filter->Q_store_size) {
        difference_term_to_term(x_estimate, x_pred, x_xpred, dim_state);
        matrix_elementwise_mul(x_xpred, x_xpred, process_noise_estimated, 1, dim_state);
        create_diagonal_matrix(process_noise_estimated,dim_state, newQ);
        double o = 1.0 -filter->alpha_Q;
        matrix_factor(newQ,Q_new_, dim_state, dim_state, o);
        matrix_factor(filter->Q,Q_, dim_state, dim_state, filter->alpha_Q);
        matrix_add(Q_, Q_new_, Q_new, dim_state, dim_state);
        matrix_cpy(filter->Q, Q_new, dim_state*dim_state);
    }


    if (k==filter->N_KF){
        filter->Apply_KF = false;

    }
    else if (cond_gnssnoise && !filter->Apply_KF){
        filter->Apply_KF = true;
        filter->KF_index = 0;
    }
    if (filter->Apply_KF && filter->KF_index >= filter->KF_iterations && k >=filter->N_KF){
        filter->Apply_KF = false;
        filter->KF_index = 0;
        matrix_cpy(filter->k_gnss, K_gnss, dim_state*dim_r);
        matrix_cpy(filter->k_odo, K_odo, dim_state*dim_r);
        matrix_cpy(filter->k_odofus, K_odo_fus, dim_state*dim_r);
        matrix_cpy(filter->k_gnssfus, K_gnss_fus, dim_state*dim_r);
 
    }else if (filter->Apply_KF && k >=filter->N_KF){
        filter->KF_index += 1;
    }
    matrix_cpy(filter->x, x_estimate, dim_state);
    

};

void filter_fus(Filter* filter,Paramsk *paramsk,Results *results, double **perturbations_gnss,double **perturbations_odo, 
    double **perturbations_odofus,double **perturbations_gnssfus,double deltat,int k_af, int k,
    SPSAParams* lambda_params_odo,SPSAParams* lambda_params_gnss,SPSAParams* lambda_params_odofus,SPSAParams* lambda_params_gnssfus,
    double **gnss_noises){
        double innov_gnss[filter->dim_obs_gnss];
        double innov_fus[filter->dim_obs_gnss];
        double innov_odo[filter->dim_obs_odo];
        observation(filter, paramsk->H_odo, innov_odo,paramsk->measurements_odo,ODO);
        observation(filter, paramsk->H_gnss, innov_gnss,paramsk->measurements_gnss,GNSS);
        observation(filter, paramsk->H_fus, innov_fus,paramsk->measurements_fus,FUS);
        double *observation_gnss = paramsk->measurements_gnss;
        double *observation_odo = paramsk->measurements_odo;
        double *observation_fus = paramsk->measurements_fus;
        if (!filter->Apply_KF) {
            //======================= GNSS =======================
            double x_plus_gnss[filter->dim_state], x_minus_gnss[filter->dim_state];
            matrix_cpy(x_plus_gnss, &perturbations_gnss[k_af-1][0], filter->dim_state);

            matrix_cpy(x_minus_gnss, &perturbations_gnss[k_af-1][filter->dim_state], filter->dim_state);
            double x_plus_pred_gnss[filter->dim_state], x_minus_pred_gnss[filter->dim_state];
            Paramsk paramsk_plus_gnss, paramsk_minus_gnss;
            prepare_paramsk_pair(filter,x_plus_gnss, x_minus_gnss, filter->dim_state, filter->dim_obs_gnss, filter->n, x_plus_pred_gnss, x_minus_pred_gnss,
                observation_gnss, observation_odo, observation_fus,&paramsk_plus_gnss, &paramsk_minus_gnss);
            update_lambda(lambda_params_gnss, &paramsk_plus_gnss, &paramsk_minus_gnss, J, filter->spsa_a, filter->spsa_c,paramsk->H_gnss, GNSS);

            //======================= ODO =======================
            double x_plus_odo[filter->dim_state], x_minus_odo[filter->dim_state];
            matrix_cpy(x_plus_odo, &perturbations_odo[k_af-1][0], filter->dim_state);
            matrix_cpy(x_minus_odo, &perturbations_odo[k_af-1][filter->dim_state], filter->dim_state);
            double x_plus_pred_odo[filter->dim_state], x_minus_pred_odo[filter->dim_state];
            Paramsk paramsk_plus_odo, paramsk_minus_odo;
            prepare_paramsk_pair(filter,x_plus_odo, x_minus_odo, filter->dim_state, filter->dim_obs_odo, filter->n, x_plus_pred_odo, x_minus_pred_odo,
                 observation_gnss, observation_odo, observation_fus,&paramsk_plus_odo, &paramsk_minus_odo);
            update_lambda(lambda_params_odo, &paramsk_plus_odo, &paramsk_minus_odo, J, filter->spsa_a, filter->spsa_c,paramsk->H_odo, ODO);
            //======================= ODOFUS =======================
            double x_plus_odofus[filter->dim_state], x_minus_odofus[filter->dim_state];
            matrix_cpy(x_plus_odofus, &perturbations_odofus[k_af-1][0], filter->dim_state);
            matrix_cpy(x_minus_odofus, &perturbations_odofus[k_af-1][filter->dim_state], filter->dim_state);
            double x_plus_pred_odofus[filter->dim_state], x_minus_pred_odofus[filter->dim_state];
            Paramsk paramsk_plus_odofus, paramsk_minus_odofus;
            prepare_paramsk_pair(filter,x_plus_odofus, x_minus_odofus, filter->dim_state, filter->dim_obs_odo, filter->n, x_plus_pred_odofus, x_minus_pred_odofus,
                 observation_gnss, observation_odo, observation_fus,&paramsk_plus_odofus, &paramsk_minus_odofus);
            update_lambda(lambda_params_odofus, &paramsk_plus_odofus, &paramsk_minus_odofus, J,filter->spsa_a, filter->spsa_c,paramsk->H_fus, FUS);
            //======================= GNSSFUS =======================
            double x_plus_gnssfus[filter->dim_state], x_minus_gnssfus[filter->dim_state];
            matrix_cpy(x_plus_gnssfus, &perturbations_gnssfus[k_af-1][0], filter->dim_state);
            matrix_cpy(x_minus_gnssfus, &perturbations_gnssfus[k_af-1][filter->dim_state], filter->dim_state);
            double x_plus_pred_gnssfus[filter->dim_state], x_minus_pred_gnssfus[filter->dim_state];
            Paramsk paramsk_plus_gnssfus, paramsk_minus_gnssfus;
            prepare_paramsk_pair(filter,x_plus_gnssfus, x_minus_gnssfus, filter->dim_state, filter->dim_obs_odo, filter->n, x_plus_pred_gnssfus, x_minus_pred_gnssfus,
                 observation_gnss, observation_odo, observation_fus,&paramsk_plus_gnssfus, &paramsk_minus_gnssfus);
            update_lambda(lambda_params_gnssfus, &paramsk_plus_gnssfus, &paramsk_minus_gnssfus, J, filter->spsa_a, filter->spsa_c,paramsk->H_fus, FUS);

        }
        contextual_fusion(filter, paramsk->x_pre, results->innovs_gnss ,results->innovs_odo,results->innovs_fus, paramsk->H_gnss,paramsk->H_odo,k,deltat,gnss_noises,
            lambda_params_odo, lambda_params_gnss, lambda_params_odofus, lambda_params_gnssfus);
        if (!filter->Apply_KF) {
            // ################ GNSS #################################
            double newx_plus_gnss[filter->dim_state], newx_minus_gnss[filter->dim_state];
            perturbation(filter, paramsk->x_pre, lambda_params_gnss, innov_gnss, filter->k_gnss, newx_plus_gnss, newx_minus_gnss);
            matrix_cpy(&perturbations_gnss[k_af][0],newx_plus_gnss , filter->dim_state);
            matrix_cpy(&perturbations_gnss[k_af][filter->dim_state],newx_minus_gnss , filter->dim_state);
            // ################ ODO ##################################
            double newx_plus_odo[filter->dim_state], newx_minus_odo[filter->dim_state];
            perturbation(filter, paramsk->x_pre, lambda_params_odo, innov_odo, filter->k_odo, newx_plus_odo, newx_minus_odo);
            matrix_cpy(&perturbations_odo[k_af][0],newx_plus_odo, filter->dim_state);
            matrix_cpy(&perturbations_odo[k_af][filter->dim_state], newx_minus_odo, filter->dim_state);
            // ################ ODOFUS ################################
            double newx_plus_odofus[filter->dim_state], newx_minus_odofus[filter->dim_state];
            perturbation(filter, paramsk->x_pre, lambda_params_odofus, innov_fus, filter->k_odofus, newx_plus_odofus, newx_minus_odofus);

            matrix_cpy(&perturbations_odofus[k_af][0],newx_plus_odofus , filter->dim_state);
            matrix_cpy(&perturbations_odofus[k_af][filter->dim_state],newx_minus_odofus , filter->dim_state);
           // ################ GNSSFUS #################################
            double newx_plus_gnssfus[filter->dim_state], newx_minus_gnssfus[filter->dim_state];
            perturbation(filter, paramsk->x_pre, lambda_params_gnssfus, innov_fus, filter->k_gnssfus , newx_plus_gnssfus, newx_minus_gnssfus);
            matrix_cpy(&perturbations_gnssfus[k_af][0],newx_plus_gnssfus , filter->dim_state);
            matrix_cpy(&perturbations_gnssfus[k_af][filter->dim_state],newx_minus_gnssfus, filter->dim_state);

        }

}