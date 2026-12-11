#include "run.h"
#include "filters.h"


void upadate_attitude_from_yaw(Filter *filter){
    double euler[3];
    get_euler_angles(filter->attitude,euler);
    double yaw_estimated = filter->x[6];
    double yaw_diff = yaw_estimated - euler[2];
    double dq_yaw[4];
    double half_yaw = yaw_diff * 0.5;
    dq_yaw[0] = cos(half_yaw);
    dq_yaw[1] = 0.0;
    dq_yaw[2] = 0.0;
    dq_yaw[3] = sin(half_yaw);
    double attitude_update[4];
    quaternion_product(dq_yaw, filter->attitude,attitude_update);
    matrix_cpy(filter->attitude, attitude_update, 4);

};
void FilterEstimator(
    Filter *filter,
    SensorDataList list,
    Results *results,
    int count,
    const char *Method,
    const char *Trajectory
){
    
    double **gnss_noises = (double**)malloc(filter->R_store_size * sizeof(double*));
    for (int i = 0; i < filter->R_store_size; i++) {
        gnss_noises[i] = (double*)malloc(filter->dim_obs_gnss * sizeof(double));
    }
    
    filter->u[10] = 0.01;
    filter->u[6] = 1.0;
    for (int i = 0; i < filter->Q_len; i++) {
        filter->Q[i * filter->dim_state + i] = filter->Q_diag[i];
    }
    
    double innov_gnss[filter->dim_obs_gnss];
    double innov_fus[filter->dim_obs_gnss];
    double innov_odo[filter->dim_obs_odo];
    double *x_pred = zeros(filter->dim_state);
    double *H_gnss = zeros(filter->dim_obs_gnss*filter->dim_state);
    double *H_fus = zeros(filter->dim_obs_gnss*filter->dim_state);
    double *H_odo = zeros(filter->dim_obs_odo*filter->dim_state);

    double perturbations_gnss[count][2*filter->dim_state];
    double perturbations_odo[count][2*filter->dim_state];
    double perturbations_odofus[count][2*filter->dim_state];
    double perturbations_gnssfus[count][2*filter->dim_state];
    double **perturbations_gnss_ptr = malloc(count * sizeof(double *));
    double **perturbations_odo_ptr = malloc(count * sizeof(double *));
    double **perturbations_odofus_ptr = malloc(count * sizeof(double *));
    double **perturbations_gnssfus_ptr = malloc(count * sizeof(double *));
    int k_af = 0;
    for (int i = 0; i < count; i++) {
        perturbations_gnss_ptr[i] = perturbations_gnss[i];
        perturbations_odo_ptr[i] = perturbations_odo[i];
        perturbations_odofus_ptr[i] = perturbations_odofus[i];
        perturbations_gnssfus_ptr[i] = perturbations_gnssfus[i];
    }
    
    double param_lb = filter->spsa_lb, param_ub = filter->spsa_ub;
    double  init_pr = filter->spsa_c , init_lr = filter->spsa_a;
    SPSAParams lambda_params_gnss = init_spsa(filter->dim_state, param_lb, param_ub, init_pr, init_lr);
    SPSAParams lambda_params_odo = init_spsa(filter->dim_state, param_lb, param_ub, init_pr, init_lr);
    SPSAParams lambda_params_gnssfus = init_spsa(filter->dim_state, param_lb, param_ub, init_pr, init_lr);
    SPSAParams lambda_params_odofus = init_spsa(filter->dim_state, param_lb, param_ub, init_pr, init_lr);
    double prev_timestamp = -1.0;
    int i_gnss = 0;
    for (int i = 0; i <= list.size; i++) {
        SensorData *d = &list.items[i];
        double dt = (prev_timestamp < 0.0)
                        ? 0.01
                        : (d->timestamp - prev_timestamp);
        if (d->imu_data != NULL) {
            d->timestamp;
            double gravity=9.80665 ;
            double acc[3];
            double gyro[3];

            process_imu_data(d->imu_data,filter->IMU_ORI, 
                             filter->attitude, gravity,acc,gyro);
            double u[11];            
            u[0] = acc[0];
            u[1] = acc[1];
            u[2] = acc[2];
            u[3] = filter->attitude[0];
            u[4] = filter->attitude[1];
            u[5] = filter->attitude[2];
            u[6] = filter->attitude[3];
            u[7] = gyro[0];
            u[8] = gyro[1];
            u[9] = gyro[2];
            u[10] = dt;
            matrix_cpy(filter->u, u, 11);
            double attitude_pred[3];
            F_matrix(filter);
            predict(filter,x_pred,attitude_pred);
            matrix_cpy(filter->x, x_pred, filter->dim_state);
        
            if (d->gnss_data == NULL) {
                // Consider predicted state as estimated state
                matrix_cpy(filter->x, x_pred, filter->dim_state);
                // Consider predicted attitude as current attitude
                matrix_cpy(filter->attitude, attitude_pred, 4);
                // Update P (Only KF case)
                if (filter->Apply_KF){
                    matrix_cpy(filter->P, filter->M, filter->dim_state*filter->dim_state);
                }
            }
        }
        if (d->gnss_data != NULL && d->odo_data != NULL) {
            
            double z_gnss[filter->dim_obs_gnss];
            double measurement_noise_gnss[49];
            double z_odo[filter->dim_obs_gnss];
            double measurement_noise_odo[49];
            double z_fus[filter->dim_obs_gnss];
           
            process_gnss_data(d->gnss_data,filter->attitude,filter->GNSS_POS,
                              z_gnss,measurement_noise_gnss);
            process_odometry_data(d->odo_data,filter->attitude,0.01, 
                                  filter->dim_obs_odo,z_odo,measurement_noise_odo);
            matrix_add(z_gnss, z_odo,z_fus, filter->dim_obs_gnss, 1);
            z_fus[6] /= 2;

            filter->R_GNSS = measurement_noise_gnss;
            filter->R_ODO = measurement_noise_odo;
            get_H_gnss(filter,H_gnss);
            get_H_odo(filter, H_odo);
            get_H_fus(filter, H_fus);

            Paramsk paramsk = {
                .x_pre = x_pred,
                .measurements_gnss = z_gnss,
                .measurements_odo = z_odo,
                .measurements_fus = z_fus,
                .n = filter->n,
                .dim_state = filter->dim_state,
                .dim_observation = filter->dim_obs_gnss,
                .H_odo = H_odo,
                .H_gnss = H_gnss,
                .H_fus = H_fus,
                .u = filter->u,
            };
            observation(filter, H_gnss, innov_gnss,z_gnss,GNSS);
            observation(filter, H_odo, innov_odo,z_odo,ODO);
            innov_odo[filter->dim_obs_gnss-1] = atan2(sin(innov_odo[filter->dim_obs_gnss-1]), cos(innov_odo[filter->dim_obs_gnss-1]));
            innov_gnss[filter->dim_obs_gnss-1] = atan2(sin(innov_gnss[filter->dim_obs_gnss-1]), cos(innov_gnss[filter->dim_obs_gnss-1]));
            matrix_add(innov_odo,innov_gnss,innov_fus,1,filter->dim_obs_gnss);
            innov_fus[filter->dim_obs_gnss-1] = innov_fus[filter->dim_obs_gnss-1]/2;

            memcpy(results->innovs_gnss[i_gnss], innov_gnss, (filter->dim_obs_gnss) * sizeof(double));
            memcpy(results->innovs_odo[i_gnss], innov_odo, (filter->dim_obs_odo) * sizeof(double));
            memcpy(results->innovs_fus[i_gnss], innov_fus, (filter->dim_obs_gnss) * sizeof(double));
            char save_ori[1028];
            char save_pro[1028];
            if (strcmp(Method, "EKF") == 0){
                contextual_fusion(filter, x_pred, results->innovs_gnss,results->innovs_odo,results->innovs_fus,H_gnss,H_odo,i_gnss,0.1,gnss_noises,&lambda_params_odo,
                &lambda_params_gnss,&lambda_params_odofus,&lambda_params_gnssfus);
                snprintf(save_ori, sizeof(save_ori), "%s/%s/%s", filter->save_path, Trajectory, "ekf_origin.csv");
                snprintf(save_pro, sizeof(save_pro), "%s/%s/%s", filter->save_path, Trajectory, "ekf_projection.csv");
            }else if(strcmp(Method, "AF") == 0){
                filter_fus(filter,&paramsk,results, perturbations_gnss_ptr,perturbations_odo_ptr,perturbations_odofus_ptr,perturbations_gnssfus_ptr,0.1,k_af,i_gnss,
                            &lambda_params_odo,&lambda_params_gnss,&lambda_params_odofus,&lambda_params_gnssfus,gnss_noises);
                snprintf(save_ori, sizeof(save_ori), "%s/%s/%s", filter->save_path, Trajectory, "af_origin.csv");
                snprintf(save_pro, sizeof(save_pro), "%s/%s/%s", filter->save_path, Trajectory, "af_projection.csv");
            }
            
            if (!filter->Apply_KF) {
                k_af++;
            }

            // double euler[3];
            upadate_attitude_from_yaw(filter);
            save_result(filter,save_ori,save_pro,i_gnss, d->timestamp);

        i_gnss++;
        }
        prev_timestamp = d->timestamp;
    }
}