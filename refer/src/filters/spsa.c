#include "filters.h"
#include "utils_math.h"
double update_param(double a, double b, double c, double time){
    return a / (pow(time, b) + c);
};

void generate_delta(double* delta, int numel) {
    for (int i = 0; i < numel; ++i) {
        int sample = rand() % 2; 
        delta[i] = (sample == 1) ? 1.0f : -1.0f;
    }
}
void perturb(SPSAParams* params, double* param_minus, double* param_plus) {

    double pr = params->pr;
    double *delta = params->delta;
    generate_delta(delta, params->size);
    for (int i = 0; i < params->size; i++) {
        param_minus[i] = params->param[i] - (pr * delta[i]);
        param_plus[i] = params->param[i] + (pr * delta[i]);

        // Clip
        if (params->param_lb != NAN) {
            if (param_minus[i] < params->param_lb) param_minus[i] = params->param_lb;
            if (param_plus[i] < params->param_lb) param_plus[i] = params->param_lb;
        }
        if (params->param_ub != NAN) {
            if (param_minus[i] > params->param_ub) param_minus[i] = params->param_ub;
            if (param_plus[i] > params->param_ub) param_plus[i] = params->param_ub;
        }
    }
}


void SPSA_step(
    double loss_plus,
    double loss_minus,
    SPSAParams* lambda_params,
    double init_lr,
    double init_pr
) {

    double ngrad[lambda_params->size];
    lambda_params->time++;

    // Compute and update grad
    for (int i = 0; i < lambda_params->size; i++) {
        ngrad[i] = (loss_plus - loss_minus) / \
            (2 * lambda_params->pr * lambda_params->delta[i]);
    }

    // Normalize grad
    if (NORM_GRAD){
        // double norm = norm_squared(ngrad, lambda_params->size);
        // norm = sqrt(norm);
        // double norm = norm1(ngrad, lambda_params->size);
        // if (norm != 0.0){
        //     matrix_factor(ngrad, 1, lambda_params->size, 1.0 / norm);
        // }
        max_normalisation(ngrad, lambda_params->size);
        // min_max_normalisation(ngrad, lambda_params->size);
        // std_normalisation(ngrad, lambda_params->size);
    }
 
    // Average grad
    if (AVERAGE_GRAD){
        matrix_factor(lambda_params->grad,lambda_params->grad, 1, lambda_params->size, ALPHA_GRAD);
        matrix_factor(ngrad,ngrad, 1, lambda_params->size, 1 - ALPHA_GRAD);
        matrix_add(lambda_params->grad, ngrad, lambda_params->grad, 1, lambda_params->size);
    } else {
        matrix_cpy(lambda_params->grad, ngrad, lambda_params->size);
    }

    // Update param
    double term[lambda_params->size];
    double nlambda[lambda_params->size];
    matrix_cpy(term, lambda_params->grad, lambda_params->size);
    matrix_factor(term,term, 1, lambda_params->size, lambda_params->lr);
    difference_term_to_term(lambda_params->param, term, nlambda, lambda_params->size);
    // lambda_k = lambda_k-1 + factor * (lambda_kpred - lambda_k-1)
    if (AVERAGE_PARAM){
        double term2[lambda_params->size];
        // difference_term_to_term(lambda_params->param, nlambda, term2, lambda_params->size);
        // double factor = 1.0 / (double)lambda_params->time;
        double factor = ALPHA_PARAM;
        matrix_factor(nlambda,nlambda, 1, lambda_params->size, factor);
        matrix_factor(lambda_params->param,lambda_params->param, 1, lambda_params->size,1-factor);
        matrix_add(lambda_params->param, nlambda, lambda_params->param, 1, lambda_params->size);
        // matrix_add(lambda_params->param, term2, lambda_params->param, 1, lambda_params->size);
    } else {
        matrix_cpy(lambda_params->param, nlambda, lambda_params->size);
    }

    // Clip Lambda
    if (lambda_params->param_lb != NAN) {
        for (int i = 0; i < lambda_params->size; i++) {
            if (lambda_params->param[i] < lambda_params->param_lb) lambda_params->param[i] = lambda_params->param_lb;
        }
    }
    if (lambda_params->param_ub != NAN) {
        for (int i = 0; i < lambda_params->size; i++) {
            if (lambda_params->param[i] > lambda_params->param_ub) lambda_params->param[i] = lambda_params->param_ub;
        }
    }

    // Update lr and pr
    lambda_params->lr = update_param(init_lr, 0.3, 10, lambda_params->time);
    lambda_params->pr = update_param(init_pr, 0.6, 10, lambda_params->time);

}

SPSAParams init_spsa(int dim_state, double lb, double ub, double pr, double lr) {
    SPSAParams params = {
        .delta = ones(dim_state),
        .grad = zeros(dim_state),
        .param = ones(dim_state),
        .param_lb = lb,
        .param_ub = ub,
        .pr = pr,
        .lr = lr,
        .time = 0,
        .size = dim_state
    };
    return params;
}

void prepare_paramsk_pair(
    Filter* filter,
    const double* x_plus,
    const double* x_minus,
    int dim_state,
    int dim_observation,
    int n,
    double* x_plus_pred,
    double* x_minus_pred,
    double* observation_gnss,
    double* observation_odo,
    double* observation_fus,
    Paramsk* paramsk_plus,
    Paramsk* paramsk_minus
) {
    double x_stored[dim_state];
    matrix_cpy(x_stored, filter->x, dim_state);

    matrix_cpy(filter->x, x_plus, dim_state);
    double M[dim_state*dim_state];
    predict(filter,x_plus_pred,filter->attitude);
    matrix_cpy(filter->x, x_minus, dim_state);
    predict(filter,x_minus_pred,filter->attitude);
    matrix_cpy(filter->x, x_stored, dim_state);

    *paramsk_plus = (Paramsk){
        .x_pre = x_plus_pred,
        .measurements_gnss = observation_gnss,
        .measurements_odo = observation_odo,
        .measurements_fus = observation_fus,
        .n = n,
        .dim_state = dim_state,
        .dim_observation = dim_observation
    };

    *paramsk_minus = (Paramsk){
        .x_pre = x_minus_pred,
        .measurements_gnss = observation_gnss,
        .measurements_odo = observation_odo,
        .measurements_fus = observation_fus,
        .n = n,
        .dim_state = dim_state,
        .dim_observation = dim_observation
    };
}