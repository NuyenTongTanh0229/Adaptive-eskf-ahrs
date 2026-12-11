#ifndef FUSION_OPTIONS_H
#define FUSION_OPTIONS_H
#include <stdbool.h>
#include <stddef.h>
typedef enum { FUSION_FRAME_ENU=0, FUSION_FRAME_NED=1 } FusionFrame;
typedef enum { FUSION_DOF_6=6, FUSION_DOF_9=9 } FusionDof;

typedef struct {
    float mag_ref_tau;
    float sensor_tau;
    float rest_min_time;
    float bias_forgetting_time;
    float rest_window_duration;
    float mag_new_time;
    float mag_max_reject_time;
    float mag_clean_time;
    float bias_sigma_rest;
    /* Initial variances without saved state, also lower bounds during learning. */
    float gyro_floor;
    float accel_floor;
    float mag_floor;
    float mag_new_min_gyro;
    float bias_process_sigma;
    float mag_norm_threshold;
    float mag_dip_threshold;
} AdaptiveNoiseParams;
typedef struct {
    float stable_duration;
    float mag_norm_rel_tolerance;
    float sigma_init;
} GyroBiasInitParams;

typedef struct {
    float gravity_observation_tau; /* s; zero selects raw gravity observations */
    float init_P;
    float heading_tilt_noise_scale; /* extra tilt-variance margin in heading R */
} EskfParams;
typedef struct {
    FusionFrame frame; /* Output world frame; sensor inputs remain in body axes. */
    FusionDof dof; /* 6: accel/gyro only; 9: accel/gyro/mag when available. */
    AdaptiveNoiseParams adaptive;
    GyroBiasInitParams bias;
    EskfParams eskf;
} fusion_options_t;
/* Only runtime-configurable parameters are stored here. Fixed constants are
 * defined in filter.h and used directly by the filter. */
void options_default(fusion_options_t *options);
const char *options_validate(const fusion_options_t *options);
#endif
