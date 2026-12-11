#ifndef FUSION_PIPELINE_H
#define FUSION_PIPELINE_H
#include "filter.h"
#include "fusion_calibration.h"
typedef struct {
    float accel_g[3];
    float gyro_rad_s[3];
    float mag_body[3]; /* Ignored in 6-axis mode; zero when unavailable in 9-axis. */
    float dt_s;
    bool mag_fresh;
} fusion_sample_t;
typedef struct {
    float quaternion[4]; /* [w,x,y,z], body to options.frame (ENU or NED) */
    float gyro_bias[3]; /* rad/s */
    bool heading_used;
    bool rest_detected;
    bool gyro_bias_initialized;
} fusion_result_t;
struct fusion_context { Filter filter; };
/* Init/reset uses explicit options; no allocation, file I/O, or sensor access.
 * NULL options selects firmware defaults. Invalid options leave ctx unchanged. */
int fusion_context_init(fusion_context_t *ctx, const fusion_options_t *options);
int fusion_context_reset(fusion_context_t *ctx);
/* Executes exactly one filter_step. Invalid sensor inputs leave context and
 * result unchanged. Later numerical failures leave result unchanged but may
 * advance the core's state; callers can reset/restore after such a failure. */
bool fusion_process(fusion_context_t *ctx, const fusion_sample_t *sample,
                    fusion_result_t *result);
#endif
