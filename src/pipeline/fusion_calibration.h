#ifndef FUSION_CALIBRATION_H
#define FUSION_CALIBRATION_H

#include <stdbool.h>

typedef struct fusion_context fusion_context_t;

/* Learned runtime state, separate from tunable configuration and file I/O. */
typedef struct {
    float gyro_bias[3];
    float gyro_variance[3], accel_variance[3], mag_variance[3];
    float mag_norm, mag_dip;
} fusion_calibration_t;

/* Export only after new qualified learning in this run. Restore only before
 * the first sample; restored values are seeds and never disable learning. */
bool fusion_calibration_export(const fusion_context_t *ctx, fusion_calibration_t *state);
int fusion_calibration_restore(fusion_context_t *ctx, const fusion_calibration_t *state);

#endif
