#ifndef FUSION_CALIBRATION_FILE_H
#define FUSION_CALIBRATION_FILE_H
#include "fusion_pipeline.h"
typedef struct {
    fusion_calibration_t last;
    double elapsed;
    bool saved_this_run;
} fusion_calibration_file_t;
/* Missing file is normal (0); valid seeds restored (1); invalid/I/O error (-1).
 * Errors leave ctx unchanged. This adapter owns no memory or file handles. */
int fusion_calibration_file_load(const char *path, fusion_context_t *ctx);
/* Call after each successful sample. First qualified estimate is saved once,
 * then significant changes at most every 30 seconds of sample time.
 * Returns 1 when saved, 0 when unchanged/unqualified, -1 on write failure. */
int fusion_calibration_file_update(const char *path, fusion_calibration_file_t *store,
                                  const fusion_context_t *ctx, float dt);
#endif
