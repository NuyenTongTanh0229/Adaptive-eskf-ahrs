#ifndef EMBEDDED_FUSION_TASK_H
#define EMBEDDED_FUSION_TASK_H
#include "fusion.h"
/* Driver callback returns one calibrated body-frame sample with measured dt.
 * False means no new sample; the filter is not advanced. User owns all state. */
typedef bool (*fusion_read_sample_fn)(void *user, fusion_sample_t *sample);
typedef void (*fusion_publish_fn)(void *user, const fusion_result_t *result);
typedef struct {
    fusion_context_t context;
    fusion_read_sample_fn read_sample;
    fusion_publish_fn publish;
    void *user;
} fusion_task_t;
typedef enum {
    FUSION_TASK_ERROR=-1, FUSION_TASK_IDLE=0, FUSION_TASK_UPDATED=1
} fusion_task_status_t;
int fusion_task_init(fusion_task_t *task, const fusion_options_t *options,
                     fusion_read_sample_fn read_sample,
                     fusion_publish_fn publish, void *user);
fusion_task_status_t fusion_task_poll(fusion_task_t *task);
#endif
