#include "fusion_task.h"
int fusion_task_init(fusion_task_t *task, const fusion_options_t *options,
                     fusion_read_sample_fn read_sample,
                     fusion_publish_fn publish, void *user) {
    if (!task || !read_sample) return -1;
    if (fusion_context_init(&task->context,options)) return -1;
    task->read_sample=read_sample;
    task->publish=publish;
    task->user=user;
    return 0;
}
fusion_task_status_t fusion_task_poll(fusion_task_t *task) {
    if (!task || !task->read_sample) return FUSION_TASK_ERROR;
    fusion_sample_t sample={0};
    if (!task->read_sample(task->user,&sample)) return FUSION_TASK_IDLE;
    fusion_result_t result;
    if (!fusion_process(&task->context,&sample,&result)) return FUSION_TASK_ERROR;
    if (task->publish) task->publish(task->user,&result);
    return FUSION_TASK_UPDATED;
}
