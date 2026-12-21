#ifndef VP_SCHEDULER_H
#define VP_SCHEDULER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

typedef void (*vp_task_fn_t)(uint32_t now_us, void *ctx);

typedef struct {
    const char *name;
    vp_task_fn_t fn;
    void *ctx;
    uint32_t period_us;
    uint32_t last_run_us;
    uint32_t run_count;
    uint32_t overrun_count;
    uint32_t max_exec_us;
    bool enabled;
} vp_task_t;

typedef struct {
    vp_task_t tasks[VP_SCHEDULER_MAX_TASKS];
    uint32_t task_count;
    uint32_t total_steps;
} vp_scheduler_t;

void vp_scheduler_init(vp_scheduler_t *sched);

vp_status_t vp_scheduler_register(
    vp_scheduler_t *sched,
    const char *name,
    vp_task_fn_t fn,
    void *ctx,
    uint32_t period_us,
    uint32_t initial_now_us
);

vp_status_t vp_scheduler_set_enabled(vp_scheduler_t *sched, uint32_t task_index, bool enabled);

/* Executes all due tasks once at now_us and updates timing telemetry. */
uint32_t vp_scheduler_step(vp_scheduler_t *sched, uint32_t now_us);

#endif /* VP_SCHEDULER_H */
