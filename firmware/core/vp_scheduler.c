#include "vp_scheduler.h"
#include "vp_hal.h"
#include <string.h>

void vp_scheduler_init(vp_scheduler_t *sched) {
    if (sched == NULL) {
        return;
    }
    memset(sched, 0, sizeof(*sched));
}

vp_status_t vp_scheduler_register(
    vp_scheduler_t *sched,
    const char *name,
    vp_task_fn_t fn,
    void *ctx,
    uint32_t period_us,
    uint32_t initial_now_us
) {
    if (sched == NULL || fn == NULL || period_us == 0U) {
        return VP_ERR_INVALID_ARG;
    }
    if (sched->task_count >= VP_SCHEDULER_MAX_TASKS) {
        return VP_ERR_FULL;
    }

    vp_task_t *task = &sched->tasks[sched->task_count];
    task->name = name;
    task->fn = fn;
    task->ctx = ctx;
    task->period_us = period_us;
    task->last_run_us = initial_now_us;
    task->run_count = 0U;
    task->overrun_count = 0U;
    task->max_exec_us = 0U;
    task->enabled = true;

    sched->task_count++;
    return VP_OK;
}

vp_status_t vp_scheduler_set_enabled(vp_scheduler_t *sched, uint32_t task_index, bool enabled) {
    if (sched == NULL || task_index >= sched->task_count) {
        return VP_ERR_INVALID_ARG;
    }
    sched->tasks[task_index].enabled = enabled;
    return VP_OK;
}

uint32_t vp_scheduler_step(vp_scheduler_t *sched, uint32_t now_us) {
    if (sched == NULL) {
        return 0U;
    }

    uint32_t executed = 0U;
    sched->total_steps++;

    for (uint32_t i = 0U; i < sched->task_count; ++i) {
        vp_task_t *task = &sched->tasks[i];
        if (!task->enabled || task->fn == NULL) {
            continue;
        }

        uint32_t elapsed = now_us - task->last_run_us;
        if (elapsed >= task->period_us) {
            uint32_t start_us = vp_hal_micros();
            task->fn(now_us, task->ctx);
            uint32_t exec_us = vp_hal_micros() - start_us;

            task->run_count++;
            if (exec_us > task->max_exec_us) {
                task->max_exec_us = exec_us;
            }
            if (elapsed >= (task->period_us * 2U) && task->run_count > 1U) {
                task->overrun_count++;
            }

            /* Advance by period_us if within 1 period to prevent drift; resync on large gaps */
            if (elapsed < (task->period_us * 2U)) {
                task->last_run_us += task->period_us;
            } else {
                task->last_run_us = now_us;
            }
            executed++;
        }
    }

    return executed;
}
