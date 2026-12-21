#include "vp_test.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_scheduler.h"

typedef struct {
    uint32_t count;
    uint32_t work_us;
} test_work_ctx_t;

static void count_task(uint32_t now_us, void *ctx) {
    (void)now_us;
    uint32_t *counter = (uint32_t *)ctx;
    (*counter)++;
}

static void timed_work_task(uint32_t now_us, void *ctx) {
    (void)now_us;
    test_work_ctx_t *w = (test_work_ctx_t *)ctx;
    w->count++;
    if (w->work_us > 0U) {
        vp_hal_sim_advance_time_us(w->work_us);
    }
}

int main(void) {
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_init());

    vp_scheduler_t sched;
    vp_scheduler_init(&sched);

    uint32_t fast_hits = 0U;
    uint32_t slow_hits = 0U;

    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_scheduler_register(&sched, "bad", NULL, NULL, 1000U, 0U));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_scheduler_register(&sched, "zero", count_task, &fast_hits, 0U, 0U));

    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&sched, "fast_250hz", count_task, &fast_hits, 4000U, 0U));
    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&sched, "slow_50hz", count_task, &slow_hits, 20000U, 0U));

    /* 1. Nominal periodic execution: 100 ms in 1 ms steps */
    for (uint32_t ms = 1U; ms <= 100U; ++ms) {
        vp_hal_sim_advance_time_us(1000U);
        (void)vp_scheduler_step(&sched, vp_hal_micros());
    }
    VP_ASSERT_EQ_INT(25, fast_hits);
    VP_ASSERT_EQ_INT(5, slow_hits);
    VP_ASSERT_EQ_INT(100, sched.total_steps);

    /* 2. Disable slow task and run another 40 ms */
    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_set_enabled(&sched, 1U, false));
    for (uint32_t ms = 1U; ms <= 40U; ++ms) {
        vp_hal_sim_advance_time_us(1000U);
        (void)vp_scheduler_step(&sched, vp_hal_micros());
    }
    VP_ASSERT_EQ_INT(35, fast_hits);
    VP_ASSERT_EQ_INT(5, slow_hits);

    /* 3. Delayed calls (< 2 * period_us): anti-drift advances by period_us without overrun */
    vp_scheduler_t jitter_sched;
    vp_scheduler_init(&jitter_sched);
    uint32_t jitter_hits = 0U;
    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&jitter_sched, "jitter", count_task, &jitter_hits, 4000U, 0U));
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&jitter_sched, 5200U)); /* 1200 us delayed */
    VP_ASSERT_EQ_INT(1, jitter_hits);
    VP_ASSERT_EQ_INT(0, jitter_sched.tasks[0].overrun_count);
    VP_ASSERT_EQ_INT(4000, jitter_sched.tasks[0].last_run_us);
    /* Next step on original 8000 us grid executes even though only 2800 us elapsed since 5200 */
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&jitter_sched, 8000U));
    VP_ASSERT_EQ_INT(2, jitter_hits);
    VP_ASSERT_EQ_INT(8000, jitter_sched.tasks[0].last_run_us);

    /* 4. Missed periods (>= 2 * period_us): increments overrun_count and resyncs to now_us */
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&jitter_sched, 16500U)); /* elapsed 8500 us >= 8000 us */
    VP_ASSERT_EQ_INT(3, jitter_hits);
    VP_ASSERT_EQ_INT(1, jitter_sched.tasks[0].overrun_count);
    VP_ASSERT_EQ_INT(16500, jitter_sched.tasks[0].last_run_us);
    /* Must wait full 4000 us from resynced 16500 us (not burst catch-up ticks) */
    VP_ASSERT_EQ_INT(0, vp_scheduler_step(&jitter_sched, 20499U));
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&jitter_sched, 20500U));
    VP_ASSERT_EQ_INT(4, jitter_hits);

    /* 5. Wraparound safety across UINT32_MAX (nominal + missed-period resync) */
    vp_scheduler_t wrap_sched;
    vp_scheduler_init(&wrap_sched);
    uint32_t wrap_hits = 0U;
    uint32_t start = 0xFFFFFC18U; /* 1000 us before wrap */
    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&wrap_sched, "wrap", count_task, &wrap_hits, 4000U, start));
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&wrap_sched, start + 4000U)); /* wraps past 0 -> 3000 */
    VP_ASSERT_EQ_INT(1, wrap_hits);
    VP_ASSERT_EQ_INT(0, wrap_sched.tasks[0].overrun_count);
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&wrap_sched, start + 13000U)); /* missed period across wrap */
    VP_ASSERT_EQ_INT(2, wrap_hits);
    VP_ASSERT_EQ_INT(1, wrap_sched.tasks[0].overrun_count);

    /* 6. Execution time accounting (max_exec_us, run_count, total_steps) */
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_init());
    vp_scheduler_t exec_sched;
    vp_scheduler_init(&exec_sched);
    test_work_ctx_t work = { 0U, 350U };
    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&exec_sched, "work", timed_work_task, &work, 4000U, 0U));

    vp_hal_sim_advance_time_us(4000U);
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&exec_sched, vp_hal_micros()));
    work.work_us = 720U;
    vp_hal_sim_advance_time_us(4000U);
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&exec_sched, vp_hal_micros()));
    work.work_us = 180U;
    vp_hal_sim_advance_time_us(4000U);
    VP_ASSERT_EQ_INT(1, vp_scheduler_step(&exec_sched, vp_hal_micros()));

    VP_ASSERT_EQ_INT(3, work.count);
    VP_ASSERT_EQ_INT(3, exec_sched.tasks[0].run_count);
    VP_ASSERT_EQ_INT(720, exec_sched.tasks[0].max_exec_us);
    VP_ASSERT_EQ_INT(3, exec_sched.total_steps);

    /* 7. Capacity limit check */
    vp_scheduler_t full_sched;
    vp_scheduler_init(&full_sched);
    for (uint32_t i = 0U; i < VP_SCHEDULER_MAX_TASKS; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&full_sched, "t", count_task, &wrap_hits, 1000U, 0U));
    }
    VP_ASSERT_EQ_INT(VP_ERR_FULL, vp_scheduler_register(&full_sched, "overflow", count_task, &wrap_hits, 1000U, 0U));

    VP_TEST_SUMMARY("test_scheduler");
}
