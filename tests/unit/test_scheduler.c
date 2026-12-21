#include "vp_test.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_scheduler.h"

static void count_task(uint32_t now_us, void *ctx) {
    (void)now_us;
    uint32_t *counter = (uint32_t *)ctx;
    (*counter)++;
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

    /* Simulate 100 ms in 1 ms steps */
    for (uint32_t ms = 1U; ms <= 100U; ++ms) {
        vp_hal_sim_advance_time_us(1000U);
        (void)vp_scheduler_step(&sched, vp_hal_micros());
    }
    VP_ASSERT_EQ_INT(25, fast_hits);
    VP_ASSERT_EQ_INT(5, slow_hits);

    /* Disable slow task and run another 40 ms */
    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_set_enabled(&sched, 1U, false));
    for (uint32_t ms = 1U; ms <= 40U; ++ms) {
        vp_hal_sim_advance_time_us(1000U);
        (void)vp_scheduler_step(&sched, vp_hal_micros());
    }
    VP_ASSERT_EQ_INT(35, fast_hits);
    VP_ASSERT_EQ_INT(5, slow_hits);

    /* Wraparound safety near UINT32_MAX */
    vp_scheduler_t wrap_sched;
    vp_scheduler_init(&wrap_sched);
    uint32_t wrap_hits = 0U;
    uint32_t start = 0xFFFFFC18U; /* 1000 us before wrap */
    VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&wrap_sched, "wrap", count_task, &wrap_hits, 4000U, start));
    (void)vp_scheduler_step(&wrap_sched, start + 4000U); /* wraps past 0 */
    VP_ASSERT_EQ_INT(1, wrap_hits);

    /* Capacity limit check */
    vp_scheduler_t full_sched;
    vp_scheduler_init(&full_sched);
    for (uint32_t i = 0U; i < VP_SCHEDULER_MAX_TASKS; ++i) {
        VP_ASSERT_EQ_INT(VP_OK, vp_scheduler_register(&full_sched, "t", count_task, &wrap_hits, 1000U, 0U));
    }
    VP_ASSERT_EQ_INT(VP_ERR_FULL, vp_scheduler_register(&full_sched, "overflow", count_task, &wrap_hits, 1000U, 0U));

    VP_TEST_SUMMARY("test_scheduler");
}
