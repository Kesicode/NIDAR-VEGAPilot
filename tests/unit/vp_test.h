#ifndef VP_TEST_H
#define VP_TEST_H

#include <math.h>
#include <stdio.h>

static int g_vp_tests_run = 0;
static int g_vp_tests_failed = 0;

#define VP_ASSERT_TRUE(cond) \
    do { \
        g_vp_tests_run++; \
        if (!(cond)) { \
            printf("FAIL %s:%d: expected true: %s\n", __FILE__, __LINE__, #cond); \
            g_vp_tests_failed++; \
        } \
    } while (0)

#define VP_ASSERT_EQ_INT(expected, actual) \
    do { \
        long long _e = (long long)(expected); \
        long long _a = (long long)(actual); \
        g_vp_tests_run++; \
        if (_e != _a) { \
            printf("FAIL %s:%d: expected %lld, got %lld (%s)\n", __FILE__, __LINE__, _e, _a, #actual); \
            g_vp_tests_failed++; \
        } \
    } while (0)

#define VP_ASSERT_NEAR(expected, actual, tol) \
    do { \
        double _e = (double)(expected); \
        double _a = (double)(actual); \
        double _t = (double)(tol); \
        g_vp_tests_run++; \
        if (fabs(_e - _a) > _t) { \
            printf("FAIL %s:%d: expected %.6f +- %.6f, got %.6f (%s)\n", __FILE__, __LINE__, _e, _t, _a, #actual); \
            g_vp_tests_failed++; \
        } \
    } while (0)

#define VP_TEST_SUMMARY(name) \
    do { \
        printf("[%s] %d assertions, %d failed\n", (name), g_vp_tests_run, g_vp_tests_failed); \
        return (g_vp_tests_failed == 0) ? 0 : 1; \
    } while (0)

#endif /* VP_TEST_H */
