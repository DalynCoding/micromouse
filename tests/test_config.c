/*
 * Host checks for firmware/App/config.h: the derived drive-train constants match the
 * hand-calculated values, and the speed limits are consistent.
 */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "config.h"

static int tests_run;
#define RUN(test)                          \
    do {                                   \
        printf("  %-50s", #test);          \
        test();                            \
        printf("ok\n");                    \
        tests_run++;                       \
    } while (0)

static void near(double got, double want, double tol)
{
    if (fabs(got - want) > tol) {
        printf("got %.6f want %.6f\n", got, want);
        assert(0);
    }
}

/* 12 counts x 29.86 x 56/15 = 1337.7 counts per wheel turn; pi x 31 mm / that =
 * 0.07280 mm per count; 262.89 mm cell / that = 3611.0 counts per cell
 * (DISTANCE_CAL 1.0). */
static void test_drivetrain_derived(void)
{
    double scale = (double)DISTANCE_CAL;
    near((double)COUNTS_PER_WHEEL_REV, 1337.728, 0.01);
    near((double)MM_PER_COUNT, 0.0728021 * scale, 1e-6);
    near((double)CELL_SIZE_MM, 262.89, 1e-3);
    near((double)COUNTS_PER_CELL, 3611.01 / scale, 0.05);
}

static void test_speeds_within_limits(void)
{
    static const float fast[FAST_RUN_COUNT] = FAST_SPEEDS_MM_S;
    assert(MAX_SPEED_MM_S < MOTOR_NO_LOAD_SPEED_MM_S);
    assert(SEARCH_SPEED_MM_S <= MAX_SPEED_MM_S);
    assert(DIST_CAL_SPEED_MM_S <= MAX_SPEED_MM_S);
    for (int i = 0; i < FAST_RUN_COUNT; i++) {
        assert(fast[i] > 0.0f && fast[i] <= MAX_SPEED_MM_S);
    }
    assert(MOTOR_TEST_DUTY <= MOTOR_MAX_DUTY);
}

int main(void)
{
    printf("test_config\n");
    RUN(test_drivetrain_derived);
    RUN(test_speeds_within_limits);
    printf("%d tests passed\n", tests_run);
    return 0;
}
