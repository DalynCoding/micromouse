/*
 * Host unit tests for the pure-C parts of firmware/App/control (profile, pid).
 */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "control/pid.h"
#include "control/profile.h"

#define DT 0.001f

static int tests_run;
#define RUN(test)                          \
    do {                                   \
        printf("  %-50s", #test);          \
        test();                            \
        printf("ok\n");                    \
        tests_run++;                       \
    } while (0)

/* Run a profile to completion; check limits on the way. Returns ticks taken. */
static int run_profile(profile_t *p, float max_speed, float accel)
{
    int ticks = 0;
    float last_pos = p->position;
    float sign = (p->distance < 0.0f) ? -1.0f : 1.0f;
    while (profile_step(p, DT)) {
        ticks++;
        assert(ticks < 100000);
        assert(fabsf(p->speed) <= max_speed + 1e-3f);
        assert(fabsf(p->accel_now) <= accel * 1.01f);
        assert(sign * (p->position - last_pos) >= 0.0f); /* never moves backwards */
        assert(sign * p->position <= sign * p->distance + 1e-4f);
        last_pos = p->position;
    }
    return ticks;
}

static void test_profile_reaches_target(void)
{
    profile_t p;
    profile_start(&p, 180.0f, 500.0f, 0.0f, 2000.0f, 0.0f);
    int ticks = run_profile(&p, 500.0f, 2000.0f);
    assert(p.done);
    assert(fabsf(p.position - 180.0f) < 1e-4f);
    assert(p.speed == 0.0f);
    /* triangular move (500 mm/s not reached): t = 2*sqrt(d/a) = 0.6 s */
    assert(ticks > 550 && ticks < 700);
}

static void test_profile_trapezoid_time(void)
{
    profile_t p;
    /* 1000 mm at 500 mm/s, 1000 mm/s^2: 0.5 s up + 0.5 s down cover 250 mm,
     * the other 750 mm cruise at 500 mm/s = 1.5 s, total 2.5 s */
    profile_start(&p, 1000.0f, 500.0f, 0.0f, 1000.0f, 0.0f);
    int ticks = run_profile(&p, 500.0f, 1000.0f);
    assert(ticks > 2450 && ticks < 2600);
}

static void test_profile_negative_distance(void)
{
    profile_t p;
    profile_start(&p, -90.0f, 360.0f, 0.0f, 2000.0f, 0.0f);
    run_profile(&p, 360.0f, 2000.0f);
    assert(p.done && fabsf(p.position + 90.0f) < 1e-4f);
}

static void test_profile_extend_while_running(void)
{
    profile_t p;
    profile_start(&p, 180.0f, 300.0f, 0.0f, 1000.0f, 0.0f);
    float peak = 0.0f;
    bool extended = false;
    while (profile_step(&p, DT)) {
        if (!extended && p.position >= 90.0f) {
            profile_extend(&p, 180.0f); /* decided to keep going at the cell boundary */
            extended = true;
        }
        if (p.position > 150.0f && p.position < 200.0f && p.speed > peak) {
            peak = p.speed;
        }
    }
    assert(extended);
    assert(fabsf(p.position - 360.0f) < 1e-4f);
    /* it did not slow to a stop at 180 mm */
    assert(peak > 250.0f);
}

static void test_profile_extend_after_done(void)
{
    profile_t p;
    profile_start(&p, 10.0f, 100.0f, 0.0f, 1000.0f, 0.0f);
    run_profile(&p, 100.0f, 1000.0f);
    assert(p.done);
    profile_extend(&p, 10.0f);
    assert(!p.done);
    run_profile(&p, 100.0f, 1000.0f);
    assert(fabsf(p.position - 20.0f) < 1e-4f);
}

static void test_profile_zero_and_reset(void)
{
    profile_t p;
    profile_start(&p, 0.0f, 100.0f, 0.0f, 1000.0f, 0.0f);
    assert(p.done && !profile_step(&p, DT));
    profile_reset(&p);
    assert(p.done && p.position == 0.0f && p.speed == 0.0f);
}

static void test_pid_terms_and_limits(void)
{
    pid_ctrl_t pid;
    pid_init(&pid, 2.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    assert(fabsf(pid_update(&pid, 1.5f, DT) - 3.0f) < 1e-6f);

    /* derivative: no kick on the first sample, then kd * de/dt */
    pid_init(&pid, 0.0f, 0.0f, 0.01f, 0.0f, 0.0f);
    assert(pid_update(&pid, 1.0f, DT) == 0.0f);
    assert(fabsf(pid_update(&pid, 2.0f, DT) - 10.0f) < 1e-3f);

    /* integral is clamped */
    pid_init(&pid, 0.0f, 100.0f, 0.0f, 0.5f, 0.0f);
    for (int i = 0; i < 1000; i++) {
        pid_update(&pid, 1.0f, DT);
    }
    assert(fabsf(pid_update(&pid, 1.0f, DT) - 0.5f) < 1e-6f);

    /* output is clamped */
    pid_init(&pid, 10.0f, 0.0f, 0.0f, 0.0f, 1.0f);
    assert(pid_update(&pid, 5.0f, DT) == 1.0f);
    assert(pid_update(&pid, -5.0f, DT) == -1.0f);

    pid_reset(&pid);
    assert(pid.integral == 0.0f && !pid.has_prev);
}

int main(void)
{
    printf("control tests\n");
    RUN(test_profile_reaches_target);
    RUN(test_profile_trapezoid_time);
    RUN(test_profile_negative_distance);
    RUN(test_profile_extend_while_running);
    RUN(test_profile_extend_after_done);
    RUN(test_profile_zero_and_reset);
    RUN(test_pid_terms_and_limits);
    printf("all %d tests passed\n", tests_run);
    return 0;
}
