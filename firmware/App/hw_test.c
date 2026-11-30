/*
 * hw_test.c - see hw_test.h.
 *
 * hw_test_run() is called every main-loop iteration and must not block for long
 * (the control-loop heartbeat is fed by app_run()). Values are printed as scaled
 * integers so printf float support is not needed.
 */
#include "hw_test.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "config.h"
#include "control/control_loop.h"
#include "control/motion.h"
#include "hw/board.h"
#include "hw/button.h"
#include "hw/encoders.h"
#include "hw/imu.h"
#include "hw/ir_sensors.h"
#include "hw/led.h"
#include "hw/motors.h"
#include "hw/telemetry.h"

static uint32_t s_t0_ms;
static uint32_t s_last_print_ms;
static uint32_t s_counter;
static int s_phase = -1;
static bool s_done;
static bool s_key_pressed; /* motion_test_ready(): KEY went down in this wait */

/* Format v with `decimals` (0..5) digits after the point, no float printf needed. */
static const char *fmt(char *buf, int n, float v, int decimals)
{
    long scale = 1;
    for (int i = 0; i < decimals; i++) {
        scale *= 10;
    }
    long t = (long)(v * (float)scale + (v >= 0.0f ? 0.5f : -0.5f));
    const char *sign = (t < 0) ? "-" : "";
    if (t < 0) {
        t = -t;
    }
    if (decimals == 0) {
        snprintf(buf, (size_t)n, "%s%ld", sign, t);
    } else {
        snprintf(buf, (size_t)n, "%s%ld.%0*ld", sign, t / scale, decimals, t % scale);
    }
    return buf;
}

/* One decimal, the common case. */
static const char *f1(char *buf, int n, float v)
{
    return fmt(buf, n, v, 1);
}

static bool print_due(uint32_t now, uint32_t interval_ms)
{
    if ((now - s_last_print_ms) >= interval_ms) {
        s_last_print_ms = now;
        return true;
    }
    return false;
}

static void print_fault_once(void)
{
    static bool printed;
    if (control_faulted() && !printed) {
        printed = true;
        led_set_pattern(LED_PATTERN_ERROR);
        printf("FAULT: %s\n", control_fault_reason());
    }
}

/* Busy-wait in the main loop while keeping the control heartbeat and LED going. */
static void hold_ms(uint32_t ms)
{
    uint32_t t0 = board_millis();
    while ((board_millis() - t0) < ms) {
        control_heartbeat();
        led_update(board_millis());
    }
}

/* ------------------------------------------------------------------------ */
/* LED                                                                       */
/* ------------------------------------------------------------------------ */

static void test_led(uint32_t now)
{
    if (print_due(now, 1000u)) {
        s_counter++;
        printf("alive %lu  tick %lu  max_tick %lu us  dropped %lu\n",
               (unsigned long)s_counter, (unsigned long)control_tick_count(),
               (unsigned long)control_max_tick_us(), (unsigned long)telemetry_dropped());
    }
}

/* ------------------------------------------------------------------------ */
/* BUTTON: print the PA0 KEY level whenever it changes (debounced)          */
/* ------------------------------------------------------------------------ */

static const char *pull_name(int pull)
{
    return (pull == BUTTON_PULL_UP) ? "pull-up" : (pull == BUTTON_PULL_DOWN) ? "pull-down"
                                                                             : "no pull";
}

static void test_button(uint32_t now)
{
    static uint8_t idle_level;     /* level at start (button assumed released) */
    static uint8_t stable_level;   /* last reported (debounced) level */
    static uint8_t last_raw;
    static uint32_t raw_since_ms;  /* when last_raw was first seen */
    static uint32_t stable_since_ms;

    if (s_phase == -1) {
        uint8_t up = button_probe_level(BUTTON_PULL_UP);
        uint8_t down = button_probe_level(BUTTON_PULL_DOWN);
        uint8_t none = button_probe_level(BUTTON_PULL_NONE);
        printf("button test (KEY on PA0) - do not press yet\n");
        printf("idle level: pull-up %u  pull-down %u  no pull %u\n", up, down, none);
        if (up == 1u && down == 0u) {
            printf("-> no pull resistor on the board; the internal pull sets the idle level\n");
        } else if (up == 1u && down == 1u) {
            printf("-> board has a pull-UP (or KEY is held): pressed is probably 0\n");
        } else if (up == 0u && down == 0u) {
            printf("-> board has a pull-DOWN (or KEY is held): pressed is probably 1\n");
        } else {
            printf("-> unexpected (follows the opposite pull) - check PA0\n");
        }
        idle_level = button_level();
        stable_level = idle_level;
        last_raw = idle_level;
        raw_since_ms = now;
        stable_since_ms = now;
        printf("using %s, idle level %u. Press and release KEY.\n",
               pull_name(BUTTON_PULL), idle_level);
        printf("LED on = level differs from idle\n");
        led_set_pattern(LED_PATTERN_OFF);
        s_phase = 0;
        return;
    }

    uint8_t raw = button_level();
    if (raw != last_raw) {
        last_raw = raw;
        raw_since_ms = now;
    }
    if (raw != stable_level && (now - raw_since_ms) >= BUTTON_DEBOUNCE_MS) {
        printf("PA0 -> %u (%s)  was %u for %lu ms%s\n", raw, raw ? "high" : "low",
               stable_level, (unsigned long)(now - stable_since_ms),
               (raw != idle_level) ? "  <- pressed?" : "");
        stable_level = raw;
        stable_since_ms = now;
        led_set_pattern((raw != idle_level) ? LED_PATTERN_ON : LED_PATTERN_OFF);
    }
}

/* ------------------------------------------------------------------------ */
/* ENCODERS: counts, mm and wheel turns for each side                       */
/* ------------------------------------------------------------------------ */

static void test_encoders(uint32_t now)
{
    if (s_phase == -1) {
        char a[16];
        printf("encoder test: turn one wheel exactly 1 rev by hand forward\n");
        printf("expect ~%s counts, 1.00 turns, positive\n",
               fmt(a, sizeof a, COUNTS_PER_WHEEL_REV, 0));
        s_phase = 0;
    }
    if (!print_due(now, TEST_PRINT_INTERVAL_MS)) {
        return;
    }
    char a[16], b[16], c[16], d[16];
    printf("L %ld c %s mm %s t   R %ld c %s mm %s t\n",
           (long)encoders_left_counts(), f1(a, sizeof a, encoders_left_mm()),
           fmt(b, sizeof b, encoders_left_turns(), 2),
           (long)encoders_right_counts(), f1(c, sizeof c, encoders_right_mm()),
           fmt(d, sizeof d, encoders_right_turns(), 2));
}

/* ------------------------------------------------------------------------ */
/* MOTORS: one or both sides, fwd then rev, with encoder sign check          */
/* ------------------------------------------------------------------------ */

#define MOTOR_DRIVE_MS     2000u
#define MOTOR_STOP_MS      1000u
#define MOTOR_START_MS     3000u
#define MOTOR_MIN_COUNTS   100   /* less than this in a drive phase = "no movement" */

typedef struct {
    const char *name;
    int side;      /* MOTOR_TEST_SIDE_LEFT / _RIGHT, 0 = stop */
    float duty;    /* signed */
    uint32_t ms;
} motor_phase_t;

#define DRIVE(side, name, d) { name, side, d, MOTOR_DRIVE_MS }, { "stop", 0, 0.0f, MOTOR_STOP_MS }
static const motor_phase_t k_motor_phases[] = {
#if MOTOR_TEST_SIDE & MOTOR_TEST_SIDE_LEFT
    DRIVE(MOTOR_TEST_SIDE_LEFT, "LEFT fwd", MOTOR_TEST_DUTY),
    DRIVE(MOTOR_TEST_SIDE_LEFT, "LEFT rev", -MOTOR_TEST_DUTY),
#endif
#if MOTOR_TEST_SIDE & MOTOR_TEST_SIDE_RIGHT
    DRIVE(MOTOR_TEST_SIDE_RIGHT, "RIGHT fwd", MOTOR_TEST_DUTY),
    DRIVE(MOTOR_TEST_SIDE_RIGHT, "RIGHT rev", -MOTOR_TEST_DUTY),
#endif
};
#undef DRIVE
#define MOTOR_PHASE_COUNT ((int)(sizeof(k_motor_phases) / sizeof(k_motor_phases[0])))

static int32_t s_phase_start_l;
static int32_t s_phase_start_r;
static uint32_t s_phase_start_ms;

static void motor_phase_verdict(const motor_phase_t *p)
{
    bool left = (p->side == MOTOR_TEST_SIDE_LEFT);
    const char *side = left ? "LEFT" : "RIGHT";
    const char *other = left ? "RIGHT" : "LEFT";
    int32_t dl = encoders_left_counts() - s_phase_start_l;
    int32_t dr = encoders_right_counts() - s_phase_start_r;
    int32_t moved = left ? dl : dr;
    int32_t other_moved = left ? dr : dl;
    float speed = left ? encoders_left_speed_mm_s() : encoders_right_speed_mm_s();
    char a[16], b[16];

    printf("%s done: %ld counts, %s mm/s at the end\n", p->name, (long)moved,
           f1(a, sizeof a, speed));
    if (moved > -MOTOR_MIN_COUNTS && moved < MOTOR_MIN_COUNTS) {
        printf("  NO MOVEMENT on %s encoder: driver not fitted? wiring? or raise "
               "MOTOR_TEST_DUTY\n", side);
    } else if ((moved > 0) == (p->duty > 0.0f)) {
        printf("  encoder sign OK (matches command). Check the wheels spun %s.\n",
               p->duty > 0.0f ? "FORWARD" : "BACKWARD");
        float mag = speed < 0.0f ? -speed : speed;
        if (p->duty > 0.0f && mag > 1.0f) {
            printf("  ff estimate = duty/speed = %s per mm/s (FWD_FF_PER_MM_S)\n",
                   fmt(b, sizeof b, p->duty / mag, 5));
        }
    } else {
        printf("  encoder sign MISMATCH. Wheels spun the commanded way -> flip "
               "ENCODER_%s_INVERT; wheels spun the other way -> flip MOTOR_%s_INVERT\n",
               side, side);
    }
    if (other_moved > MOTOR_MIN_COUNTS || other_moved < -MOTOR_MIN_COUNTS) {
        printf("  WARNING: %s encoder moved %ld counts - motor or encoder cables "
               "swapped between sides?\n", other, (long)other_moved);
    }
}

static void test_motors(uint32_t now)
{
    static int idx = -1;
    uint32_t t = now - s_t0_ms;

    if (s_phase == -1) {
        char a[16];
        printf("motor test (side %s) in 3 s - LIFT THE WHEELS OFF THE GROUND\n",
               MOTOR_TEST_SIDE == MOTOR_TEST_SIDE_LEFT    ? "LEFT"
               : MOTOR_TEST_SIDE == MOTOR_TEST_SIDE_RIGHT ? "RIGHT"
                                                          : "BOTH");
        printf("duty %ld %%, expect ~%s mm/s no-load\n", (long)(MOTOR_TEST_DUTY * 100.0f),
               fmt(a, sizeof a, MOTOR_TEST_DUTY * MOTOR_NO_LOAD_SPEED_MM_S, 0));
        s_phase = 0;
    }
    if (t < MOTOR_START_MS) {
        return;
    }
    if (control_faulted()) {
        print_fault_once();
        return;
    }

    if (idx < 0 || (now - s_phase_start_ms) >= k_motor_phases[idx].ms) {
        if (idx >= 0 && k_motor_phases[idx].side != 0) {
            control_set_raw(0.0f, 0.0f);
            motor_phase_verdict(&k_motor_phases[idx]);
        }
        idx = (idx + 1) % MOTOR_PHASE_COUNT;
        const motor_phase_t *p = &k_motor_phases[idx];
        s_phase_start_ms = now;
        s_phase_start_l = encoders_left_counts();
        s_phase_start_r = encoders_right_counts();
        float l = (p->side == MOTOR_TEST_SIDE_LEFT) ? p->duty : 0.0f;
        float r = (p->side == MOTOR_TEST_SIDE_RIGHT) ? p->duty : 0.0f;
        control_set_raw(l, r);
        control_set_mode(CONTROL_MODE_RAW);
        if (p->side != 0) {
            printf("%s\n", p->name);
        }
        return;
    }

    if (k_motor_phases[idx].side != 0 && print_due(now, TEST_PRINT_INTERVAL_MS)) {
        char a[16], b[16];
        printf("  enc L %ld R %ld  v L %s R %s mm/s\n", (long)encoders_left_counts(),
               (long)encoders_right_counts(), f1(a, sizeof a, encoders_left_speed_mm_s()),
               f1(b, sizeof b, encoders_right_speed_mm_s()));
    }
}

/* ------------------------------------------------------------------------ */
/* IR, GYRO                                                                  */
/* ------------------------------------------------------------------------ */

/* IR calibration: average each sensor over IR_CAL_WINDOW_MS (one sample per full
 * L/F/R cycle) and print 2x per second. Press KEY to print a "MARK n" line with the
 * current averages - hold a wall at a known distance, press KEY, note n + distance. */
#define IR_CAL_WINDOW_MS  500u

static void test_ir(uint32_t now)
{
    static uint32_t last_cycle;
    static uint32_t window_start_ms;
    static int32_t sum[IR_COUNT], sum_amb[IR_COUNT];
    static int16_t lo[IR_COUNT], hi[IR_COUNT];
    static int32_t n;
    static int16_t avg[IR_COUNT], avg_amb[IR_COUNT];
    static uint8_t last_button;
    static uint32_t marks;

    if (s_phase == -1) {
        printf("IR calibration: avg over %lu ms, KEY = MARK. raw = on - off (ADC counts)\n",
               (unsigned long)IR_CAL_WINDOW_MS);
        last_button = button_level();
        window_start_ms = now;
        s_phase = 0;
    }

    uint32_t cycle = ir_sensors_cycle_count();
    if (cycle != last_cycle) {
        last_cycle = cycle;
        for (int i = 0; i < IR_COUNT; i++) {
            int16_t r = ir_sensor_raw((ir_id_t)i);
            if (n == 0 || r < lo[i]) lo[i] = r;
            if (n == 0 || r > hi[i]) hi[i] = r;
            sum[i] += r;
            sum_amb[i] += ir_sensor_ambient((ir_id_t)i);
        }
        n++;
    }

    if ((now - window_start_ms) >= IR_CAL_WINDOW_MS && n > 0) {
        for (int i = 0; i < IR_COUNT; i++) {
            avg[i] = (int16_t)(sum[i] / n);
            avg_amb[i] = (int16_t)(sum_amb[i] / n);
        }
        printf("IR L %4d %3dmm  F %4d %3dmm  R %4d %3dmm  spread %d/%d/%d  amb %d %d %d"
               "  wall %c%c%c\n",
               avg[IR_LEFT], (int)(ir_raw_to_mm(IR_LEFT, avg[IR_LEFT]) + 0.5f),
               avg[IR_FRONT], (int)(ir_raw_to_mm(IR_FRONT, avg[IR_FRONT]) + 0.5f),
               avg[IR_RIGHT], (int)(ir_raw_to_mm(IR_RIGHT, avg[IR_RIGHT]) + 0.5f),
               hi[IR_LEFT] - lo[IR_LEFT], hi[IR_FRONT] - lo[IR_FRONT],
               hi[IR_RIGHT] - lo[IR_RIGHT], avg_amb[IR_LEFT], avg_amb[IR_FRONT],
               avg_amb[IR_RIGHT], ir_raw_is_wall(IR_LEFT, avg[IR_LEFT]) ? 'L' : '-',
               ir_raw_is_wall(IR_FRONT, avg[IR_FRONT]) ? 'F' : '-',
               ir_raw_is_wall(IR_RIGHT, avg[IR_RIGHT]) ? 'R' : '-');
        for (int i = 0; i < IR_COUNT; i++) {
            sum[i] = 0;
            sum_amb[i] = 0;
        }
        n = 0;
        window_start_ms = now;
    }

    uint8_t b = button_level();
    if (b != last_button) {
        last_button = b;
        if (b == (uint8_t)BUTTON_PRESSED_LEVEL) {
            marks++;
            printf(">>> MARK %lu  L %d (%dmm)  F %d (%dmm)  R %d (%dmm)\n",
                   (unsigned long)marks,
                   avg[IR_LEFT], (int)(ir_raw_to_mm(IR_LEFT, avg[IR_LEFT]) + 0.5f),
                   avg[IR_FRONT], (int)(ir_raw_to_mm(IR_FRONT, avg[IR_FRONT]) + 0.5f),
                   avg[IR_RIGHT], (int)(ir_raw_to_mm(IR_RIGHT, avg[IR_RIGHT]) + 0.5f));
        }
    }
}

/* IR_DIAG: light one emitter at a time (every 1 ms, 80 us on - brighter than the
 * normal round-robin, still under IR_LED_MAX_ON_US) for 3 s each, and print the
 * emitter-off and emitter-on ADC readings. Look at the lit LED with a phone's front
 * camera; hold a hand ~3 cm in front of that sensor. */
#define IR_DIAG_SETTLE_US  80u
#define IR_DIAG_HOLD_MS    3000u
/* -1 = cycle LEFT/FRONT/RIGHT; or IR_LEFT / IR_FRONT / IR_RIGHT to stay on one sensor */
#define IR_DIAG_ONLY       (-1)

static void test_ir_diag(uint32_t now)
{
    static const char *const names[IR_COUNT] = { "LEFT", "FRONT", "RIGHT" };
    static int focus = -1;
    static uint32_t since_ms;

    if (focus < 0 || (now - since_ms) >= IR_DIAG_HOLD_MS) {
        focus = (IR_DIAG_ONLY >= 0) ? (int)IR_DIAG_ONLY : (focus + 1) % IR_COUNT;
        since_ms = now;
        ir_sensors_diag(focus, IR_DIAG_SETTLE_US);
        printf("--- %s emitter pulsing (80 us every 1 ms) - check it on camera\n",
               names[focus]);
        return;
    }
    if (print_due(now, 200u)) {
        ir_id_t id = (ir_id_t)focus;
        printf("%-5s off %4d  on %4d  diff %4d\n", names[focus], ir_sensor_ambient(id),
               ir_sensor_on(id), ir_sensor_raw(id));
    }
}

/* IR_SWEEP: step the emitter-on -> ADC delay through k_sweep_us (normal round-robin,
 * all three sensors read), IR_SWEEP_STEP_MS per step; the first IR_SWEEP_SETTLE_MS of
 * each step is discarded and the rest averaged. One line per full cycle (~7.5 s) for
 * the sensor in IR_SWEEP_ONLY (-1 = all three). Hold a wall at one distance for a cycle. */
#define IR_SWEEP_STEP_MS    1500u
#define IR_SWEEP_SETTLE_MS  300u
#define IR_SWEEP_ONLY       IR_RIGHT

static void test_ir_sweep(uint32_t now)
{
    static const uint32_t k_sweep_us[] = { 10u, 20u, 30u, 50u, 80u };
    static const char *const names[IR_COUNT] = { "LEFT", "FRONT", "RIGHT" };
    enum { STEPS = (int)(sizeof(k_sweep_us) / sizeof(k_sweep_us[0])) };
    static int step = -1;
    static uint32_t step_start_ms, last_cycle;
    static int32_t sum[IR_COUNT], n;
    static int32_t result[STEPS][IR_COUNT];
    static uint32_t cycles;

    if (step < 0 || (now - step_start_ms) >= IR_SWEEP_STEP_MS) {
        if (step >= 0) {
            for (int i = 0; i < IR_COUNT; i++) {
                result[step][i] = (n > 0) ? sum[i] / n : 0;
            }
            if (step == STEPS - 1) {
                cycles++;
                for (int i = 0; i < IR_COUNT; i++) {
                    if (IR_SWEEP_ONLY >= 0 && i != (int)IR_SWEEP_ONLY) {
                        continue;
                    }
                    printf("#%lu %-5s", (unsigned long)cycles, names[i]);
                    for (int k = 0; k < STEPS; k++) {
                        printf("  %2luus %4ld", (unsigned long)k_sweep_us[k],
                               (long)result[k][i]);
                    }
                    printf("\n");
                }
            }
        } else {
            printf("IR settle sweep (%s): one line per ~7.5 s cycle\n",
                   (IR_SWEEP_ONLY >= 0) ? names[IR_SWEEP_ONLY] : "all");
        }
        step = (step + 1) % STEPS;
        step_start_ms = now;
        ir_sensors_diag(-1, k_sweep_us[step]);
        for (int i = 0; i < IR_COUNT; i++) {
            sum[i] = 0;
        }
        n = 0;
        return;
    }
    if ((now - step_start_ms) < IR_SWEEP_SETTLE_MS) {
        return;
    }
    uint32_t cycle = ir_sensors_cycle_count();
    if (cycle != last_cycle) {
        last_cycle = cycle;
        for (int i = 0; i < IR_COUNT; i++) {
            sum[i] += ir_sensor_raw((ir_id_t)i);
        }
        n++;
    }
}

static void test_gyro(uint32_t now)
{
    if (!imu_ok()) {
        if (print_due(now, 1000u)) {
            printf("IMU not responding (WHO_AM_I 0x%02X, expected 0x6C)\n", imu_who_am_i());
        }
        return;
    }
    if (s_phase == -1) {
        if ((now - s_t0_ms) < STARTUP_CALIB_DELAY_MS) {
            return;
        }
        printf("gyro calibrating - keep still\n");
        imu_start_calibration();
        s_phase = 0;
        return;
    }
    if (imu_calibrating()) {
        return;
    }
    if (s_phase == 0) {
        printf("bias %ld mdps\n", (long)(imu_bias_dps() * 1000.0f));
        s_phase = 1;
    }
    if (print_due(now, TEST_PRINT_INTERVAL_MS)) {
        char a[16], b[16];
        printf("rate %s dps  heading %s deg  i2c_err %lu\n", f1(a, sizeof a, imu_rate_dps()),
               f1(b, sizeof b, imu_heading_deg()), (unsigned long)imu_error_count());
    }
}

/* ------------------------------------------------------------------------ */
/* Closed-loop motion tests                                                  */
/* ------------------------------------------------------------------------ */

/* Warn (once, before moving) about settings that make a straight move at `speed`
 * fail: the duty clamp leaves no headroom, or the forward PID has no feed-forward
 * and its steady lag would exceed the tracking-error abort. */
static void warn_forward_speed(float speed_mm_s)
{
    char a[16];
    float duty_needed = speed_mm_s / MOTOR_NO_LOAD_SPEED_MM_S; /* no-load minimum */
    if (duty_needed > 0.8f * MOTOR_MAX_DUTY) {
        printf("WARNING: %s mm/s needs > %ld %% duty, MOTOR_MAX_DUTY is %ld %%: "
               "raise it or the move will stall\n", fmt(a, sizeof a, speed_mm_s, 0),
               (long)(duty_needed * 100.0f), (long)(MOTOR_MAX_DUTY * 100.0f));
    }
    if (FWD_FF_PER_MM_S <= 0.0f && FWD_KP_PER_MM > 0.0f &&
        duty_needed / FWD_KP_PER_MM > 0.8f * MOTION_MAX_FWD_ERROR_MM) {
        char b[16];
        printf("WARNING: FWD_FF_PER_MM_S is 0, PID lag ~%s mm vs abort at %s mm: "
               "set FWD_FF_PER_MM_S from the motor test ff estimate\n",
               fmt(a, sizeof a, duty_needed / FWD_KP_PER_MM, 0),
               fmt(b, sizeof b, MOTION_MAX_FWD_ERROR_MM, 0));
    }
}

/* Countdown + gyro calibration for the motion tests. Returns true when ready. */
/* Motion tests do not start on their own: flashing or reset would otherwise drive the
 * robot off the bench. Press and RELEASE KEY to start; the gyro calibration and the
 * countdown run from the release (hands off the robot by then). */
static bool motion_test_ready(uint32_t now)
{
    if (s_phase == -3) {
        s_key_pressed = false;
        printf("motion test: place the robot, then press and release KEY to start\n");
        led_set_pattern(LED_PATTERN_SLOW);
        s_phase = -2;
        return false;
    }
    if (s_phase == -2) {
        bool down = (button_level() == (uint8_t)BUTTON_PRESSED_LEVEL);
        if (down) {
            s_key_pressed = true;
        } else if (s_key_pressed) {
            printf("starting (%s): hands off, keep still (gyro calibration)\n",
                   motion_ctrl_variant_name());
            s_t0_ms = now;
            s_phase = -1;
        }
        return false;
    }
    if (s_phase == -1) {
        if (!imu_ok()) {
            if (print_due(now, 1000u)) {
                printf("cannot run: IMU not responding\n");
            }
            return false;
        }
        led_set_pattern(LED_PATTERN_FAST);
        if ((now - s_t0_ms) < STARTUP_CALIB_DELAY_MS) {
            return false;
        }
        imu_start_calibration();
        s_phase = 0;
        return false;
    }
    if (s_phase == 0) {
        if (imu_calibrating() || (now - s_t0_ms) < STARTUP_COUNTDOWN_MS) {
            return false;
        }
        led_set_pattern(LED_PATTERN_ON);
        s_phase = 1;
        if (!motion_enable()) {
            printf("motion enable failed\n");
            s_done = true;
            return false;
        }
    }
    return true;
}

static void report_motion(const char *what, bool ok)
{
    char a[16], b[16], c[16];
    printf("%s %s  fwd_err %s mm  rot_err %s deg  heading %s\n", what, ok ? "ok" : "FAILED",
           f1(a, sizeof a, motion_forward_error_mm()),
           f1(b, sizeof b, motion_rotation_error_deg()), f1(c, sizeof c, imu_heading_deg()));
}

/* Print one line, waiting for room in the Bluetooth buffer (keeps the heartbeat). */
static void wait_tx_room(void)
{
    while (telemetry_pending() > 700u) {
        control_heartbeat();
        led_update(board_millis());
    }
}

/* Format a value in tenths ("-12.3"). */
static const char *tenths(char *buf, int n, int v)
{
    int m = (v < 0) ? -v : v;
    snprintf(buf, (size_t)n, "%s%d.%d", (v < 0) ? "-" : "", m / 10, m % 10);
    return buf;
}

/* Dump the move recorder: every 2nd sample (20 ms), times in ms, mm with 1 decimal. */
static void print_motion_record(void)
{
    uint16_t n = motion_record_count();
    printf("rec %u samples every %u ms\n", (unsigned)n, (unsigned)MOTION_REC_PERIOD_MS);
    printf("t_ms,set_mm,pos_mm,err_mm,vset,fwd_duty_x1000,rot_duty_x1000\n");
    for (uint16_t i = 0; i < n; i += 2) {
        const motion_rec_t *r = motion_record_get(i);
        char a[12], b[12], c[12];
        wait_tx_room();
        printf("%u,%s,%s,%s,%d,%d,%d\n", (unsigned)(i * MOTION_REC_PERIOD_MS),
               tenths(a, sizeof a, r->set_01mm), tenths(b, sizeof b, r->pos_01mm),
               tenths(c, sizeof c, r->set_01mm - r->pos_01mm), r->vset_mm_s,
               r->fwd_milli, r->rot_milli);
    }
    wait_tx_room();
    printf("rec end\n");
}

static void test_motion_forward(uint32_t now)
{
    static bool announced;
    if (!announced) {
        announced = true;
        char a[16], b[16];
        printf("forward test: %u cells (%s mm) at %s mm/s, recorded\n",
               (unsigned)MOTION_TEST_CELLS, fmt(a, sizeof a, MOTION_TEST_CELLS * CELL_SIZE_MM, 1),
               fmt(b, sizeof b, MOTION_TEST_SPEED_MM_S, 0));
        warn_forward_speed(MOTION_TEST_SPEED_MM_S);
    }
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }
    motion_set_wall_centering(false);
    float d0 = encoders_distance_mm();
    motion_record_start();
    bool ok = motion_forward_cells(MOTION_TEST_CELLS, MOTION_TEST_SPEED_MM_S,
                                   MOTION_TEST_ACCEL_MM_S2);
    if (ok) {
        hold_ms(MOTION_TEST_HOLD_MS); /* watch the stop settle */
    }
    motion_record_stop();
    float moved = encoders_distance_mm() - d0;
    report_motion("forward run", ok);
    motion_disable();
    char a[16], b[16];
    printf("moved %s mm (target %s), measure it from the start mark\n",
           f1(a, sizeof a, moved), f1(b, sizeof b, MOTION_TEST_CELLS * CELL_SIZE_MM));
    print_fault_once();
    print_motion_record();
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

/* Dump the recorder for wall centring: side distances (0 = no wall), the off-centre
 * error (half of R - L, positive = closer to the left wall), steering offset, heading
 * and the trimmed heading target (all clockwise positive). */
static void print_wall_record(void)
{
    uint16_t n = motion_record_count();
    printf("rec %u samples every %u ms\n", (unsigned)n, (unsigned)MOTION_REC_PERIOD_MS);
    printf("t_ms,pos_mm,L_mm,R_mm,off_mm,steer_deg,head_deg,target_deg\n");
    for (uint16_t i = 0; i < n; i += 2) {
        const motion_rec_t *r = motion_record_get(i);
        char a[12], b[12], c[12], d[12], e[12], f[12], g[12];
        int off = (r->irl_01mm > 0 && r->irr_01mm > 0) ? (r->irr_01mm - r->irl_01mm) / 2 : 0;
        wait_tx_room();
        printf("%u,%s,%s,%s,%s,%s,%s,%s\n", (unsigned)(i * MOTION_REC_PERIOD_MS),
               tenths(a, sizeof a, r->pos_01mm), tenths(b, sizeof b, r->irl_01mm),
               tenths(c, sizeof c, r->irr_01mm), tenths(d, sizeof d, off),
               tenths(e, sizeof e, r->steer_01deg), tenths(f, sizeof f, r->rpos_01deg),
               tenths(g, sizeof g, r->rset_01deg));
    }
    wait_tx_room();
    printf("rec end\n");
}

static void test_wall_center(uint32_t now)
{
    static bool announced;
    if (!announced) {
        announced = true;
        char a[16], b[16];
        printf("wall centre test: %u cells at %s mm/s, centring kp %s deg/mm\n",
               (unsigned)WALL_TEST_CELLS, fmt(a, sizeof a, MOTION_TEST_SPEED_MM_S, 0),
               fmt(b, sizeof b, WALL_CENTER_KP_DEG_PER_MM, 2));
        printf("corridor with walls on both sides, %u cells long; start off-centre\n",
               (unsigned)(WALL_TEST_CELLS + 1u));
        warn_forward_speed(MOTION_TEST_SPEED_MM_S);
    }
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }
    char a[16], b[16];
    printf("start: L %s mm  R %s mm\n", f1(a, sizeof a, ir_sensor_mm(IR_LEFT)),
           f1(b, sizeof b, ir_sensor_mm(IR_RIGHT)));
    motion_set_wall_centering(true);
    motion_record_start();
    bool ok = motion_forward_cells(WALL_TEST_CELLS, MOTION_TEST_SPEED_MM_S,
                                   MOTION_TEST_ACCEL_MM_S2);
    if (ok) {
        hold_ms(MOTION_TEST_HOLD_MS);
    }
    motion_record_stop();
    report_motion("wall centre run", ok);
    motion_disable();
    printf("end:   L %s mm  R %s mm\n", f1(a, sizeof a, ir_sensor_mm(IR_LEFT)),
           f1(b, sizeof b, ir_sensor_mm(IR_RIGHT)));
    print_fault_once();
    print_wall_record();
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

/* Dump the recorder for turns: heading setpoint/measured in degrees (CW positive). */
static void print_turn_record(void)
{
    uint16_t n = motion_record_count();
    printf("rec %u samples every %u ms\n", (unsigned)n, (unsigned)MOTION_REC_PERIOD_MS);
    printf("t_ms,rset_deg,rpos_deg,rerr_deg,rot_duty_x1000,fwd_pos_mm,fwd_duty_x1000\n");
    for (uint16_t i = 0; i < n; i += 2) {
        const motion_rec_t *r = motion_record_get(i);
        char a[12], b[12], c[12], d[12];
        wait_tx_room();
        printf("%u,%s,%s,%s,%d,%s,%d\n", (unsigned)(i * MOTION_REC_PERIOD_MS),
               tenths(a, sizeof a, r->rset_01deg), tenths(b, sizeof b, r->rpos_01deg),
               tenths(c, sizeof c, r->rset_01deg - r->rpos_01deg), r->rot_milli,
               tenths(d, sizeof d, r->pos_01mm), r->fwd_milli);
    }
    wait_tx_room();
    printf("rec end\n");
}

/* Dump the recorder for smooth turns: forward set/measured, heading set/measured,
 * side and front distances, controller outputs. */
static void print_smooth_record(void)
{
    uint16_t n = motion_record_count();
    printf("rec %u samples every %u ms\n", (unsigned)n, (unsigned)MOTION_REC_PERIOD_MS);
    printf("t_ms,set_mm,pos_mm,hset_deg,head_deg,L_mm,F_mm,R_mm,fwd_x1000,rot_x1000\n");
    for (uint16_t i = 0; i < n; i += 2) {
        const motion_rec_t *r = motion_record_get(i);
        char a[12], b[12], c[12], d[12], e[12], f[12], g[12];
        wait_tx_room();
        printf("%u,%s,%s,%s,%s,%s,%s,%s,%d,%d\n", (unsigned)(i * MOTION_REC_PERIOD_MS),
               tenths(a, sizeof a, r->set_01mm), tenths(b, sizeof b, r->pos_01mm),
               tenths(c, sizeof c, r->rset_01deg), tenths(d, sizeof d, r->rpos_01deg),
               tenths(e, sizeof e, r->irl_01mm), tenths(f, sizeof f, r->irf_01mm),
               tenths(g, sizeof g, r->irr_01mm), r->fwd_milli, r->rot_milli);
    }
    wait_tx_room();
    printf("rec end\n");
}

static void test_smooth_turn(uint32_t now)
{
    static bool announced;
    float off = motion_smooth_turn_offset_mm();
    if (!announced) {
        announced = true;
        char a[16], b[16];
        printf("smooth turn test: 1 cell, %s 90 deg at %s mm/s, 1 cell\n",
               SMOOTH_TEST_TURN_RIGHT ? "right" : "left",
               fmt(a, sizeof a, SMOOTH_TURN_SPEED_MM_S, 0));
        printf("turn starts %s mm before the corner cell centre\n", f1(b, sizeof b, off));
        printf("start centred in the cell before the corner of an L corridor\n");
    }
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }
    motion_set_wall_centering(true);
    const float v = SMOOTH_TURN_SPEED_MM_S;
    motion_seg_t segs[3] = {
        { .turn = false, .distance_mm = CELL_SIZE_MM - off + SMOOTH_TURN_ENTRY_TRIM_MM,
          .max_speed_mm_s = v, .end_speed_mm_s = v, .accel_mm_s2 = SEARCH_ACCEL_MM_S2 },
        { .turn = true, .dir = SMOOTH_TEST_TURN_RIGHT ? TURN_RIGHT : TURN_LEFT },
        { .turn = false, .distance_mm = CELL_SIZE_MM - off,
          .max_speed_mm_s = v, .end_speed_mm_s = 0.0f, .accel_mm_s2 = SEARCH_ACCEL_MM_S2 },
    };
    motion_record_start();
    bool ok = motion_run_segments(segs, 3) && motion_wait();
    if (ok) {
        hold_ms(MOTION_TEST_HOLD_MS);
    }
    motion_record_stop();
    report_motion("smooth turn", ok);
    motion_disable();
    char a[16], b[16], c[16];
    printf("end: L %s  F %s  R %s mm (centred: 69 / 49 / 69)\n",
           f1(a, sizeof a, ir_sensor_mm(IR_LEFT)), f1(b, sizeof b, ir_sensor_mm(IR_FRONT)),
           f1(c, sizeof c, ir_sensor_mm(IR_RIGHT)));
    print_fault_once();
    print_smooth_record();
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

/* Block until KEY is pressed and released (keeps the heartbeat and LED going). */
static void wait_key_release(void)
{
    bool pressed = false;
    for (;;) {
        control_heartbeat();
        led_update(board_millis());
        bool down = (button_level() == (uint8_t)BUTTON_PRESSED_LEVEL);
        if (down) {
            pressed = true;
        } else if (pressed) {
            return;
        }
    }
}

/* GYRO_SCALE_TURNS pivots one way, then report the gyro's total. */
static bool gyro_scale_set(turn_t dir, const char *name)
{
    float h0 = imu_heading_deg();
    bool ok = true;
    for (unsigned i = 0; i < GYRO_SCALE_TURNS && ok; i++) {
        ok = motion_turn(dir);
        if (ok) {
            hold_ms(300u);
        }
    }
    if (ok) {
        hold_ms(500u);
    }
    char a[16], b[16];
    float total = imu_heading_deg() - h0;
    printf("%u %s turns %s: gyro says %s deg (commanded %s)\n", (unsigned)GYRO_SCALE_TURNS,
           name, ok ? "done" : "FAILED", f1(a, sizeof a, total),
           f1(b, sizeof b, (dir == TURN_LEFT ? 90.0f : -90.0f) * (float)GYRO_SCALE_TURNS));
    return ok;
}

static void test_gyro_scale(uint32_t now)
{
    static bool announced;
    if (!announced) {
        announced = true;
        printf("gyro scale test: %u right pivots, KEY, %u left pivots\n",
               (unsigned)GYRO_SCALE_TURNS, (unsigned)GYRO_SCALE_TURNS);
        printf("line the mouse up with a floor line first (mark its forward direction)\n");
    }
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }
    motion_set_wall_centering(false);
    bool ok = gyro_scale_set(TURN_RIGHT, "right");
    motion_disable();
    if (ok) {
        printf("measure the angle to the line now (too far or short of it?),\n"
               "then press and release KEY for the left turns\n");
        led_set_pattern(LED_PATTERN_SLOW);
        wait_key_release();
        hold_ms(1000u); /* hands off */
        led_set_pattern(LED_PATTERN_ON);
        ok = motion_enable() && gyro_scale_set(TURN_LEFT, "left");
        motion_disable();
        if (ok) {
            printf("measure the angle again (relative to the line), done\n");
        }
    }
    print_fault_once();
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

static void test_motion_turn(uint32_t now)
{
    static bool announced;
    if (!announced) {
        announced = true;
        printf("turn test: 4 x 90 deg right pivots at %ld deg/s, recorded\n",
               (long)TURN_SPEED_DEG_S);
    }
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }
    motion_set_wall_centering(false);
    motion_record_start();
    bool ok = true;
    for (int i = 0; i < 4 && ok; i++) {
        ok = motion_turn(TURN_RIGHT);
        if (ok) {
            hold_ms(300u); /* watch each turn settle */
        }
    }
    if (ok) {
        hold_ms(500u);
    }
    motion_record_stop();
    report_motion("4 right turns", ok);
    motion_disable();
    print_fault_once();
    print_turn_record();
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

/* DIST_CAL: drive DIST_CAL_CELLS straight on encoders + gyro only, then report the
 * distance the encoders measured. The user compares it with a tape measure. */
static void test_dist_cal(uint32_t now)
{
    static bool announced;
    if (!announced) {
        announced = true;
        char a[16], b[16];
        printf("distance calibration: %u cells = %s mm at %s mm/s, no walls used\n",
               (unsigned)DIST_CAL_CELLS,
               fmt(a, sizeof a, (float)DIST_CAL_CELLS * CELL_SIZE_MM, 0),
               fmt(b, sizeof b, DIST_CAL_SPEED_MM_S, 0));
        printf("mark the start position; keep still for the gyro calibration\n");
        warn_forward_speed(DIST_CAL_SPEED_MM_S);
    }
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }

    motion_set_wall_centering(false);
    int32_t c0_l = encoders_left_counts();
    int32_t c0_r = encoders_right_counts();
    float h0 = imu_heading_deg();

    float target_mm = (float)DIST_CAL_CELLS * CELL_SIZE_MM;
    bool ok = motion_forward_mm(target_mm, DIST_CAL_SPEED_MM_S, DIST_CAL_ACCEL_MM_S2);
    if (ok) {
        hold_ms(500u); /* let the position loop settle before reading */
    }

    int32_t dl = encoders_left_counts() - c0_l;
    int32_t dr = encoders_right_counts() - c0_r;
    float l_mm = (float)dl * MM_PER_COUNT;
    float r_mm = (float)dr * MM_PER_COUNT;
    float reported = 0.5f * (l_mm + r_mm);
    float drift = imu_heading_deg() - h0;
    motion_disable();

    char a[16], b[16], c[16], d[16];
    printf("dist_cal %s  target %s mm  reported %s mm (L %s R %s)\n",
           ok ? "done" : "FAILED", f1(a, sizeof a, target_mm), f1(b, sizeof b, reported),
           f1(c, sizeof c, l_mm), f1(d, sizeof d, r_mm));
    printf("counts L %ld R %ld  heading change %s deg\n", (long)dl, (long)dr,
           f1(a, sizeof a, drift));
    if (ok) {
        printf("measure the real distance: DISTANCE_CAL = %s x real / %s\n",
               fmt(a, sizeof a, DISTANCE_CAL, 4), f1(b, sizeof b, reported));
    } else {
        print_fault_once();
    }
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

#if TEST_MODE == TEST_MODE_CTRL_COMPARE
/* Controller comparison (docs/results/RUNBOOK.md): every test of the comparison in one
 * build - each KEY press runs the next step with its controller variant, so the
 * ST-Link only has to be connected once. A latched fault from an untuned variant is
 * cleared before the next step. */
enum { CMP_FORWARD, CMP_TURN, CMP_WALL };
static const struct { uint8_t test; uint8_t variant; } k_cmp[] = {
    { CMP_FORWARD, CTRL_TUNED }, { CMP_FORWARD, CTRL_PID_NO_FF },
    { CMP_FORWARD, CTRL_P_FF },  { CMP_FORWARD, CTRL_P_ONLY },
    { CMP_TURN, CTRL_TUNED },    { CMP_TURN, CTRL_PID_NO_FF },
    { CMP_TURN, CTRL_P_FF },     { CMP_TURN, CTRL_P_ONLY },
    { CMP_WALL, CTRL_TUNED },
};
#define CMP_STEPS ((int)(sizeof k_cmp / sizeof k_cmp[0]))

static void test_ctrl_compare(uint32_t now)
{
    static int step = -1;
    static bool finished;
    if (finished) {
        return;
    }
    if (step < 0 || s_done) {
        step++;
        if (step >= CMP_STEPS) {
            printf("\n=== comparison sequence done\n");
            led_set_pattern(LED_PATTERN_SLOW);
            finished = true;
            return;
        }
        control_clear_fault();
        motion_set_ctrl_variant(k_cmp[step].variant);
        static const char *const names[] = { "forward test", "turn test", "wall centre test" };
        printf("\n=== step %d/%d: %s: %s\n", step + 1, CMP_STEPS, names[k_cmp[step].test],
               motion_ctrl_variant_name());
        printf("controller: %s\n", motion_ctrl_variant_name());
        printf(k_cmp[step].test == CMP_WALL
                   ? "put the mouse ~20 mm off-centre at the start of the corridor\n"
                   : "put the mouse on the start mark, lined up with the heading tape\n");
        s_done = false;
        s_phase = -3;
    }
    switch (k_cmp[step].test) {
    case CMP_FORWARD: test_motion_forward(now); break;
    case CMP_TURN:    test_motion_turn(now);    break;
    default:          test_wall_center(now);    break;
    }
}
#endif

/* ------------------------------------------------------------------------ */

void hw_test_init(void)
{
    s_t0_ms = board_millis();
    s_last_print_ms = s_t0_ms;
    s_counter = 0;
    s_phase = -1;
#if TEST_MODE == TEST_MODE_MOTION_FORWARD || TEST_MODE == TEST_MODE_MOTION_TURN || \
    TEST_MODE == TEST_MODE_DIST_CAL || TEST_MODE == TEST_MODE_WALL_CENTER || \
    TEST_MODE == TEST_MODE_GYRO_SCALE || TEST_MODE == TEST_MODE_SMOOTH_TURN || \
    TEST_MODE == TEST_MODE_CTRL_COMPARE
    s_phase = -3; /* wait for KEY before moving (motion_test_ready) */
#endif
    s_done = false;
    led_set_pattern(LED_PATTERN_SLOW);
    printf("hardware test mode %d\n", TEST_MODE);
    printf("controller: %s\n", CTRL_VARIANT_NAME);
}

void hw_test_run(void)
{
    uint32_t now = board_millis();
    switch (TEST_MODE) {
    case TEST_MODE_LED:            test_led(now);            break;
    case TEST_MODE_BUTTON:         test_button(now);         break;
    case TEST_MODE_MOTORS:         test_motors(now);         break;
    case TEST_MODE_ENCODERS:       test_encoders(now);       break;
    case TEST_MODE_IR:             test_ir(now);             break;
    case TEST_MODE_GYRO:           test_gyro(now);           break;
    case TEST_MODE_MOTION_FORWARD: test_motion_forward(now); break;
    case TEST_MODE_MOTION_TURN:    test_motion_turn(now);    break;
    case TEST_MODE_DIST_CAL:       test_dist_cal(now);       break;
    case TEST_MODE_IR_DIAG:        test_ir_diag(now);        break;
    case TEST_MODE_IR_SWEEP:       test_ir_sweep(now);       break;
    case TEST_MODE_WALL_CENTER:    test_wall_center(now);    break;
    case TEST_MODE_GYRO_SCALE:     test_gyro_scale(now);     break;
    case TEST_MODE_SMOOTH_TURN:    test_smooth_turn(now);    break;
#if TEST_MODE == TEST_MODE_CTRL_COMPARE
    case TEST_MODE_CTRL_COMPARE:   test_ctrl_compare(now);   break;
#endif
    default:                                                 break;
    }
}
