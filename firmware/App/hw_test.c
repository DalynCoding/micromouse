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

/* "-12.3" style formatting of a float with one decimal, no float printf needed. */
static const char *f1(char *buf, int n, float v)
{
    long t = (long)(v * 10.0f + (v >= 0.0f ? 0.5f : -0.5f));
    const char *sign = (t < 0) ? "-" : "";
    if (t < 0) {
        t = -t;
    }
    snprintf(buf, (size_t)n, "%s%ld.%ld", sign, t / 10, t % 10);
    return buf;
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

static void test_encoders(uint32_t now)
{
    if (!print_due(now, TEST_PRINT_INTERVAL_MS)) {
        return;
    }
    char a[16], b[16];
    printf("enc L %ld R %ld", (long)encoders_left_counts(), (long)encoders_right_counts());
    if (encoders_calibrated()) {
        printf("  mm L %s R %s", f1(a, sizeof a, encoders_left_mm()),
               f1(b, sizeof b, encoders_right_mm()));
    }
    printf("\n");
}

/* Motor test phases: 1.5 s each */
#define MOTOR_PHASE_MS 1500u
static const struct {
    const char *name;
    float left;
    float right;
} k_motor_phases[] = {
    { "LEFT fwd",  MOTOR_TEST_DUTY, 0.0f },
    { "stop",      0.0f, 0.0f },
    { "LEFT rev",  -MOTOR_TEST_DUTY, 0.0f },
    { "stop",      0.0f, 0.0f },
    { "RIGHT fwd", 0.0f, MOTOR_TEST_DUTY },
    { "stop",      0.0f, 0.0f },
    { "RIGHT rev", 0.0f, -MOTOR_TEST_DUTY },
    { "stop",      0.0f, 0.0f },
};
#define MOTOR_PHASE_COUNT ((int)(sizeof(k_motor_phases) / sizeof(k_motor_phases[0])))

static void test_motors(uint32_t now)
{
    uint32_t t = now - s_t0_ms;
    if (t < 3000u) {
        if (s_phase != -2) {
            s_phase = -2;
            printf("motor test in 3 s - LIFT THE WHEELS OFF THE GROUND\n");
        }
        return;
    }
    if (control_faulted()) {
        print_fault_once();
        return;
    }
    int phase = (int)(((t - 3000u) / MOTOR_PHASE_MS) % (uint32_t)MOTOR_PHASE_COUNT);
    if (phase != s_phase) {
        if (s_phase >= 0) {
            printf("  end: enc L %ld R %ld\n", (long)encoders_left_counts(),
                   (long)encoders_right_counts());
        }
        s_phase = phase;
        control_set_raw(k_motor_phases[phase].left, k_motor_phases[phase].right);
        control_set_mode(CONTROL_MODE_RAW);
        printf("%s  (enc L %ld R %ld)\n", k_motor_phases[phase].name,
               (long)encoders_left_counts(), (long)encoders_right_counts());
    }
}

static void test_ir(uint32_t now)
{
    if (!print_due(now, TEST_PRINT_INTERVAL_MS)) {
        return;
    }
    printf("IR L %4d F %4d R %4d  amb %4d %4d %4d  wall %c%c%c\n",
           ir_sensor_raw(IR_LEFT), ir_sensor_raw(IR_FRONT), ir_sensor_raw(IR_RIGHT),
           ir_sensor_ambient(IR_LEFT), ir_sensor_ambient(IR_FRONT),
           ir_sensor_ambient(IR_RIGHT),
           ir_wall_present(IR_LEFT) ? 'L' : '-', ir_wall_present(IR_FRONT) ? 'F' : '-',
           ir_wall_present(IR_RIGHT) ? 'R' : '-');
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

/* Countdown + gyro calibration for the motion tests. Returns true when ready. */
static bool motion_test_ready(uint32_t now)
{
    if (s_phase == -1) {
        const char *missing = config_missing_hardware_values();
        if (missing != 0 || !imu_ok()) {
            if (print_due(now, 1000u)) {
                printf("cannot run: %s\n", missing != 0 ? missing : "IMU not responding");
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

static void test_motion_forward(uint32_t now)
{
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }
    bool ok = motion_forward_cells(1, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
    report_motion("forward 1 cell", ok);
    char a[16];
    printf("encoders L %ld R %ld counts, avg %s mm\n", (long)encoders_left_counts(),
           (long)encoders_right_counts(), f1(a, sizeof a, encoders_distance_mm()));
    motion_disable();
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

static void test_motion_turn(uint32_t now)
{
    if (s_done || !motion_test_ready(now)) {
        print_fault_once();
        return;
    }
    bool ok = true;
    for (int i = 0; i < 4 && ok; i++) {
        ok = motion_turn(TURN_RIGHT);
        report_motion("turn right", ok);
    }
    motion_disable();
    led_set_pattern(ok ? LED_PATTERN_SLOW : LED_PATTERN_ERROR);
    s_done = true;
}

/* ------------------------------------------------------------------------ */

void hw_test_init(void)
{
    s_t0_ms = board_millis();
    s_last_print_ms = s_t0_ms;
    s_counter = 0;
    s_phase = -1;
    s_done = false;
    led_set_pattern(LED_PATTERN_SLOW);
    printf("hardware test mode %d\n", TEST_MODE);
}

void hw_test_run(void)
{
    uint32_t now = board_millis();
    switch (TEST_MODE) {
    case TEST_MODE_LED:            test_led(now);            break;
    case TEST_MODE_MOTORS:         test_motors(now);         break;
    case TEST_MODE_ENCODERS:       test_encoders(now);       break;
    case TEST_MODE_IR:             test_ir(now);             break;
    case TEST_MODE_GYRO:           test_gyro(now);           break;
    case TEST_MODE_MOTION_FORWARD: test_motion_forward(now); break;
    case TEST_MODE_MOTION_TURN:    test_motion_turn(now);    break;
    default:                                                 break;
    }
}
