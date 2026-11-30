/*
 * control_loop.h - the 1 kHz control tick and its safety checks.
 *
 * control_tick() runs from the TIM5 update interrupt (HAL_TIM_PeriodElapsedCallback
 * in main.c). Each tick it:
 *   1. reads the encoders, the gyro and one IR sensor,
 *   2. checks the main-loop heartbeat (stops the motors and latches a fault if the
 *      main loop has not called control_heartbeat() for HEARTBEAT_TIMEOUT_MS),
 *   3. computes motor duties for the current mode:
 *        OFF    - motors at 0 (sensors still update; used by most test modes)
 *        RAW    - duties set by control_set_raw() (motor test)
 *        MOTION - motion_tick(): profiles + forward/rotation PID (+ wall centring)
 *   4. writes the motor PWM.
 * No printf and no blocking waits in here except the short sensor reads.
 *
 * The main loop calls control_heartbeat() every iteration (motion_wait() and the test
 * modes do this). It also checks the other direction: if the tick counter stops
 * advancing for CONTROL_STALL_TIMEOUT_MS, the motors are stopped from the main loop.
 */
#ifndef CONTROL_LOOP_H
#define CONTROL_LOOP_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    CONTROL_MODE_OFF = 0,
    CONTROL_MODE_RAW,
    CONTROL_MODE_MOTION
} control_mode_t;

/* Reset state, mode OFF. */
void control_init(void);

/* Start the TIM5 tick (call last in app_init). */
void control_start(void);

/* Called from the TIM5 interrupt. */
void control_tick(void);

void control_set_mode(control_mode_t mode);
control_mode_t control_get_mode(void);

/* Duties for CONTROL_MODE_RAW, [-1, 1] (clamped by the motor driver). */
void control_set_raw(float left_duty, float right_duty);

/* Main loop: "I am alive", plus the control-tick stall check. */
void control_heartbeat(void);

/* Latched safety fault (heartbeat lost, tick stalled, or motion error). Motors stay off
 * until reset. */
bool control_faulted(void);
const char *control_fault_reason(void);
void control_raise_fault(const char *reason);
/* Clear a latched fault (motors stay off). Only for the comparison test sequence, where
 * an untuned controller may fault and the next test must still run. */
void control_clear_fault(void);

/* Ticks since start, and the longest tick execution time seen (us). */
uint32_t control_tick_count(void);
uint32_t control_max_tick_us(void);

#endif /* CONTROL_LOOP_H */
