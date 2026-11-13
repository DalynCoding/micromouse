/*
 * motors.h - two DC motors through DRV8838 drivers in PH/EN mode.
 *
 * EN = PWM on TIM4 (CH1 right, CH2 left) at MOTOR_PWM_FREQ_HZ, PH = direction GPIO.
 * Commands are signed duty fractions in [-1, +1] where +1 = full forward. Every
 * command is clamped to +/-MOTOR_MAX_DUTY. MOTOR_*_INVERT in config.h fix the
 * direction of each side once it has been checked with TEST_MODE_MOTORS.
 *
 * Motors are off after motors_init().
 */
#ifndef HW_MOTORS_H
#define HW_MOTORS_H

/* Program TIM4 for MOTOR_PWM_FREQ_HZ, start both PWM channels at 0 % duty. */
void motors_init(void);

/* Set both motors. Values are clamped to [-MOTOR_MAX_DUTY, +MOTOR_MAX_DUTY]. */
void motors_set(float left_duty, float right_duty);

/* 0 % duty on both sides (coast). Safe to call from any context. */
void motors_stop(void);

/* Last applied (clamped) duties, for telemetry. */
float motors_get_left(void);
float motors_get_right(void);

#endif /* HW_MOTORS_H */
