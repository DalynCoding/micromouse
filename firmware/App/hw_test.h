/*
 * hw_test.h - one-at-a-time hardware tests, selected by TEST_MODE in config.h.
 *
 * Each test streams its results over Bluetooth (printf, 9600 baud). They are the first
 * things to run on a new robot, in this order:
 *
 *   TEST_MODE_LED       LED blinks at 1 Hz, "alive N" printed every second, plus the
 *                       control-tick time. Proves flashing, clocks, UART and HC-05.
 *   TEST_MODE_ENCODERS  Motors off. Prints both encoder counts (and mm once the
 *                       drive-train constants are set). Push the robot forward by
 *                       hand: both counts must go UP, else flip ENCODER_*_INVERT.
 *   TEST_MODE_MOTORS    WHEELS OFF THE GROUND. Left fwd, left rev, right fwd, right
 *                       rev at MOTOR_TEST_DUTY, 1.5 s each with pauses, repeating.
 *                       "fwd" must spin that side forward (else MOTOR_*_INVERT) and
 *                       its encoder count must rise.
 *   TEST_MODE_IR        Prints raw (on-off) and ambient readings and wall flags.
 *                       Use it to fill in thresholds and calibration tables.
 *   TEST_MODE_GYRO      Bias calibration (keep still 1.5 s), then rate and heading.
 *                       Turn the robot 90 deg left by hand: heading must read +90.
 *   TEST_MODE_MOTION_FORWARD / _TURN
 *                       First closed-loop moves (need all config.h TODOs filled in).
 *                       Put the robot on the floor. Starts 2 s after reset.
 */
#ifndef HW_TEST_H
#define HW_TEST_H

void hw_test_init(void);
void hw_test_run(void);

#endif /* HW_TEST_H */
