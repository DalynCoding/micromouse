/*
 * hw_test.h - one-at-a-time hardware tests, selected by TEST_MODE in config.h.
 *
 * Each test streams its results over Bluetooth (printf, 9600 baud). Every mode starts
 * with the IR emitters and motors off (board_safe_outputs() in app_init()).
 * Bring-up order (see README):
 *
 *   TEST_MODE_LED       LED blinks at 1 Hz, "alive N" printed every second, plus the
 *                       control-tick time. Proves flashing, clocks, UART and HC-05.
 *   TEST_MODE_BUTTON    Prints the PA0 idle level with pull-up / pull-down / no pull,
 *                       then the debounced KEY level each time it changes. Tells you
 *                       which level means "pressed" (BUTTON_PRESSED_LEVEL).
 *   TEST_MODE_ENCODERS  Motors off. Prints counts, mm and wheel turns for each side.
 *                       Turn a wheel exactly one revolution forward by hand: ~1338
 *                       counts, 1.00 turns, positive. Else flip ENCODER_*_INVERT.
 *   TEST_MODE_MOTORS    WHEELS OFF THE GROUND. Drives MOTOR_TEST_SIDE (LEFT, RIGHT or
 *                       BOTH) fwd then rev at MOTOR_TEST_DUTY, 2 s each, repeating.
 *                       Streams counts and mm/s, then says whether the encoder sign
 *                       matches the command and which invert flag to flip.
 *   TEST_MODE_IR        Prints raw (on-off) and ambient readings and wall flags.
 *                       Use it to fill in thresholds and calibration tables.
 *   TEST_MODE_GYRO      Bias calibration (keep still 1.5 s), then rate and heading.
 *                       Turn the robot 90 deg left by hand: heading must read +90.
 *   TEST_MODE_DIST_CAL  Both drivers fitted, robot on the floor. Drives DIST_CAL_CELLS
 *                       straight on encoders + gyro only, prints the distance it
 *                       thinks it travelled. DISTANCE_CAL = old x real / reported.
 *   TEST_MODE_MOTION_FORWARD / _TURN
 *                       First closed-loop moves (need tuned gains). Put the robot on
 *                       the floor. Starts 2 s after reset.
 */
#ifndef HW_TEST_H
#define HW_TEST_H

void hw_test_init(void);
void hw_test_run(void);

#endif /* HW_TEST_H */
