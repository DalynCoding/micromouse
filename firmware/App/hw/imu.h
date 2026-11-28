/*
 * imu.h - LSM6DSO gyro on I2C1 (7-bit address 0x6B), used for heading.
 *
 * Set-up (imu_init, main loop, before the control tick starts):
 *   - WHO_AM_I (0x0F) must read 0x6C
 *   - CTRL3_C (0x12) = 0x01: software reset, wait for it to clear
 *   - CTRL3_C (0x12) = 0x44: BDU = 1 (block data update), IF_INC = 1 (auto-increment)
 *   - CTRL2_G (0x11) = 0x88: ODR 1.66 kHz, full scale +/-1000 dps (35 mdps/LSB)
 *   - CTRL1_XL (0x10) = 0x00: accelerometer off (not used)
 * Register values checked against ST's lsm6dso_reg.h (lsm6dso-pid driver).
 *
 * Running (imu_update, control tick): read OUTZ_L_G/OUTZ_H_G (0x26/0x27), subtract
 * the bias, integrate into the heading.
 *
 * Sign convention: heading and rate are POSITIVE COUNTER-CLOCKWISE (left turn) seen
 * from above. Use IMU_GYRO_Z_INVERT in config.h if the board is mounted upside down.
 *
 * Bias calibration runs inside imu_update() (so all I2C traffic stays in one
 * context): call imu_start_calibration() while the robot is still, then wait for
 * imu_calibrating() to return false.
 */
#ifndef HW_IMU_H
#define HW_IMU_H

#include <stdbool.h>
#include <stdint.h>

/* Check WHO_AM_I and configure the gyro. Returns false if the IMU does not answer
 * or reports the wrong ID. Must be called before the control tick starts. */
bool imu_init(void);

/* True if imu_init() succeeded. */
bool imu_ok(void);

/* WHO_AM_I value read by imu_init() (0x6C expected, 0 if no answer). */
uint8_t imu_who_am_i(void);

/* Read the gyro and integrate. Control tick only. */
void imu_update(void);

/* Bias calibration over IMU_CALIB_SAMPLES control ticks. Resets the heading at the
 * end. */
void imu_start_calibration(void);
/* Re-measure the gyro bias like imu_start_calibration() (robot still, wait for
 * imu_calibrating() to clear) but keep the current heading. The heading is not
 * integrated during the measurement, so the robot must not turn. */
void imu_recalibrate_bias(void);
bool imu_calibrating(void);
float imu_bias_dps(void);

/* Bias-corrected Z rate (deg/s, CCW positive) and integrated heading (deg, CCW
 * positive, unbounded: +360 after one full left turn). */
float imu_rate_dps(void);
float imu_heading_deg(void);

/* Set the integrated heading (e.g. to 0 at the start). */
void imu_set_heading(float deg);

/* Number of failed I2C reads since init. */
uint32_t imu_error_count(void);

/* Bus-fault handling. After IMU_MAX_CONSECUTIVE_ERRORS failed reads in a row (or a
 * latched BUSY flag) the tick marks the IMU lost and stops using the bus (imu_ok()
 * turns false). imu_service(), called from the main loop, then clears the bus and
 * reconfigures the gyro, at most every IMU_RECOVERY_INTERVAL_MS (blocks ~100 ms per
 * attempt). The bias survives a recovery; the heading does not (it missed the gap). */
void imu_service(void);
bool imu_lost(void);
uint32_t imu_lost_count(void);
uint32_t imu_recovered_count(void);

#endif /* HW_IMU_H */
