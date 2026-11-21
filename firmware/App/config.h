/*
 * config.h - every tunable constant and hardware fact in one place.
 *
 * Rules (see CLAUDE.md):
 *   - The unit is part of the name (_MM, _MM_S, _MM_S2, _DEG, _DEG_S, _MS, _US, _HZ).
 *   - Hardware values that are not known yet are TODO constants set to 0. Code that
 *     needs them checks config_missing_hardware_values() and refuses to drive the
 *     maze until they are filled in. Hardware test modes still work.
 *   - Values marked "TODO tune" are starting guesses, not measurements.
 *
 * This header is pure C (no HAL), so host builds may include it as well.
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ======================================================================== */
/*  Run mode                                                                */
/* ======================================================================== */

/* Hardware test modes. Set TEST_MODE to one of these, flash, press reset, and watch
 * the Bluetooth serial output. TEST_MODE_NONE runs the real maze program.
 * Recommended order on a new robot: LED -> ENCODERS -> IR -> GYRO -> MOTORS -> ... */
#define TEST_MODE_NONE            0  /* normal maze-solving run                       */
#define TEST_MODE_LED             1  /* LED blink + printf counter (Bluetooth check)   */
#define TEST_MODE_MOTORS          2  /* each motor fwd then rev at low duty, wheels UP */
#define TEST_MODE_ENCODERS        3  /* print encoder counts, turn wheels by hand      */
#define TEST_MODE_IR              4  /* print IR raw readings and wall flags           */
#define TEST_MODE_GYRO            5  /* gyro bias cal, then rate + heading             */
#define TEST_MODE_MOTION_FORWARD  6  /* drive forward one cell (needs calibration)     */
#define TEST_MODE_MOTION_TURN     7  /* four right pivots in place (needs calibration) */

#define TEST_MODE                 TEST_MODE_LED

/* Print interval for test modes. 9600 baud = ~960 characters/s, keep lines short. */
#define TEST_PRINT_INTERVAL_MS    100u

/* ======================================================================== */
/*  Maze                                                                    */
/* ======================================================================== */

#define MAZE_SIZE_CELLS           16      /* classic maze is 16 x 16 */
#define CELL_SIZE_MM              180.0f  /* cell pitch (post centre to post centre) */
#define WALL_THICKNESS_MM         12.0f   /* 180 mm pitch - 168 mm corridor */

/* ======================================================================== */
/*  Clocks and timing                                                       */
/* ======================================================================== */

#define CONTROL_LOOP_HZ           1000u   /* TIM5 update interrupt rate */
#define CONTROL_DT_S              (1.0f / (float)CONTROL_LOOP_HZ)

/* If the main loop does not call control_heartbeat() for this long, the control loop
 * stops the motors and latches a fault. */
#define HEARTBEAT_TIMEOUT_MS      100u

/* If the control loop tick counter does not advance for this long, the main loop stops
 * the motors (control loop interrupt has died). */
#define CONTROL_STALL_TIMEOUT_MS  20u

/* ======================================================================== */
/*  Drive train                                                             */
/* ======================================================================== */

#define ENCODER_COUNTS_PER_MOTOR_REV  12.0f  /* Pololu magnetic encoder, 4x decoding */
#define MOTOR_GEARBOX_RATIO           0.0f   /* TODO: confirm from the parts list (e.g. 30:1 -> 29.86f) */
#define PINION_TEETH                  15.0f  /* module 0.5 pinion on the motor shaft */
#define WHEEL_GEAR_TEETH              57.0f  /* gear on each wheel */
#define TIRE_DIAMETER_MM              0.0f   /* TODO: measure (about 32 mm expected) */

#define TRACK_WIDTH_MM                100.0f /* tire centre to tire centre, approximate */
#define WHEEL_AXLE_OFFSET_MM          18.0f  /* axles at +/-18 mm from the turning centre */

/* Distance from the back wall to the turning centre when the mouse is placed in the
 * start cell with its back touching the wall. Used for the first half-cell move. */
#define MOUSE_BACK_TO_CENTER_MM       0.0f   /* TODO: measure on the assembled robot */

/* Direction sign fixes. Find the right values with TEST_MODE_MOTORS and
 * TEST_MODE_ENCODERS: "forward" must make the robot drive forward and must make both
 * encoder counts increase. */
#define MOTOR_LEFT_INVERT             0      /* TODO: set after motor test */
#define MOTOR_RIGHT_INVERT            0      /* TODO: set after motor test */
#define ENCODER_LEFT_INVERT           0      /* TODO: set after encoder test */
#define ENCODER_RIGHT_INVERT          0      /* TODO: set after encoder test */

/* ======================================================================== */
/*  Motors (DRV8838, PH/EN mode)                                            */
/* ======================================================================== */

#define MOTOR_PWM_FREQ_HZ             20000u /* TIM4 PWM frequency (inaudible) */
#define MOTOR_MAX_DUTY                0.40f  /* hard clamp on |duty|, raise carefully */
#define MOTOR_TEST_DUTY               0.15f  /* duty used by TEST_MODE_MOTORS */

/* ======================================================================== */
/*  IR wall sensors                                                         */
/* ======================================================================== */

#define IR_LED_SETTLE_US              50u    /* emitter on -> ADC sample delay */
#define IR_LED_MAX_ON_US              100u   /* never exceed (documentation / checks) */

/* Raw (on - off) ADC thresholds for "wall present". PLACEHOLDERS - TODO calibrate
 * in the real maze with TEST_MODE_IR. */
#define IR_SIDE_WALL_THRESHOLD_RAW    300
#define IR_FRONT_WALL_THRESHOLD_RAW   300

/* Sensor geometry relative to the turning centre */
#define IR_SIDE_SENSOR_AHEAD_MM       40.0f  /* side sensors are 40 mm ahead of centre */
#define IR_FRONT_SENSOR_AHEAD_MM      70.0f  /* front sensor at the nose */

/* ======================================================================== */
/*  User button (Black Pill KEY on PA0)                                     */
/* ======================================================================== */

/* Pull resistor the firmware enables on PA0: BUTTON_PULL_NONE / _UP / _DOWN.
 * TEST_MODE_BUTTON prints the idle level with each setting, which shows whether the
 * board has its own pull resistor. */
#define BUTTON_PULL_NONE              0
#define BUTTON_PULL_UP                1
#define BUTTON_PULL_DOWN              2
#define BUTTON_PULL                   BUTTON_PULL_UP
#define BUTTON_PRESSED_LEVEL          (-1)   /* TODO: 0 or 1, read it with TEST_MODE_BUTTON */
#define BUTTON_DEBOUNCE_MS            20u

/* ======================================================================== */
/*  IMU (LSM6DSO)                                                           */
/* ======================================================================== */

#define IMU_I2C_ADDR_7BIT             0x6Bu  /* SA0 pulled high on the Pololu carrier */
#define IMU_GYRO_SENS_MDPS_PER_LSB    35.0f  /* +/-1000 dps full scale (CTRL2_G FS=10) */
#define IMU_GYRO_Z_INVERT             0      /* TODO: set so a left (CCW) turn is positive */
#define IMU_CALIB_SAMPLES             1000u  /* bias average length, at 1 kHz = 1 s */
#define IMU_I2C_TIMEOUT_MS            2u

/* ======================================================================== */
/*  Start-up                                                                */
/* ======================================================================== */

#define STARTUP_COUNTDOWN_MS          2000u  /* after reset, before moving */
#define STARTUP_CALIB_DELAY_MS        500u   /* let the robot settle before gyro cal */

/* ======================================================================== */
/*  Motion (all TODO tune)                                                  */
/* ======================================================================== */

#define SEARCH_SPEED_MM_S             250.0f
#define SEARCH_ACCEL_MM_S2            1000.0f
#define FAST_RUN_COUNT                3
#define FAST_SPEEDS_MM_S              { 400.0f, 600.0f, 800.0f } /* one per fast run */
#define FAST_ACCEL_MM_S2              2000.0f
#define CREEP_SPEED_MM_S              80.0f   /* front wall alignment */

#define TURN_SPEED_DEG_S              360.0f
#define TURN_ACCEL_DEG_S2             2000.0f

/* Forward position PID: output is duty (fraction of full PWM). TODO tune. */
#define FWD_KP_PER_MM                 0.004f
#define FWD_KI_PER_MM_S               0.0f
#define FWD_KD_PER_MM_S               0.0001f
#define FWD_FF_PER_MM_S               0.0f    /* TODO: velocity feed-forward, measure */

/* Rotation (heading) PID: output is duty difference. TODO tune. */
#define ROT_KP_PER_DEG                0.006f
#define ROT_KI_PER_DEG_S              0.0f
#define ROT_KD_PER_DEG_S              0.0002f
#define ROT_FF_PER_DEG_S              0.0f    /* TODO: rotation feed-forward, measure */

/* Wall-centring on straights: heading correction (deg) per mm of off-centre error.
 * 0 = disabled. TODO: enable after IR calibration. */
#define WALL_CENTER_KP_DEG_PER_MM     0.0f
#define WALL_CENTER_MAX_DEG           5.0f
#define SIDE_WALL_NOMINAL_MM          0.0f    /* TODO: side sensor reading (mm) when centred; 0 = only centre between two walls */

/* Front wall alignment: distance the front sensor reads when the mouse is centred in
 * a cell with a wall ahead. TODO: measure. */
#define FRONT_WALL_CENTERED_MM        0.0f
#define FRONT_WALL_MAX_CORRECTION_MM  40.0f

/* Safety: abort the move (motors off) if tracking error grows past these. Catches
 * wrong motor/encoder/gyro signs on the first runs. */
#define MOTION_MAX_FWD_ERROR_MM       60.0f
#define MOTION_MAX_ROT_ERROR_DEG      45.0f
#define MOTION_TIMEOUT_MS             10000u

/* ======================================================================== */
/*  Storage                                                                 */
/* ======================================================================== */

/* When 1 and a valid maze is stored in flash, skip the search and go straight to fast
 * runs. 0 = always follow the full run sequence from CLAUDE.md. */
#define APP_USE_SAVED_MAZE            0

/* ======================================================================== */
/*  Helpers                                                                 */
/* ======================================================================== */

/* Returns a short description of the first hardware TODO that is still 0, or 0 (NULL)
 * if all are filled in. Pure C, defined inline so host builds can use it too. */
static inline const char *config_missing_hardware_values(void)
{
    if (MOTOR_GEARBOX_RATIO <= 0.0f)     return "MOTOR_GEARBOX_RATIO";
    if (TIRE_DIAMETER_MM <= 0.0f)        return "TIRE_DIAMETER_MM";
    if (MOUSE_BACK_TO_CENTER_MM <= 0.0f) return "MOUSE_BACK_TO_CENTER_MM";
    return 0;
}

#endif /* CONFIG_H */
