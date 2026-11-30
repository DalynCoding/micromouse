/*
 * config.h - every tunable constant and hardware fact in one place.
 *
 * Rules (see CLAUDE.md):
 *   - The unit is part of the name (_MM, _MM_S, _MM_S2, _DEG, _DEG_S, _MS, _US, _HZ).
 *   - Hardware values that are not known yet are TODO constants set to 0. The maze
 *     program checks config_missing_hardware_values() and refuses to start until
 *     they are filled in. Hardware test modes still work.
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
 * Bring-up order (README): LED -> BUTTON -> ENCODERS -> MOTORS (one side) -> IR ->
 * GYRO -> second driver back in -> MOTORS (both) -> DIST_CAL. */
#define TEST_MODE_NONE            0  /* normal maze-solving run                       */
#define TEST_MODE_LED             1  /* LED blink + printf counter (Bluetooth check)   */
#define TEST_MODE_MOTORS          2  /* motor fwd then rev at low duty, wheels UP      */
#define TEST_MODE_ENCODERS        3  /* counts / mm / wheel turns, turn wheels by hand */
#define TEST_MODE_IR              4  /* print IR raw readings and wall flags           */
#define TEST_MODE_GYRO            5  /* gyro bias cal, then rate + heading             */
#define TEST_MODE_MOTION_FORWARD  6  /* drive forward one cell (needs tuning)          */
#define TEST_MODE_MOTION_TURN     7  /* four right pivots in place (needs tuning)      */
#define TEST_MODE_BUTTON          8  /* print the PA0 KEY level whenever it changes    */
#define TEST_MODE_DIST_CAL        9  /* drive DIST_CAL_CELLS straight, print distance  */
#define TEST_MODE_IR_DIAG        10  /* one emitter at a time, brighter, on/off ADC    */
#define TEST_MODE_IR_SWEEP       11  /* IR readings at settle 10/20/30/50/80 us         */
#define TEST_MODE_WALL_CENTER    12  /* drive a walled corridor with wall centring on   */
#define TEST_MODE_GYRO_SCALE     13  /* GYRO_SCALE_TURNS right pivots, KEY, same left    */
#define TEST_MODE_SMOOTH_TURN    14  /* 1 cell, smooth 90 deg turn, 1 cell (L corridor)  */
#define TEST_MODE_CTRL_COMPARE   15  /* all controller-comparison tests, one per KEY press */

#define TEST_MODE                 TEST_MODE_NONE

/* Controller variant - TEST BUILDS ONLY, for the before/after comparison in the report
 * (docs/results/RUNBOOK.md). Anything other than CTRL_TUNED overrides parts of the
 * forward and rotation controllers inside motion.c; the tuned constants below are not
 * changed. The maze program (TEST_MODE_NONE) refuses to run unless CTRL_TUNED.
 *   CTRL_TUNED      PID + static + velocity + acceleration feed-forward (normal)
 *   CTRL_PID_NO_FF  tuned PID gains, every feed-forward term 0
 *   CTRL_P_FF       feed-forward on, Ki = Kd = 0
 *   CTRL_P_ONLY     Kp only: no I, no D, no feed-forward */
#define CTRL_TUNED                0
#define CTRL_PID_NO_FF            1
#define CTRL_P_FF                 2
#define CTRL_P_ONLY               3
#define CTRL_RUNTIME              4   /* TEST_MODE_CTRL_COMPARE: variant chosen per test */

#define CTRL_VARIANT              CTRL_TUNED

#if CTRL_VARIANT == CTRL_TUNED
#define CTRL_VARIANT_NAME         "CTRL_TUNED"
#elif CTRL_VARIANT == CTRL_PID_NO_FF
#define CTRL_VARIANT_NAME         "CTRL_PID_NO_FF"
#elif CTRL_VARIANT == CTRL_P_FF
#define CTRL_VARIANT_NAME         "CTRL_P_FF"
#elif CTRL_VARIANT == CTRL_P_ONLY
#define CTRL_VARIANT_NAME         "CTRL_P_ONLY"
#elif CTRL_VARIANT == CTRL_RUNTIME
#define CTRL_VARIANT_NAME         "CTRL_RUNTIME"
#else
#error "unknown CTRL_VARIANT"
#endif
/* The untuned variants lag far behind the setpoint (P alone needs ~90 mm of error to
 * make the ~0.74 duty that 300 mm/s takes), which would trip the tracking-error
 * faults meant for wrong motor/gyro signs. Variant builds use these looser limits. */
#define CTRL_VARIANT_MAX_FWD_ERROR_MM  250.0f
#define CTRL_VARIANT_MAX_ROT_ERROR_DEG 150.0f

/* TEST_MODE_MOTORS: which side to drive. Only one DRV8838 is fitted during bring-up:
 * U1 drives the RIGHT motor, U2 the LEFT. An unfitted side is harmless (it just
 * reports "no movement"). */
#define MOTOR_TEST_SIDE_LEFT      1
#define MOTOR_TEST_SIDE_RIGHT     2
#define MOTOR_TEST_SIDE_BOTH      3
#define MOTOR_TEST_SIDE           MOTOR_TEST_SIDE_BOTH   /* set to the fitted side */

/* TEST_MODE_DIST_CAL: straight run on encoder distance + gyro heading only (no walls).
 * Needs both drivers. See DISTANCE_CAL for what to do with the result. */
#define DIST_CAL_CELLS            5u      /* 5 x 262.9 mm = 1314 mm */
#define DIST_CAL_SPEED_MM_S       100.0f  /* ~0.38 duty no-load at FWD_FF 0.0038 */
#define DIST_CAL_ACCEL_MM_S2      500.0f

/* TEST_MODE_MOTION_FORWARD: MOTION_TEST_CELLS straight at the search speed, recorded
 * every 10 ms and printed after the stop (2 cells: long enough to cruise at speed).
 * Also the speed of TEST_MODE_WALL_CENTER. */
#define MOTION_TEST_CELLS         2u
#define MOTION_TEST_SPEED_MM_S    SEARCH_SPEED_MM_S
#define MOTION_TEST_ACCEL_MM_S2   SEARCH_ACCEL_MM_S2
#define MOTION_TEST_HOLD_MS       1000u

/* TEST_MODE_WALL_CENTER: straight run of WALL_TEST_CELLS in a corridor with walls on
 * both sides (start cell + WALL_TEST_CELLS more), at MOTION_TEST_SPEED_MM_S, wall
 * centring on, recorded. Start the mouse off-centre to see it pull back to the middle. */
#define WALL_TEST_CELLS           2u

/* TEST_MODE_GYRO_SCALE: this many 90 deg pivots each way (12 = 3 full turns). Measure
 * the real angle against a floor line after each set: the error / (90 x turns) is the
 * gyro scale error for that direction. */
#define GYRO_SCALE_TURNS          12u

/* TEST_MODE_SMOOTH_TURN: start centred in a cell facing the corner cell of an L-shaped
 * corridor; drive into it, turn 90 deg without stopping, stop centred in the next cell. */
#define SMOOTH_TEST_TURN_RIGHT    1        /* 1 = right turn, 0 = left */

/* Print interval for test modes. 9600 baud = ~960 characters/s, keep lines short. */
#define TEST_PRINT_INTERVAL_MS    100u

/* ======================================================================== */
/*  Maze                                                                    */
/* ======================================================================== */

/* Competition maze (not the classic 16 x 16 / 180 mm): 10 x 10 cells, 10 in (254 mm)
 * open corridor between walls, walls ~0.35 in (8.89 mm) thick. Goal = the 4 centre
 * cells (set by maze_init for an even size), start = corner (0,0) facing north. */
#define MAZE_SIZE_CELLS           10
#define CORRIDOR_WIDTH_MM         254.0f  /* 10 in, wall face to wall face */
#define WALL_THICKNESS_MM         8.89f   /* ~0.35 in */
#define CELL_SIZE_MM              (CORRIDOR_WIDTH_MM + WALL_THICKNESS_MM) /* pitch, 262.9 mm */

/* Walls are read this far past the moment the turning centre crosses into a new cell.
 * At the crossing the front sensor would be ~180 mm from the new cell's far wall (the
 * end of its range); 60 mm later it is ~120 mm (solid reading, 50 mm of margin to the
 * 170 mm wall limit) and the side sensors are ~100 mm into the cell, clear of the posts.
 * Leaves ~71 mm to stop at the centre (braking from 300 mm/s at 1500 mm/s^2 takes 30).
 * 40 -> 60 (2026-11-28): at 40 the practice maze's front walls read 99-170 mm, and one at
 * 170 mm was missed. */
#define WALL_SENSE_PAST_BOUNDARY_MM 60.0f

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

/* A control tick that runs longer than its slot starves the main loop (the next tick
 * is already pending). This many over-long ticks in a row stop the motors and latch a
 * fault. */
#define CONTROL_OVERRUN_US        900u
#define CONTROL_OVERRUN_LIMIT     3u

/* ======================================================================== */
/*  Drive train (measured 2026-11-20)                                       */
/* ======================================================================== */

/* Pololu 30:1 HPCB 6 V micro metal gearmotor. The magnetic encoder sits on the motor
 * shaft; the 15-tooth pinion sits on the gearbox output shaft and drives a 56-tooth
 * gear on each wheel of that side. */
#define ENCODER_CPR                   12     /* counts per motor-shaft rev, 4x decoding */
#define GEARBOX_RATIO                 29.86f /* exact ratio of the "30:1" gearbox */
#define PINION_TEETH                  15     /* module 0.5, on the gearbox output shaft */
#define WHEEL_GEAR_TEETH              56     /* gear on each wheel */
#define WHEEL_DIAMETER_MM             31.0f  /* tire outside diameter */

/* Distance calibration, scales MM_PER_COUNT. Set it with TEST_MODE_DIST_CAL:
 * measure how far the robot really travelled with a tape measure, then
 *     DISTANCE_CAL = (current DISTANCE_CAL) x real_mm / reported_mm
 * (with the default 1.0 that is simply real / reported). Example: reported 900 mm,
 * real 912 mm -> 1.013. Tires wear and the effective diameter under load differs
 * from the measured one, so re-check it now and then. */
#define DISTANCE_CAL                  1.018f /* 2026-11-27: full 1314 mm run, real 1340 / reported 1337.0 (x1.016) */

/* Derived at compile time - do not edit, change the constants above instead.
 * With the values above: 1337.7 counts per wheel turn, 0.07280 mm per count,
 * 2472.5 counts per 180 mm cell. */
#define COUNTS_PER_WHEEL_REV  ((float)ENCODER_CPR * GEARBOX_RATIO * \
                               (float)WHEEL_GEAR_TEETH / (float)PINION_TEETH)
#define MM_PER_COUNT          (DISTANCE_CAL * 3.14159265f * WHEEL_DIAMETER_MM / \
                               COUNTS_PER_WHEEL_REV)
#define COUNTS_PER_CELL       (CELL_SIZE_MM / MM_PER_COUNT)

/* Measured no-load speed at 100 % duty (6 V regulated motor supply): Pololu rates
 * the gearbox output at ~1000 RPM -> 1000 x 15/56 = 268 wheel RPM -> ~435 mm/s;
 * about 430 mm/s observed. Duty d gives at most d x this speed, so MOTOR_MAX_DUTY
 * caps the top speed (0.40 -> ~170 mm/s). */
#define MOTOR_NO_LOAD_SPEED_MM_S      430.0f

#define TRACK_WIDTH_MM                100.0f /* tire centre to tire centre, approximate */
#define WHEEL_AXLE_OFFSET_MM          18.0f  /* axles at +/-18 mm from the turning centre */

/* Distance from the back wall to the turning centre when the mouse is placed in the
 * start cell with its back touching the wall. Used for the first half-cell move. */
#define MOUSE_BACK_TO_CENTER_MM       75.0f  /* KiCad: back edge of the 75 mm-radius outline; confirmed 2026-11-27 */

/* Direction sign fixes. Find the right values with TEST_MODE_MOTORS and
 * TEST_MODE_ENCODERS: "forward" must make the robot drive forward and must make both
 * encoder counts increase. */
#define MOTOR_LEFT_INVERT             1      /* measured 2026-11-21: ran backward */
#define MOTOR_RIGHT_INVERT            0      /* measured 2026-11-25: forward = forward */
#define ENCODER_LEFT_INVERT           0      /* measured 2026-11-21: forward = positive */
#define ENCODER_RIGHT_INVERT          1      /* measured 2026-11-21: read negative forward */

/* ======================================================================== */
/*  Motors (DRV8838, PH/EN mode)                                            */
/* ======================================================================== */

#define MOTOR_PWM_FREQ_HZ             20000u /* TIM4 PWM frequency (inaudible) */
/* Hard clamp on |duty|, raise carefully. 0.40 limits the robot to ~170 mm/s
 * (MOTOR_NO_LOAD_SPEED_MM_S x 0.40, less under load): enough for the motor test, NOT
 * for DIST_CAL_SPEED_MM_S or SEARCH_SPEED_MM_S. Raise it (e.g. 0.6, later ~0.8) only
 * after TEST_MODE_MOTORS shows the right signs on both sides. */
#define MOTOR_MAX_DUTY                0.90f  /* 0.6 -> 0.9 (2026-11-28) for 300 mm/s search (~0.63 duty + control headroom) */
#define MOTOR_TEST_DUTY               0.20f  /* TEST_MODE_MOTORS, ~85 mm/s no-load */

/* ======================================================================== */
/*  IR wall sensors                                                         */
/* ======================================================================== */

#define IR_LED_SETTLE_US              30u    /* emitter on -> ADC sample delay (1k receiver load settles by ~20 us; 2026-11-27) */
#define IR_LED_MAX_ON_US              100u   /* never exceed (documentation / checks) */

/* "Wall present" = calibrated distance below these. Measured centred in a cell
 * (2026-11-27): side walls read 69 mm (with no wall, the next one is ~330 mm away),
 * front wall 49 mm. Walls are read WALL_SENSE_PAST_BOUNDARY_MM into a new cell, when
 * that cell's far wall is ~120 mm from the front sensor (~230 raw) and the wall after
 * it ~400 mm (~0). The front limit sits near the end of the 180 mm table. */
#define IR_SIDE_WALL_MAX_MM           120.0f
#define IR_FRONT_WALL_MAX_MM          170.0f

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
#define BUTTON_PRESSED_LEVEL          0      /* measured: KEY shorts PA0 to GND (2026-11-21) */
#define BUTTON_DEBOUNCE_MS            20u

/* ======================================================================== */
/*  IMU (LSM6DSO)                                                           */
/* ======================================================================== */

#define IMU_I2C_ADDR_7BIT             0x6Bu  /* SA0 pulled high on the Pololu carrier */
#define IMU_GYRO_SENS_MDPS_PER_LSB    35.0f  /* +/-1000 dps full scale (CTRL2_G FS=10) */
/* Measured scale trim (TEST_MODE_GYRO_SCALE, 2026-11-28): 12 x 90 deg pivots each way
 * came up ~4 deg short of 1080 in both directions -> the gyro over-reads by ~0.37 %. */
#define IMU_GYRO_SCALE_CAL            0.9963f
#define IMU_GYRO_Z_INVERT             0      /* measured 2026-11-26: 90 deg CCW by hand -> +90 */
#define IMU_CALIB_SAMPLES             1000u  /* bias average length, at 1 kHz = 1 s */
#define IMU_I2C_TIMEOUT_MS            2u
#define IMU_MAX_CONSECUTIVE_ERRORS    3u     /* failed reads in a row -> IMU lost */
#define IMU_RECOVERY_INTERVAL_MS      1000u  /* main loop retries the bus this often */

/* ======================================================================== */
/*  Start-up                                                                */
/* ======================================================================== */

#define STARTUP_COUNTDOWN_MS          2000u  /* after reset, before moving */
#define STARTUP_CALIB_DELAY_MS        500u   /* let the robot settle before gyro cal */

/* ======================================================================== */
/*  Motion (all TODO tune)                                                  */
/* ======================================================================== */

/* Forward duty = FWD_STATIC_DUTY + FWD_FF x speed (+ FWD_ACCEL_FF x accel): 300 mm/s
 * cruises at ~0.74, ~0.86 at the end of a 1500 mm/s^2 speed-up, under MOTOR_MAX_DUTY
 * (0.9). The motors give ~430 mm/s no-load at 6 V, so ~350 mm/s is
 * about the practical top. 2026-11-28: search 150 -> 300 mm/s, 500 -> 1500 mm/s^2
 * (first maze runs at 150 took ~2 s per cell); check with TEST_MODE_MOTION_FORWARD.
 * Every forward move is clamped to MAX_SPEED_MM_S. */
#define MAX_SPEED_MM_S                350.0f
#define SEARCH_SPEED_MM_S             300.0f
#define SEARCH_ACCEL_MM_S2            1500.0f
#define FAST_RUN_COUNT                3
/* 340 mm/s cruises at ~0.83 duty; at 800 mm/s^2 the speed-up ends at ~0.89 (1500 would
 * pass MOTOR_MAX_DUTY 0.9), so the fast runs accelerate more gently than the search. */
#define FAST_SPEEDS_MM_S              { 340.0f, 340.0f, 340.0f } /* one per fast run, <= MAX_SPEED_MM_S */
#define FAST_ACCEL_MM_S2              800.0f
/* Fast runs check the front wall this far into the last cell of each straight (front
 * wall ~160 mm away, ~110 mm left to the centre: room to shorten the stop by ~35 mm
 * after the ~72 mm braking distance). The search reads walls later
 * (WALL_SENSE_PAST_BOUNDARY_MM) because it needs a solid reading to map them. */
#define FAST_FRONT_CHECK_PAST_BOUNDARY_MM 20.0f
/* Moves that stop at a front wall re-aim their end on every front reading closer than
 * this (search and fast runs), so they stop on the wall instead of creeping after. */
#define FRONT_TRACK_MAX_MM            150.0f
/* motion_stop_at_front_wall() leaves errors smaller than this alone (no creep move). */
#define FRONT_WALL_ALIGN_TOLERANCE_MM 3.0f
#define CREEP_SPEED_MM_S              80.0f   /* front wall alignment */

/* Rotation duty = ROT_STATIC_DUTY + ROT_FF x rate (0.12 + 0.0021 x deg/s): 300 deg/s
 * needs ~0.75, + PID and the forward hold (0.08) stays under MOTOR_MAX_DUTY (0.9);
 * 360 deg/s would need ~0.88 before any correction. 2026-11-28: 180 -> 300 deg/s,
 * 1000 -> 2500 deg/s^2 (a 90 deg pivot ~0.68 s -> ~0.42 s); check with
 * TEST_MODE_MOTION_TURN. */
#define TURN_SPEED_DEG_S              300.0f
#define TURN_ACCEL_DEG_S2             2000.0f /* 2500 -> 2000 with ROT_ACCEL_FF: ~0.87 duty at the end of the speed-up */

/* Smooth turns (fast runs): a 90 deg turn driven at constant forward speed through the
 * corner cell; the fast-run straights brake from FAST_SPEEDS to this speed just before
 * it and speed up again after. The turn profile (rate, acceleration) at
 * SMOOTH_TURN_SPEED_MM_S sets how far before the cell centre the turn starts (and
 * after it, it ends); motion computes it at start-up (~129 mm with these values,
 * inside the 131 mm half cell).
 * Speed limit: the outer wheels run ~1.4x the centre speed in a half-cell turn, so
 * 340 mm/s would need ~470 mm/s at the outer wheels (> the ~430 mm/s no-load top).
 * Measured 2026-11-28 at 200 mm/s / 110 deg/s: forward 0.52 + turning 0.20 duty
 * (~0.0018 per deg/s, no static part needed). At 240 mm/s / 120 deg/s: ~0.82, ~0.88 at
 * the start of the turn - about the limit under MOTOR_MAX_DUTY (0.9). */
#define SMOOTH_TURN_SPEED_MM_S        240.0f
#define SMOOTH_TURN_RATE_DEG_S        120.0f
#define SMOOTH_TURN_ACCEL_DEG_S2      1000.0f
/* Rotation static duty during a smooth turn (the pivot's ROT_STATIC_DUTY is for
 * breaking the tires loose from standstill). Tune from the recorded test. */
#define SMOOTH_ROT_STATIC_DUTY        0.0f
/* Shifts where the turn starts: + = later (deeper into the corner cell). Tune so the
 * mouse comes out of the turn centred in the new corridor. */
#define SMOOTH_TURN_ENTRY_TRIM_MM     14.0f  /* 240 mm/s test 2026-11-28: came out 14 mm on the inside */
/* 1 = fast runs use smooth turns (straights at FAST_SPEEDS, braking to
 * SMOOTH_TURN_SPEED_MM_S for each turn); 0 = stop and pivot at every turn. */
#define FAST_SMOOTH_TURNS             1

/* Forward position PID: output is duty (fraction of full PWM). TODO tune. */
#define FWD_KP_PER_MM                 0.008f  /* 0.004 -> 0.008 (2026-11-27) */
#define FWD_KI_PER_MM_S               0.04f   /* finishes the last mm against static friction (0.02 left 2.2 mm after 1 s) */
#define FWD_KD_PER_MM_S               0.0001f
/* Feed-forward: duty = FWD_STATIC_DUTY (while the setpoint moves) + FWD_FF x speed
 * + FWD_ACCEL_FF x setpoint acceleration. Recorded runs (floor, battery): 0.27 duty holds
 * 100 mm/s (2026-11-27), ~0.73 holds 300 mm/s (2026-11-28); the mouse stays stuck below
 * ~0.09-0.10 duty (static friction). 0.09 + 0.0018 x v fitted 100 mm/s but left the PID
 * to find 0.1 at 300; 0.08 + 0.0022 x v fits both (0.30 / 0.74).
 * Without an acceleration term the 1500 mm/s^2 2-cell run lagged 11 mm while speeding up
 * and ran 7.7 mm past the stop (duty only fell with speed, never below it to brake).
 * FWD_ACCEL_FF FIRST GUESS (2026-11-28): ~0.12 duty at 1500 mm/s^2 (motor time
 * constant ~0.04 s x 0.0022). Tune from the recorded forward test. */
#define FWD_STATIC_DUTY               0.08f
#define FWD_FF_PER_MM_S               0.0022f
#define FWD_ACCEL_FF_PER_MM_S2        0.00008f

/* Rotation (heading) PID: output is duty difference. TODO tune. */
#define ROT_KP_PER_DEG                0.015f  /* 0.006 -> 0.015 (2026-11-27): turns stuck 5-15 deg off */
#define ROT_KI_PER_DEG_S              0.08f   /* breaks the ~0.12-0.2 duty pivot static friction */
#define ROT_KD_PER_DEG_S              0.0002f
/* Rotation feed-forward, same form as forward: ROT_STATIC_DUTY while the setpoint
 * turns + ROT_FF x deg/s. FIRST GUESS (2026-11-27): 1 deg/s = 0.87 mm/s at each wheel
 * (track 100 mm) x 0.0018 forward ff = 0.0016; pivoting scrubs the tires sideways, so
 * the static part is guessed above the forward 0.09. Tune from the recorded turn test. */
#define ROT_STATIC_DUTY               0.12f
#define ROT_FF_PER_DEG_S              0.0021f /* 0.0016 lagged up to 9.6 deg; turn needed ~0.49 duty at 180 deg/s */
/* Rotation acceleration feed-forward, same idea as FWD_ACCEL_FF. FIRST GUESS
 * (2026-11-28): ~0.12 duty at 2000 deg/s^2. Tune from the recorded turn test. */
#define ROT_ACCEL_FF_PER_DEG_S2       0.00006f
/* Forward position hold during pivots: P only, capped (rotation has priority). */
#define FWD_HOLD_IN_TURN_MAX_DUTY     0.08f

/* Wall-centring on straights: heading offset (deg, added to the gyro heading target)
 * per mm off-centre, from the side sensors (both walls: half of R - L; one wall: its
 * distance vs SIDE_WALL_NOMINAL_MM). 0 = disabled. The mouse drifts sideways at
 * speed x sin(offset), so the pull-in time constant is ~1 / (speed x KP x pi/180):
 * 0.3 deg/mm at 100 mm/s -> ~2 s (slower at first: the 5 deg cap holds from 17 mm).
 * The side sensors sit ~41 mm ahead of the turning centre, which adds damping.
 * FIRST VALUE (2026-11-27), tune with TEST_MODE_WALL_CENTER. */
#define WALL_CENTER_KP_DEG_PER_MM     0.3f
#define WALL_CENTER_MAX_DEG           5.0f
/* Which side readings centring may use. A side sensor passing a wall end or a gap
 * (posts, missing walls, joints in the practice maze) swings by 30-50 mm over ~40 mm
 * of travel; steering on that threw the heading 7 deg off (2026-11-27). A reading is
 * used only if it is within WALL_CENTER_MAX_OFFSET_MM of SIDE_WALL_NOMINAL_MM, it is
 * within WALL_CENTER_EDGE_MM of its own WALL_CENTER_FILTER_MS average (real sideways
 * drift is < 10 mm/s, an edge is 40-250 mm/s), and the last rejected reading on that
 * side is at least WALL_CENTER_HOLDOFF_MM of travel behind. With no usable side the
 * mouse holds its gyro heading. */
#define WALL_CENTER_MAX_OFFSET_MM     35.0f
#define WALL_CENTER_EDGE_MM           2.0f
#define WALL_CENTER_FILTER_MS         50.0f
#define WALL_CENTER_HOLDOFF_MM        30.0f
/* While no side is usable, keep the last steering offset for this much travel (a
 * joint or post gap is ~40-70 mm), then hold the gyro heading. Dropping the offset at
 * once turned the mouse back toward the wall in every gap (2026-11-27). */
#define WALL_CENTER_GAP_HOLD_MM       80.0f
/* Heading trim: while centring steers from a real reading, the gyro heading target
 * moves toward the steering offset at this rate (1/s). This lines the gyro heading up
 * with the walls: a mouse placed 2 deg skew otherwise settles ~7 mm off-centre (steer
 * 2 deg / KP 0.3), and gyro drift over a run would skew the turns. Keep it several
 * times slower than the centring itself (~0.5/s at 100 mm/s) or the mouse weaves.
 * 0 = off. */
#define WALL_HEADING_TRIM_PER_S       0.25f  /* 0.15 trimmed only 1.3 deg of a ~3 deg skew in 5 s; 0.25 ~ damping 0.7 at 100 mm/s */
#define SIDE_WALL_NOMINAL_MM          69.0f   /* side sensor reading when centred (L 69, R 69 mm; 2026-11-27) */

/* Front wall alignment: distance the front sensor reads when the mouse is centred in
 * a cell with a wall ahead (measured 2026-11-27: 49 mm, raw ~1030 - well past the
 * sensor's 20 mm peak, so the reading is unambiguous). */
#define FRONT_WALL_CENTERED_MM        49.0f
#define FRONT_WALL_MAX_CORRECTION_MM  40.0f

/* Safety: abort the move (motors off) if tracking error grows past these. Catches
 * wrong motor/encoder/gyro signs on the first runs. */
#define MOTION_MAX_FWD_ERROR_MM       60.0f
#define MOTION_MAX_ROT_ERROR_DEG      45.0f
/* Fault (motors off) when the front sensor reads closer than this while the forward
 * setpoint moves forward: the mouse is about to drive into a wall. Centred in a cell
 * the front wall reads FRONT_WALL_CENTERED_MM (49), so 30 = ~19 mm past the centre,
 * with the nose ~33 mm from the wall. */
#define MOTION_FRONT_GUARD_MM         30.0f
/* Move timeout: turns get MOTION_TIMEOUT_MS; forward moves get twice their planned
 * time plus MOTION_TIMEOUT_MS (a fixed 10 s cut off the 1.3 m DIST_CAL run). */
#define MOTION_TIMEOUT_MS             5000u

/* ======================================================================== */
/*  Storage                                                                 */
/* ======================================================================== */

/* When 1 and a valid maze is stored in flash, skip the search and go straight to fast
 * runs. 0 = always follow the full run sequence from CLAUDE.md. */
#define APP_USE_SAVED_MAZE            0
/* How far the maze program goes, then it stops and prints the maze map:
 * APP_UNTIL_GOAL  - first search to the goal
 * APP_UNTIL_START - search to the goal, search back to the start, save the maze
 * APP_UNTIL_DONE  - the full sequence including the fast runs */
#define APP_UNTIL_GOAL                1
#define APP_UNTIL_START               2
#define APP_UNTIL_DONE                3
#define APP_RUN_UNTIL                 APP_UNTIL_DONE

/* ======================================================================== */
/*  Helpers                                                                 */
/* ======================================================================== */

/* Returns the name of the first hardware TODO the maze program needs that is still
 * 0, or 0 (NULL) if all are filled in. Pure C, defined inline so host builds can use
 * it too. (The motion test modes do not need these.) */
static inline const char *config_missing_hardware_values(void)
{
    if (MOUSE_BACK_TO_CENTER_MM <= 0.0f) return "MOUSE_BACK_TO_CENTER_MM";
    return 0;
}

#endif /* CONFIG_H */
