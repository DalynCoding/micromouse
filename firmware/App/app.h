/*
 * app.h - top-level program: start-up and the run state machine.
 *
 * main.c (CubeMX) calls app_init() once after the peripheral init and app_run() in
 * its while(1) loop. With TEST_MODE != TEST_MODE_NONE (config.h) app_run() runs the
 * selected hardware test instead of the maze program.
 *
 * Run sequence (CLAUDE.md):
 *   reset -> COUNTDOWN (2 s LED blink + gyro bias calibration, robot must be still)
 *         -> SEARCH_TO_GOAL  (floodfill search, unknown walls open)
 *         -> SEARCH_TO_START (search back, keeps mapping)
 *         -> SAVE            (maze to flash sector 7, motors off)
 *         -> FAST_RUN x FAST_RUN_COUNT (proven path, unknown walls closed, then
 *                                       search back to the start)
 *         -> DONE
 * Any fault -> ERROR (motors off, fast LED blink, reason printed). Press reset.
 */
#ifndef APP_H
#define APP_H

/* Initialise drivers and start the 1 kHz control tick. */
void app_init(void);

/* One main-loop iteration. */
void app_run(void);

#endif /* APP_H */
