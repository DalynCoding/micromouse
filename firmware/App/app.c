/*
 * app.c - see app.h.
 */
#include "app.h"

#include <stdbool.h>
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
#include "hw/storage.h"
#include "hw/telemetry.h"
#include "hw_test.h"
#include "maze/floodfill.h"
#include "maze/maze.h"
#include "maze/planner.h"

#define MAZE_STORAGE_VERSION 2u /* 2: 10 x 10 competition maze */

/* Distance from the start position (back against the wall) to the centre of (0,0). */
#define START_TO_CENTER_MM \
    (CELL_SIZE_MM / 2.0f - WALL_THICKNESS_MM / 2.0f - MOUSE_BACK_TO_CENTER_MM)

typedef enum {
    APP_COUNTDOWN = 0,
    APP_SEARCH_TO_GOAL,
    APP_SEARCH_TO_START,
    APP_SAVE,
    APP_FAST_RUN,
    APP_DONE,
    APP_ERROR
} app_state_t;

static app_state_t s_state;
static maze_t s_maze;
static flood_t s_flood;
static path_t s_path;
static pose_t s_pose;
static bool s_at_start_wall;  /* still in the start position, not yet centred */
static int s_fast_run_index;
static bool s_error_printed;
static const char *s_error_reason = "";

static const float k_fast_speeds[FAST_RUN_COUNT] = FAST_SPEEDS_MM_S;

/* ------------------------------------------------------------------------ */

static void fail(const char *reason)
{
    motion_disable();
    motors_stop();
    s_error_reason = reason;
    s_state = APP_ERROR;
}

/* Wait while keeping the heartbeat and LED going. */
static void wait_ms(uint32_t ms)
{
    uint32_t t0 = board_millis();
    while ((board_millis() - t0) < ms) {
        control_heartbeat();
        led_update(board_millis());
    }
}

/* Walls around the mouse, from a fresh IR cycle. */
static void sense_walls(bool *left, bool *front, bool *right)
{
    uint32_t c0 = ir_sensors_cycle_count();
    while (ir_sensors_cycle_count() == c0) {
        control_heartbeat();
    }
    *left = ir_wall_present(IR_LEFT);
    *front = ir_wall_present(IR_FRONT);
    *right = ir_wall_present(IR_RIGHT);
}

static bool turn_to(dir_t dir, bool front_wall)
{
    rel_dir_t rel = rel_from_dir(s_pose.heading, dir);
    if (rel == REL_FRONT) {
        return true;
    }
    if (front_wall && !motion_stop_at_front_wall()) {
        return false;
    }
    turn_t t = (rel == REL_LEFT) ? TURN_LEFT : (rel == REL_RIGHT) ? TURN_RIGHT : TURN_AROUND;
    if (!motion_turn(t)) {
        return false;
    }
    s_pose.heading = dir;
    return true;
}

static bool leave_start_wall(void)
{
    if (!s_at_start_wall) {
        return true;
    }
    if (!motion_forward_mm(START_TO_CENTER_MM, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2)) {
        return false;
    }
    s_at_start_wall = false;
    return true;
}

static void print_pose(const char *what)
{
    printf("%s (%u,%u) %c\n", what, s_pose.x, s_pose.y, dir_to_char(s_pose.heading));
}

/*
 * Floodfill search from the centre of the current cell to `target`.
 *
 * The mouse drives one cell at a time but does not stop on straights: when it crosses
 * into a new cell (cell boundary flag) it reads that cell's walls, re-floods and, if
 * the best direction is still straight ahead, extends the move by one cell. Otherwise
 * the move ends at the cell centre, the mouse pivots, and starts again.
 */
static bool search(target_t target)
{
    bool wl, wf, wr;
    sense_walls(&wl, &wf, &wr);
    dir_t next = planner_search_step(&s_maze, &s_flood, s_pose, target, wl, wf, wr);

    while (!planner_at_target(&s_maze, s_pose, target)) {
        if (next == DIR_NONE) {
            print_pose("no path from");
            return false;
        }
        if (!turn_to(next, wf)) {
            return false;
        }

        motion_start_forward(CELL_SIZE_MM, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2,
                             CELL_SIZE_MM / 2.0f + WALL_SENSE_PAST_BOUNDARY_MM);
        while (motion_busy()) {
            control_heartbeat();
            led_update(board_millis());
            if (control_faulted()) {
                return false;
            }
            if (motion_take_boundary()) {
                s_pose = pose_forward(s_pose, 1);
                sense_walls(&wl, &wf, &wr);
                next = planner_search_step(&s_maze, &s_flood, s_pose, target, wl, wf, wr);
                if (!planner_at_target(&s_maze, s_pose, target) && next == s_pose.heading) {
                    motion_extend_mm(CELL_SIZE_MM); /* keep going straight */
                }
            }
        }
        if (!motion_wait()) {
            return false;
        }
    }
    print_pose("reached");
    return true;
}

/* Drive a precomputed path (fast run). */
static bool run_path(const path_t *path, float speed_mm_s)
{
    for (uint16_t i = 0; i < path->count; i++) {
        const move_t *mv = &path->moves[i];
        bool ok = true;
        switch (mv->type) {
        case MOVE_FORWARD:
            ok = motion_forward_cells(mv->cells, speed_mm_s, FAST_ACCEL_MM_S2);
            s_pose = pose_forward(s_pose, mv->cells);
            break;
        case MOVE_TURN_LEFT:
            ok = turn_to(dir_left(s_pose.heading), ir_wall_present(IR_FRONT));
            break;
        case MOVE_TURN_RIGHT:
            ok = turn_to(dir_right(s_pose.heading), ir_wall_present(IR_FRONT));
            break;
        case MOVE_TURN_AROUND:
            ok = turn_to(dir_opposite(s_pose.heading), ir_wall_present(IR_FRONT));
            break;
        }
        if (!ok) {
            return false;
        }
    }
    return true;
}

static bool save_maze(void)
{
    motion_disable(); /* flash erase stalls the CPU for 1-2 s: motors must be off */
    wait_ms(50);
    printf("saving maze...\n");
    wait_ms(100); /* let the message go out before the CPU stalls */
    bool ok = storage_save(&s_maze, sizeof(s_maze), MAZE_STORAGE_VERSION);
    printf(ok ? "maze saved\n" : "maze save FAILED\n");
    return ok;
}

/* ------------------------------------------------------------------------ */
/* states                                                                    */
/* ------------------------------------------------------------------------ */

static void state_countdown(void)
{
    const char *missing = config_missing_hardware_values();
    if (missing != 0) {
        printf("config.h TODO not set: %s\n", missing);
        fail("hardware constants missing in config.h");
        return;
    }
    if (!imu_ok()) {
        fail("IMU not responding");
        return;
    }

    led_set_pattern(LED_PATTERN_FAST);
    printf("countdown: keep the robot still\n");
    wait_ms(STARTUP_CALIB_DELAY_MS);
    imu_start_calibration();
    uint32_t t0 = board_millis();
    while (imu_calibrating()) {
        control_heartbeat();
        led_update(board_millis());
        if ((board_millis() - t0) > 3u * IMU_CALIB_SAMPLES) {
            fail("gyro calibration timeout");
            return;
        }
    }
    long bias_mdps = (long)(imu_bias_dps() * 1000.0f);
    printf("gyro bias %ld mdps\n", bias_mdps);
    uint32_t elapsed = STARTUP_CALIB_DELAY_MS + (board_millis() - t0);
    if (elapsed < STARTUP_COUNTDOWN_MS) {
        wait_ms(STARTUP_COUNTDOWN_MS - elapsed);
    }
    led_set_pattern(LED_PATTERN_ON);

    s_pose.x = 0;
    s_pose.y = 0;
    s_pose.heading = DIR_N;
    s_at_start_wall = true;
    s_fast_run_index = 0;

    if (APP_USE_SAVED_MAZE &&
        storage_load(&s_maze, sizeof(s_maze), MAZE_STORAGE_VERSION) &&
        planner_build_path(&s_maze, s_pose, TARGET_GOAL, FLOOD_UNKNOWN_CLOSED,
                           &s_flood, &s_path)) {
        printf("using saved maze\n");
        s_state = APP_FAST_RUN;
    } else {
        s_state = APP_SEARCH_TO_GOAL;
    }
}

static void state_search_to_goal(void)
{
    printf("search to goal\n");
    if (!motion_enable()) {
        fail("motion enable failed");
        return;
    }
    if (!leave_start_wall() || !search(TARGET_GOAL)) {
        fail("search to goal failed");
        return;
    }
    s_state = APP_SEARCH_TO_START;
}

static void state_search_to_start(void)
{
    printf("search to start\n");
    if (!search(TARGET_START)) {
        fail("search to start failed");
        return;
    }
    s_state = APP_SAVE;
}

static void state_save(void)
{
    save_maze(); /* a failed save is reported but does not stop the fast runs */
    flood_t a, b;
    printf(planner_shortest_path_proven(&s_maze, &a, &b) ? "shortest path proven\n"
                                                         : "shortest path NOT proven\n");
    s_state = APP_FAST_RUN;
}

static void state_fast_run(void)
{
    float speed = k_fast_speeds[s_fast_run_index];
    printf("fast run %d at %ld mm/s\n", s_fast_run_index + 1, (long)speed);
    wait_ms(1000);

    if (!motion_enable()) {
        fail("motion enable failed");
        return;
    }
    if (!leave_start_wall()) {
        fail("leaving start failed");
        return;
    }
    if (!planner_build_path(&s_maze, s_pose, TARGET_GOAL, FLOOD_UNKNOWN_CLOSED,
                            &s_flood, &s_path)) {
        fail("no proven path to goal");
        return;
    }
    printf("path: %u moves, %u cells\n", s_path.count, s_path.cells);
    if (!run_path(&s_path, speed)) {
        fail("fast run failed");
        return;
    }
    print_pose("fast run reached");

    /* back to the start at search speed, still mapping */
    if (!search(TARGET_START)) {
        fail("return to start failed");
        return;
    }
    save_maze();

    s_fast_run_index++;
    s_state = (s_fast_run_index >= FAST_RUN_COUNT) ? APP_DONE : APP_FAST_RUN;
    if (s_state == APP_DONE) {
        printf("done\n");
        led_set_pattern(LED_PATTERN_SLOW);
    }
}

/* ------------------------------------------------------------------------ */

void app_init(void)
{
    board_safe_outputs(); /* IR emitters off, motors off - before anything else */
    board_init();
    button_init();
    led_init();
    telemetry_init();
    printf("\nmicromouse start\n");

    motors_init();
    encoders_init();
    ir_sensors_init();
    bool imu = imu_init();
    printf("imu %s (WHO_AM_I 0x%02X)\n", imu ? "ok" : "FAILED", imu_who_am_i());

    control_init();
    motion_init();
    maze_init(&s_maze, MAZE_SIZE_CELLS, MAZE_SIZE_CELLS);
    control_start();

    s_state = APP_COUNTDOWN;
    s_error_printed = false;

    if (TEST_MODE != TEST_MODE_NONE) {
        hw_test_init();
    }
}

/* Main-loop side of fault reporting: IMU bus loss / recovery and, in test modes, a
 * latched control fault (the maze program reports faults itself in APP_ERROR). */
static void report_faults(void)
{
    static uint32_t lost_seen, recovered_seen;
    static bool fault_printed;
    uint32_t lost = imu_lost_count();
    uint32_t rec = imu_recovered_count();
    if (lost != lost_seen) {
        lost_seen = lost;
        printf("IMU lost: I2C read failed %lu times in a row (bus glitch?) - recovering\n",
               (unsigned long)IMU_MAX_CONSECUTIVE_ERRORS);
    }
    if (rec != recovered_seen) {
        recovered_seen = rec;
        printf("IMU recovered (bus cleared, gyro reconfigured; heading not valid)\n");
    }
    if (TEST_MODE != TEST_MODE_NONE && control_faulted() && !fault_printed) {
        fault_printed = true;
        led_set_pattern(LED_PATTERN_ERROR);
        printf("FAULT: %s (motors stopped, reset to clear)\n", control_fault_reason());
    }
}

void app_run(void)
{
    control_heartbeat();
    led_update(board_millis());
    imu_service();
    report_faults();

    if (TEST_MODE != TEST_MODE_NONE) {
        hw_test_run();
        return;
    }

    if (control_faulted() && s_state != APP_ERROR) {
        fail(control_fault_reason());
    }

    switch (s_state) {
    case APP_COUNTDOWN:       state_countdown();       break;
    case APP_SEARCH_TO_GOAL:  state_search_to_goal();  break;
    case APP_SEARCH_TO_START: state_search_to_start(); break;
    case APP_SAVE:            state_save();            break;
    case APP_FAST_RUN:        state_fast_run();        break;
    case APP_DONE:
        break;
    case APP_ERROR:
        if (!s_error_printed) {
            led_set_pattern(LED_PATTERN_ERROR);
            printf("ERROR: %s", s_error_reason);
            if (control_faulted()) {
                printf(" (control: %s)", control_fault_reason());
            }
            printf("\n");
            print_pose("at");
            s_error_printed = true;
        }
        break;
    }
}
