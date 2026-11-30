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
    APP_WAIT_KEY = 0,
    APP_COUNTDOWN,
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

/* Print a whole number of tenths as "-12.3". */
static const char *tenths_str(char *buf, int n, int v)
{
    int m = (v < 0) ? -v : v;
    snprintf(buf, (size_t)n, "%s%d.%d", (v < 0) ? "-" : "", m / 10, m % 10);
    return buf;
}

/* Search trace: one line per wall reading - where the mouse thinks it is, the walls it
 * saw (L F R, '-' = open) with the distances, and where it goes next. */
static void trace_cell(bool wl, bool wf, bool wr, dir_t next)
{
    char trim[12];
    printf("cell %u,%u %c walls %c%c%c  L%d F%d R%d mm trim %s -> %c\n", s_pose.x, s_pose.y,
           dir_to_char(s_pose.heading), wl ? 'L' : '-', wf ? 'F' : '-', wr ? 'R' : '-',
           (int)ir_sensor_mm(IR_LEFT), (int)ir_sensor_mm(IR_FRONT),
           (int)ir_sensor_mm(IR_RIGHT),
           tenths_str(trim, sizeof trim, (int)(10.0f * motion_heading_trim_deg())),
           (next == DIR_NONE) ? '?' : dir_to_char(next));
}

/* After an error: the last few seconds of the motion recorder (ring mode), every 2nd
 * sample. Positions are relative to the move origin, headings CW in degrees. */
static void print_recent_motion(void)
{
    uint16_t n = motion_record_count();
    printf("last %u ms of motion (oldest first):\n", (unsigned)(n * MOTION_REC_PERIOD_MS));
    printf("t_ms,set_mm,pos_mm,hset_deg,head_deg,L_mm,F_mm,R_mm,steer,fwd_x1000,rot_x1000\n");
    for (uint16_t i = 0; i < n; i += 2) {
        const motion_rec_t *r = motion_record_get(i);
        char a[12], b[12], c[12], d[12], e[12], f[12], g[12], h[12];
        while (telemetry_pending() > 700u) { control_heartbeat(); }
        printf("%u,%s,%s,%s,%s,%s,%s,%s,%s,%d,%d\n", (unsigned)(i * MOTION_REC_PERIOD_MS),
               tenths_str(a, sizeof a, r->set_01mm), tenths_str(b, sizeof b, r->pos_01mm),
               tenths_str(c, sizeof c, r->rset_01deg), tenths_str(d, sizeof d, r->rpos_01deg),
               tenths_str(e, sizeof e, r->irl_01mm), tenths_str(f, sizeof f, r->irf_01mm),
               tenths_str(g, sizeof g, r->irr_01mm), tenths_str(h, sizeof h, r->steer_01deg),
               r->fwd_milli, r->rot_milli);
    }
    while (telemetry_pending() > 700u) { control_heartbeat(); }
    printf("motion end (tx dropped %lu)\n", (unsigned long)telemetry_dropped());
}

static void print_pose(const char *what)
{
    printf("%s (%u,%u) %c\n", what, s_pose.x, s_pose.y, dir_to_char(s_pose.heading));
}

/* While a move is braking toward a front wall: re-aim its end on every fresh front
 * reading (they get better as the wall gets closer), so the move itself stops at
 * FRONT_WALL_CENTERED_MM. A single early correction left the mouse a few mm off and
 * motion_stop_at_front_wall() then crept the rest of the way (2026-11-28). */
static void track_front_wall(uint32_t *last_cycle)
{
    uint32_t c = ir_sensors_cycle_count();
    if (c == *last_cycle) {
        return;
    }
    *last_cycle = c;
    if (ir_wall_present(IR_FRONT) && ir_sensor_mm(IR_FRONT) < FRONT_TRACK_MAX_MM) {
        motion_end_at_front_wall();
    }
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
    trace_cell(wl, wf, wr, next);

    while (!planner_at_target(&s_maze, s_pose, target)) {
        if (next == DIR_NONE) {
            print_pose("no path from");
            return false;
        }
        dir_t before = s_pose.heading;
        if (!turn_to(next, wf)) {
            return false;
        }
        if (s_pose.heading != before) {
            /* Re-read the walls after the turn: centred in the cell (front wall at
             * 49 mm, sides at 69 mm) the readings are better than the ones taken on
             * the move, and a side wall missed then would now be straight ahead. */
            sense_walls(&wl, &wf, &wr);
            next = planner_search_step(&s_maze, &s_flood, s_pose, target, wl, wf, wr);
            trace_cell(wl, wf, wr, next);
            if (next != s_pose.heading) {
                continue; /* the map changed: turn again (or give up on DIR_NONE) */
            }
        }

        motion_start_forward(CELL_SIZE_MM, SEARCH_SPEED_MM_S, SEARCH_ACCEL_MM_S2,
                             CELL_SIZE_MM / 2.0f + WALL_SENSE_PAST_BOUNDARY_MM);
        bool stopping_at_wall = false;
        uint32_t ir_cycle = 0;
        while (motion_busy()) {
            if (stopping_at_wall) {
                track_front_wall(&ir_cycle);
            }
            control_heartbeat();
            led_update(board_millis());
            if (control_faulted()) {
                return false;
            }
            if (motion_take_boundary()) {
                s_pose = pose_forward(s_pose, 1);
                sense_walls(&wl, &wf, &wr);
                next = planner_search_step(&s_maze, &s_flood, s_pose, target, wl, wf, wr);
                trace_cell(wl, wf, wr, next);
                if (!planner_at_target(&s_maze, s_pose, target) && next == s_pose.heading) {
                    motion_extend_mm(CELL_SIZE_MM); /* keep going straight */
                } else if (wf) {
                    motion_end_at_front_wall(); /* stop on the wall, not the encoders */
                    stopping_at_wall = true;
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

/* Fast-run straight: `cells` cells at `speed_mm_s`. When the mouse is
 * FAST_FRONT_CHECK_PAST_BOUNDARY_MM into the last cell and a wall is ahead, the stop is
 * moved onto the front sensor (as in the search): uneven cells add up over a long
 * straight, and at fast-run speed the braking distance (~72 mm at 340 mm/s and
 * 800 mm/s^2) is too long to correct at the search's sense point. */
static bool fast_forward(uint16_t cells, float speed_mm_s)
{
    motion_start_forward(cells * CELL_SIZE_MM, speed_mm_s, FAST_ACCEL_MM_S2,
                         CELL_SIZE_MM / 2.0f + FAST_FRONT_CHECK_PAST_BOUNDARY_MM);
    uint16_t boundaries = 0;
    bool last_cell = false;
    uint32_t ir_cycle = 0;
    while (motion_busy()) {
        control_heartbeat();
        led_update(board_millis());
        if (control_faulted()) {
            return false;
        }
        if (motion_take_boundary() && ++boundaries == cells) {
            last_cell = true;
            if (ir_wall_present(IR_FRONT)) {
                motion_end_at_front_wall();
            }
        }
        if (last_cell) {
            track_front_wall(&ir_cycle);
        }
    }
    return motion_wait();
}

/* Print elapsed seconds since t0_ms as "label: 12.34 s". */
static void print_time(const char *label, uint32_t t0_ms)
{
    uint32_t ms = board_millis() - t0_ms;
    printf("%s: %lu.%02lu s\n", label, (unsigned long)(ms / 1000u),
           (unsigned long)((ms % 1000u) / 10u));
}

static bool is_side_turn(const move_t *mv)
{
    return mv->type == MOVE_TURN_LEFT || mv->type == MOVE_TURN_RIGHT;
}

/* Fast run with smooth turns: the path is played as batches of straights joined by
 * smooth turns (motion_run_segments), without stopping. A straight brakes to
 * SMOOTH_TURN_SPEED_MM_S, the turn starts motion_smooth_turn_offset_mm() before the
 * corner cell's centre (later by SMOOTH_TURN_ENTRY_TRIM_MM) and ends the same distance
 * past it. Turns with no straight before and after them (the turn-around at the start)
 * are pivots between batches. No front-wall corrections inside a batch. */
static motion_seg_t s_fast_segs[MOTION_MAX_SEGMENTS];

static bool run_path_smooth(const path_t *path, float speed_mm_s)
{
    const float x = motion_smooth_turn_offset_mm();
    uint16_t i = 0;
    while (i < path->count) {
        const move_t *mv = &path->moves[i];
        if (mv->type != MOVE_FORWARD) {
            /* no straight before it in this batch: pivot in place */
            dir_t d = (mv->type == MOVE_TURN_LEFT)    ? dir_left(s_pose.heading)
                    : (mv->type == MOVE_TURN_RIGHT)   ? dir_right(s_pose.heading)
                                                      : dir_opposite(s_pose.heading);
            if (!turn_to(d, ir_wall_present(IR_FRONT))) {
                return false;
            }
            i++;
            continue;
        }
        uint8_t n = 0;
        pose_t end = s_pose;
        bool after_turn = false;
        while (i < path->count && path->moves[i].type == MOVE_FORWARD &&
               n + 2u <= MOTION_MAX_SEGMENTS) {
            mv = &path->moves[i];
            /* a smooth turn needs a straight after it */
            bool turn_next = (i + 2u < path->count) && is_side_turn(&path->moves[i + 1u]) &&
                             path->moves[i + 2u].type == MOVE_FORWARD;
            float d = (float)mv->cells * CELL_SIZE_MM;
            if (after_turn) {
                d -= x;
            }
            if (turn_next) {
                d -= x - SMOOTH_TURN_ENTRY_TRIM_MM;
            }
            if (d < 1.0f) {
                d = 1.0f;
            }
            s_fast_segs[n++] = (motion_seg_t){
                .turn = false, .distance_mm = d, .max_speed_mm_s = speed_mm_s,
                .end_speed_mm_s = turn_next ? SMOOTH_TURN_SPEED_MM_S : 0.0f,
                .accel_mm_s2 = FAST_ACCEL_MM_S2 };
            end = pose_forward(end, mv->cells);
            i++;
            if (!turn_next) {
                break;
            }
            bool left = (path->moves[i].type == MOVE_TURN_LEFT);
            s_fast_segs[n++] = (motion_seg_t){ .turn = true,
                                               .dir = left ? TURN_LEFT : TURN_RIGHT };
            end.heading = left ? dir_left(end.heading) : dir_right(end.heading);
            after_turn = true;
            i++;
        }
        if (!motion_run_segments(s_fast_segs, n) || !motion_wait()) {
            printf("failed in segment %u of %u\n", (unsigned)motion_segment_index(),
                   (unsigned)n);
            return false;
        }
        s_pose = end;
    }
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
            ok = fast_forward(mv->cells, speed_mm_s);
            if (ok) {
                s_pose = pose_forward(s_pose, mv->cells);
            }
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

/* Print the maze map: --- / | wall, ... / : unknown, blank = open; S start, G goal,
 * the mouse as ^ > v <. North (y = size-1) at the top. */
static void print_maze(void)
{
    char line[4 * MAZE_SIZE_CELLS + 2];
    for (int y = MAZE_SIZE_CELLS - 1; y >= -1; y--) {
        /* wall row above row y (for y = -1: the south edge of row 0) */
        int wy = (y >= 0) ? y : 0;
        dir_t wd = (y >= 0) ? DIR_N : DIR_S;
        int n = 0;
        for (int x = 0; x < MAZE_SIZE_CELLS; x++) {
            const char *seg = !maze_wall_known(&s_maze, x, wy, wd) ? "..."
                            : maze_has_wall(&s_maze, x, wy, wd)    ? "---" : "   ";
            line[n++] = '+';
            line[n++] = seg[0]; line[n++] = seg[1]; line[n++] = seg[2];
        }
        line[n++] = '+';
        line[n] = '\0';
        while (telemetry_pending() > 700u) { control_heartbeat(); }
        printf("%s\n", line);
        if (y < 0) {
            break;
        }
        /* the cells of row y */
        n = 0;
        for (int x = 0; x < MAZE_SIZE_CELLS; x++) {
            line[n++] = !maze_wall_known(&s_maze, x, y, DIR_W) ? ':'
                      : maze_has_wall(&s_maze, x, y, DIR_W)    ? '|' : ' ';
            char c = ' ';
            if (x == s_pose.x && y == s_pose.y) {
                c = "^>v<"[s_pose.heading];
            } else if (x == 0 && y == 0) {
                c = 'S';
            } else if (maze_is_goal(&s_maze, x, y)) {
                c = 'G';
            }
            line[n++] = ' '; line[n++] = c; line[n++] = ' ';
        }
        int ex = MAZE_SIZE_CELLS - 1;
        line[n++] = !maze_wall_known(&s_maze, ex, y, DIR_E) ? ':'
                  : maze_has_wall(&s_maze, ex, y, DIR_E)    ? '|' : ' ';
        line[n] = '\0';
        while (telemetry_pending() > 700u) { control_heartbeat(); }
        printf("%s\n", line);
    }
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

/* The maze program does not start on its own: flashing or reset would otherwise
 * drive the robot off the bench. Press and RELEASE KEY to start the countdown. */
static void state_wait_key(void)
{
    static bool prompted, pressed;
#if CTRL_VARIANT != CTRL_TUNED
    /* a test controller variant must never run the maze */
    printf("WARNING: CTRL_VARIANT is %s - the maze program needs CTRL_TUNED\n",
           CTRL_VARIANT_NAME);
    fail("maze program refused: CTRL_VARIANT is not CTRL_TUNED");
    return;
#endif
    if (!prompted) {
        prompted = true;
        printf("maze program: place the robot in the start cell, back against the wall,\n"
               "then press and release KEY\n");
        led_set_pattern(LED_PATTERN_SLOW);
    }
    if (button_level() == (uint8_t)BUTTON_PRESSED_LEVEL) {
        pressed = true;
    } else if (pressed) {
        s_state = APP_COUNTDOWN;
    }
}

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
    motion_record_start_ring(); /* dumped after an error */
    uint32_t t0 = board_millis();
    if (!leave_start_wall() || !search(TARGET_GOAL)) {
        fail("search to goal failed");
        return;
    }
    print_time("search to goal time", t0);
    if (APP_RUN_UNTIL == APP_UNTIL_GOAL) {
        motion_disable();
        print_maze();
        printf("stopped at the goal (APP_RUN_UNTIL)\n");
        led_set_pattern(LED_PATTERN_SLOW);
        s_state = APP_DONE;
        return;
    }
    s_state = APP_SEARCH_TO_START;
}

static void state_search_to_start(void)
{
    printf("search to start\n");
    print_maze();
    uint32_t t0 = board_millis();
    if (!search(TARGET_START)) {
        fail("search to start failed");
        return;
    }
    print_time("search to start time", t0);
    s_state = APP_SAVE;
}

static void state_save(void)
{
    save_maze(); /* a failed save is reported but does not stop the fast runs */
    flood_t a, b;
    printf(planner_shortest_path_proven(&s_maze, &a, &b) ? "shortest path proven\n"
                                                         : "shortest path NOT proven\n");
    if (APP_RUN_UNTIL == APP_UNTIL_START) {
        print_maze();
        printf("stopped back at the start (APP_RUN_UNTIL)\n");
        led_set_pattern(LED_PATTERN_SLOW);
        s_state = APP_DONE;
        return;
    }
    s_state = APP_FAST_RUN;
}

static void state_fast_run(void)
{
    float speed = k_fast_speeds[s_fast_run_index];
    printf("fast run %d at %ld mm/s\n", s_fast_run_index + 1, (long)speed);
    /* Motors are off here (save_maze): re-measure the gyro bias, keeping the heading.
     * The bias drifts while the board warms up (~0.1 deg/s over a search, 2026-11-28). */
    wait_ms(300);
    long old_mdps = (long)(imu_bias_dps() * 1000.0f);
    imu_recalibrate_bias();
    while (imu_calibrating()) {
        control_heartbeat();
        led_update(board_millis());
    }
    char trim[12];
    printf("gyro bias %ld -> %ld mdps, heading trim %s deg\n", old_mdps,
           (long)(imu_bias_dps() * 1000.0f),
           tenths_str(trim, sizeof trim, (int)(10.0f * motion_heading_trim_deg())));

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
    uint32_t t0 = board_millis();
    bool ran = FAST_SMOOTH_TURNS ? run_path_smooth(&s_path, speed) : run_path(&s_path, speed);
    if (!ran) {
        fail("fast run failed");
        return;
    }
    print_pose("fast run reached");
    print_time("fast run time", t0);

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
    printf("controller: %s\n", CTRL_VARIANT_NAME);

    control_init();
    motion_init();
    maze_init(&s_maze, MAZE_SIZE_CELLS, MAZE_SIZE_CELLS);
    control_start();

    s_state = APP_WAIT_KEY;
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
    case APP_WAIT_KEY:        state_wait_key();        break;
    case APP_COUNTDOWN:       state_countdown();       break;
    case APP_SEARCH_TO_GOAL:  state_search_to_goal();  break;
    case APP_SEARCH_TO_START: state_search_to_start(); break;
    case APP_SAVE:            state_save();            break;
    case APP_FAST_RUN:        state_fast_run();        break;
    case APP_DONE:
        break;
    case APP_ERROR:
        if (!s_error_printed) {
            motion_record_stop();
            led_set_pattern(LED_PATTERN_ERROR);
            printf("ERROR: %s", s_error_reason);
            if (control_faulted()) {
                printf(" (control: %s)", control_fault_reason());
            }
            printf("\n");
            print_pose("at");
            print_maze();
            print_recent_motion();
            s_error_printed = true;
        }
        break;
    }
}
