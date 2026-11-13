/*
 * main.c - runs the firmware's maze code (firmware/App/maze) in the mms simulator.
 *
 * Same sequence as the robot (app.c): search to the goal, search back to the start,
 * then fast runs along the proven shortest path (unknown walls closed), returning to
 * the start by search after each one. Uses the real maze / floodfill / planner code;
 * only the motion and sensing are replaced by mms commands.
 *
 * Display: walls are drawn as they are discovered, every cell shows its flood
 * distance, the goal is green, visited cells are dark blue, the fast path is yellow.
 * Log output goes to stderr (mms log window).
 */
#include <stdbool.h>
#include <stdio.h>

#include "maze/floodfill.h"
#include "maze/maze.h"
#include "maze/planner.h"
#include "mms_api.h"

#define FAST_RUNS 2

static maze_t s_maze;
static flood_t s_flood;
static path_t s_path;
static pose_t s_pose;
static bool s_visited[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
static int s_cells_moved;

typedef enum { RESULT_OK, RESULT_RESET, RESULT_FAIL } result_t;

/* ---------------- display ---------------- */

static void show_walls(int x, int y)
{
    for (dir_t d = DIR_N; d <= DIR_W; d++) {
        if (maze_wall_known(&s_maze, x, y, d) && maze_has_wall(&s_maze, x, y, d)) {
            mms_set_wall(x, y, dir_to_char(d));
        }
    }
}

static void show_distances(void)
{
    char text[8];
    for (int x = 0; x < s_maze.width; x++) {
        for (int y = 0; y < s_maze.height; y++) {
            uint16_t d = s_flood.dist[x][y];
            if (d == FLOOD_INF) {
                snprintf(text, sizeof text, "-");
            } else {
                snprintf(text, sizeof text, "%u", d);
            }
            mms_set_text(x, y, text);
        }
    }
}

static void show_colors(void)
{
    mms_clear_all_color();
    for (int x = 0; x < s_maze.width; x++) {
        for (int y = 0; y < s_maze.height; y++) {
            if (maze_is_goal(&s_maze, x, y)) {
                mms_set_color(x, y, 'G');
            } else if (s_visited[x][y]) {
                mms_set_color(x, y, 'B');
            }
        }
    }
}

/* ---------------- mouse actions ---------------- */

static void turn_to(dir_t dir)
{
    switch (rel_from_dir(s_pose.heading, dir)) {
    case REL_FRONT:
        break;
    case REL_RIGHT:
        mms_turn_right();
        break;
    case REL_LEFT:
        mms_turn_left();
        break;
    case REL_BACK:
        mms_turn_right();
        mms_turn_right();
        break;
    }
    s_pose.heading = dir;
}

static bool forward(int cells)
{
    if (!mms_move_forward(cells)) {
        fprintf(stderr, "CRASH at (%u,%u)\n", s_pose.x, s_pose.y);
        return false;
    }
    for (int i = 0; i < cells; i++) {
        s_pose = pose_forward(s_pose, 1);
        if (!s_visited[s_pose.x][s_pose.y]) {
            s_visited[s_pose.x][s_pose.y] = true;
            mms_set_color(s_pose.x, s_pose.y, 'B');
        }
    }
    s_cells_moved += cells;
    return true;
}

/* Same search as app.c: sense, record, re-flood, step. */
static result_t search(target_t target)
{
    for (;;) {
        bool wl = mms_wall_left();
        bool wf = mms_wall_front();
        bool wr = mms_wall_right();
        dir_t next = planner_search_step(&s_maze, &s_flood, s_pose, target, wl, wf, wr);
        show_walls(s_pose.x, s_pose.y);
        show_distances();

        if (planner_at_target(&s_maze, s_pose, target)) {
            return RESULT_OK;
        }
        if (next == DIR_NONE) {
            fprintf(stderr, "no path from (%u,%u)\n", s_pose.x, s_pose.y);
            return RESULT_FAIL;
        }
        turn_to(next);
        if (!forward(1)) {
            return RESULT_FAIL;
        }
        if (mms_was_reset()) {
            return RESULT_RESET;
        }
    }
}

static result_t fast_run(void)
{
    if (!planner_build_path(&s_maze, s_pose, TARGET_GOAL, FLOOD_UNKNOWN_CLOSED, &s_flood,
                            &s_path)) {
        fprintf(stderr, "no proven path\n");
        return RESULT_FAIL;
    }
    show_distances();

    /* paint the path */
    pose_t p = s_pose;
    for (uint16_t i = 0; i < s_path.count; i++) {
        const move_t *mv = &s_path.moves[i];
        if (mv->type == MOVE_FORWARD) {
            for (int c = 0; c < mv->cells; c++) {
                p = pose_forward(p, 1);
                if (!maze_is_goal(&s_maze, p.x, p.y)) {
                    mms_set_color(p.x, p.y, 'Y');
                }
            }
        } else {
            rel_dir_t rel = (mv->type == MOVE_TURN_LEFT) ? REL_LEFT
                          : (mv->type == MOVE_TURN_RIGHT) ? REL_RIGHT : REL_BACK;
            p = pose_turn(p, rel);
        }
    }
    fprintf(stderr, "fast path: %u moves, %u cells\n", s_path.count, s_path.cells);

    for (uint16_t i = 0; i < s_path.count; i++) {
        const move_t *mv = &s_path.moves[i];
        switch (mv->type) {
        case MOVE_FORWARD:
            if (!forward(mv->cells)) {
                return RESULT_FAIL;
            }
            break;
        case MOVE_TURN_LEFT:   turn_to(dir_left(s_pose.heading));     break;
        case MOVE_TURN_RIGHT:  turn_to(dir_right(s_pose.heading));    break;
        case MOVE_TURN_AROUND: turn_to(dir_opposite(s_pose.heading)); break;
        }
        if (mms_was_reset()) {
            return RESULT_RESET;
        }
    }
    return RESULT_OK;
}

/* One complete run sequence. */
static result_t run(void)
{
    int w = mms_maze_width();
    int h = mms_maze_height();
    if (!maze_init(&s_maze, w, h)) {
        fprintf(stderr, "maze %dx%d is larger than MAZE_MAX_SIZE %d\n", w, h, MAZE_MAX_SIZE);
        return RESULT_FAIL;
    }
    for (int x = 0; x < MAZE_MAX_SIZE; x++) {
        for (int y = 0; y < MAZE_MAX_SIZE; y++) {
            s_visited[x][y] = false;
        }
    }
    s_pose.x = 0;
    s_pose.y = 0;
    s_pose.heading = DIR_N;
    s_visited[0][0] = true;
    s_cells_moved = 0;
    mms_clear_all_text();
    show_colors();
    fprintf(stderr, "maze %dx%d, goal cells %u\n", w, h, s_maze.goal_count);

    result_t r = search(TARGET_GOAL);
    if (r != RESULT_OK) return r;
    fprintf(stderr, "reached goal after %d cells\n", s_cells_moved);

    r = search(TARGET_START);
    if (r != RESULT_OK) return r;
    fprintf(stderr, "back at start after %d cells\n", s_cells_moved);

    flood_t a, b;
    fprintf(stderr, "shortest path %s\n",
            planner_shortest_path_proven(&s_maze, &a, &b) ? "proven" : "NOT proven yet");

    for (int i = 0; i < FAST_RUNS; i++) {
        show_colors();
        int before = s_cells_moved;
        r = fast_run();
        if (r != RESULT_OK) return r;
        fprintf(stderr, "fast run %d: %d cells\n", i + 1, s_cells_moved - before);
        r = search(TARGET_START);
        if (r != RESULT_OK) return r;
    }
    fprintf(stderr, "done\n");
    return RESULT_OK;
}

int main(void)
{
    for (;;) {
        result_t r = run();
        if (r == RESULT_RESET) {
            mms_ack_reset();
            fprintf(stderr, "reset\n");
            continue;
        }
        return (r == RESULT_OK) ? 0 : 1;
    }
}
