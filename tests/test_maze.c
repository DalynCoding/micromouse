/*
 * Host unit tests for firmware/App/maze (maze, floodfill, planner).
 * Plain C + assert(), no framework. Build and run with `make` in this folder.
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "maze/floodfill.h"
#include "maze/maze.h"
#include "maze/planner.h"

/* ------------------------------------------------------------------------ */
/* helpers                                                                   */
/* ------------------------------------------------------------------------ */

/*
 * Build a fully known maze from ASCII art in mms text format, north at the top:
 *
 *   +---+---+
 *   |       |      '-' / '|' = wall, ' ' = no wall
 *   +   +---+
 *   |       |
 *   +---+---+
 *
 * Rows must be 4*w+1 characters, there must be 2*h+1 rows.
 */
static void maze_from_ascii(maze_t *m, const char *const *rows, int w, int h)
{
    assert(maze_init(m, w, h));
    for (int i = 0; i < 2 * h + 1; i++) {
        assert((int)strlen(rows[i]) == 4 * w + 1);
    }
    for (int y = 0; y < h; y++) {
        int top = 2 * (h - 1 - y);     /* wall line above cell row y */
        int mid = top + 1;             /* cell line */
        for (int x = 0; x < w; x++) {
            maze_set_wall(m, x, y, DIR_N, rows[top][4 * x + 2] == '-');
            maze_set_wall(m, x, y, DIR_S, rows[top + 2][4 * x + 2] == '-');
            maze_set_wall(m, x, y, DIR_W, rows[mid][4 * x] == '|');
            maze_set_wall(m, x, y, DIR_E, rows[mid][4 * x + 4] == '|');
        }
    }
}

/* Deterministic pseudo-random perfect maze (DFS backtracker) with an open 2x2 goal
 * and the classic start cell (walls on E, S, W). Used for end-to-end search tests. */
static uint32_t rng_state;
static uint32_t rng(void)
{
    rng_state = rng_state * 1664525u + 1013904223u;
    return rng_state >> 8;
}

static void maze_random(maze_t *truth, int size, uint32_t seed)
{
    static bool visited[MAZE_MAX_SIZE][MAZE_MAX_SIZE];
    static cell_t stack[MAZE_MAX_SIZE * MAZE_MAX_SIZE];
    int sp = 0;

    rng_state = seed;
    assert(maze_init(truth, size, size));
    for (int x = 0; x < size; x++) {
        for (int y = 0; y < size; y++) {
            visited[x][y] = false;
            for (dir_t d = DIR_N; d <= DIR_W; d++) {
                maze_set_wall(truth, x, y, d, true);
            }
        }
    }
    visited[0][0] = true;
    stack[sp].x = 0;
    stack[sp].y = 0;
    sp++;
    while (sp > 0) {
        cell_t c = stack[sp - 1];
        dir_t opts[4];
        int n = 0;
        for (dir_t d = DIR_N; d <= DIR_W; d++) {
            int nx = c.x + dir_dx(d), ny = c.y + dir_dy(d);
            if (maze_in_bounds(truth, nx, ny) && !visited[nx][ny]) {
                opts[n++] = d;
            }
        }
        if (n == 0) {
            sp--;
            continue;
        }
        dir_t d = opts[rng() % (uint32_t)n];
        int nx = c.x + dir_dx(d), ny = c.y + dir_dy(d);
        maze_set_wall(truth, c.x, c.y, d, false);
        visited[nx][ny] = true;
        stack[sp].x = (uint8_t)nx;
        stack[sp].y = (uint8_t)ny;
        sp++;
    }
    /* open the inside of the goal square, plus a few extra loops */
    int g = size / 2 - 1;
    maze_set_wall(truth, g, g, DIR_N, false);
    maze_set_wall(truth, g, g, DIR_E, false);
    maze_set_wall(truth, g + 1, g + 1, DIR_S, false);
    maze_set_wall(truth, g + 1, g + 1, DIR_W, false);
    for (int i = 0; i < size; i++) {
        int x = (int)(rng() % (uint32_t)(size - 1)) + 1;
        int y = (int)(rng() % (uint32_t)(size - 1)) + 1;
        maze_set_wall(truth, x, y, DIR_W, false);
    }
    /* classic start cell: walls E, S, W, open to the north */
    maze_set_wall(truth, 0, 0, DIR_E, true);
    maze_set_wall(truth, 0, 0, DIR_N, false);
}

/* Shortest path length (cells) on the fully known true maze. */
static uint16_t true_distance(const maze_t *truth)
{
    flood_t f;
    floodfill_to_goal(truth, FLOOD_UNKNOWN_CLOSED, &f);
    return f.dist[0][0];
}

/* Run a search from `p` to `target` on `known`, sensing walls from `truth`.
 * Returns the number of cells moved; asserts it never drives through a wall. */
static int simulate_search(maze_t *known, const maze_t *truth, pose_t *p, target_t target)
{
    flood_t f;
    int steps = 0;
    for (;;) {
        bool wl = maze_has_wall(truth, p->x, p->y, dir_from_rel(p->heading, REL_LEFT));
        bool wf = maze_has_wall(truth, p->x, p->y, p->heading);
        bool wr = maze_has_wall(truth, p->x, p->y, dir_from_rel(p->heading, REL_RIGHT));
        dir_t d = planner_search_step(known, &f, *p, target, wl, wf, wr);
        if (planner_at_target(known, *p, target)) {
            return steps;
        }
        assert(d != DIR_NONE);
        /* The back wall is not sensed; it was recorded when entering the cell. */
        assert(!maze_has_wall(truth, p->x, p->y, d));
        p->heading = d;
        *p = pose_forward(*p, 1);
        steps++;
        assert(steps < 4000);
    }
}

#define RUN(test)                          \
    do {                                   \
        printf("  %-50s", #test);          \
        test();                            \
        printf("ok\n");                    \
        tests_run++;                       \
    } while (0)

static int tests_run;

/* ------------------------------------------------------------------------ */
/* maze                                                                      */
/* ------------------------------------------------------------------------ */

static void test_init_boundaries_and_goal(void)
{
    maze_t m;
    assert(maze_init(&m, 16, 16));
    for (int i = 0; i < 16; i++) {
        assert(maze_has_wall(&m, i, 0, DIR_S) && maze_wall_known(&m, i, 0, DIR_S));
        assert(maze_has_wall(&m, i, 15, DIR_N) && maze_wall_known(&m, i, 15, DIR_N));
        assert(maze_has_wall(&m, 0, i, DIR_W) && maze_wall_known(&m, 0, i, DIR_W));
        assert(maze_has_wall(&m, 15, i, DIR_E) && maze_wall_known(&m, 15, i, DIR_E));
    }
    /* interior unknown and open */
    assert(!maze_has_wall(&m, 5, 5, DIR_N));
    assert(!maze_wall_known(&m, 5, 5, DIR_N));
    /* goal = centre 4 */
    assert(m.goal_count == 4);
    assert(maze_is_goal(&m, 7, 7) && maze_is_goal(&m, 7, 8));
    assert(maze_is_goal(&m, 8, 7) && maze_is_goal(&m, 8, 8));
    assert(!maze_is_goal(&m, 6, 7) && !maze_is_goal(&m, 0, 0));
    /* out of bounds acts as a wall */
    assert(maze_has_wall(&m, -1, 0, DIR_E));
    assert(maze_has_wall(&m, 16, 3, DIR_N));
}

static void test_init_odd_and_bad_sizes(void)
{
    maze_t m;
    assert(maze_init(&m, 5, 5));
    assert(m.goal_count == 1 && maze_is_goal(&m, 2, 2));
    assert(maze_init(&m, 5, 4));
    assert(m.goal_count == 2 && maze_is_goal(&m, 2, 1) && maze_is_goal(&m, 2, 2));
    assert(!maze_init(&m, 0, 4));
    assert(!maze_init(&m, MAZE_MAX_SIZE + 1, 4));
    assert(m.width == 1 && m.height == 1);
}

static void test_wall_is_shared(void)
{
    maze_t m;
    maze_init(&m, 16, 16);
    assert(maze_set_wall(&m, 3, 3, DIR_E, true));
    assert(maze_has_wall(&m, 3, 3, DIR_E) && maze_wall_known(&m, 3, 3, DIR_E));
    assert(maze_has_wall(&m, 4, 3, DIR_W) && maze_wall_known(&m, 4, 3, DIR_W));
    assert(!maze_set_wall(&m, 3, 3, DIR_E, true)); /* no new information */

    assert(maze_set_wall(&m, 4, 3, DIR_W, false));
    assert(!maze_has_wall(&m, 3, 3, DIR_E) && maze_wall_known(&m, 3, 3, DIR_E));

    assert(maze_set_wall(&m, 6, 6, DIR_N, false)); /* known open is new information */
    assert(maze_wall_known(&m, 6, 7, DIR_S) && !maze_has_wall(&m, 6, 7, DIR_S));

    /* other walls untouched */
    assert(!maze_wall_known(&m, 3, 3, DIR_N));
    assert(!maze_wall_known(&m, 4, 3, DIR_E));
}

static void test_boundary_cannot_be_removed(void)
{
    maze_t m;
    maze_init(&m, 16, 16);
    assert(!maze_set_wall(&m, 0, 0, DIR_W, false));
    assert(maze_has_wall(&m, 0, 0, DIR_W));
    assert(!maze_set_wall(&m, 15, 15, DIR_N, false));
    assert(maze_has_wall(&m, 15, 15, DIR_N));
}

static void test_update_relative(void)
{
    maze_t m;
    maze_init(&m, 16, 16);
    /* heading east: left = north, front = east, right = south */
    maze_update_relative(&m, 2, 2, DIR_E, true, false, true);
    assert(maze_has_wall(&m, 2, 2, DIR_N));
    assert(!maze_has_wall(&m, 2, 2, DIR_E) && maze_wall_known(&m, 2, 2, DIR_E));
    assert(maze_has_wall(&m, 2, 2, DIR_S));
    assert(!maze_wall_known(&m, 2, 2, DIR_W)); /* behind: not sensed */
    assert(!maze_cell_explored(&m, 2, 2));
    maze_set_wall(&m, 2, 2, DIR_W, false);
    assert(maze_cell_explored(&m, 2, 2));
}

static void test_direction_helpers(void)
{
    assert(dir_right(DIR_W) == DIR_N && dir_left(DIR_N) == DIR_W);
    assert(dir_opposite(DIR_E) == DIR_W);
    assert(dir_from_rel(DIR_S, REL_LEFT) == DIR_E);
    assert(rel_from_dir(DIR_S, DIR_E) == REL_LEFT);
    assert(rel_from_dir(DIR_N, DIR_S) == REL_BACK);
    assert(dir_to_char(DIR_W) == 'w');
}

/* ------------------------------------------------------------------------ */
/* floodfill                                                                 */
/* ------------------------------------------------------------------------ */

static void test_flood_empty_maze(void)
{
    maze_t m;
    flood_t f;
    maze_init(&m, 4, 4); /* goal = (1,1) (1,2) (2,1) (2,2) */
    floodfill_to_goal(&m, FLOOD_UNKNOWN_OPEN, &f);
    assert(f.dist[1][1] == 0 && f.dist[2][2] == 0);
    assert(f.dist[0][0] == 2 && f.dist[3][3] == 2);
    assert(f.dist[0][1] == 1 && f.dist[3][0] == 2);
    /* outside the maze stays INF */
    assert(f.dist[4][0] == FLOOD_INF);
}

static void test_flood_handmade(void)
{
    /* 3x3, goal (1,1). A wall forces a detour from the start. */
    static const char *const rows[] = {
        "+---+---+---+",
        "|           |",
        "+   +   +   +",
        "|   |       |",
        "+   +---+   +",
        "|   |       |",
        "+---+---+---+",
    };
    maze_t m;
    flood_t f;
    maze_from_ascii(&m, rows, 3, 3);
    assert(m.goal_count == 1 && maze_is_goal(&m, 1, 1));
    floodfill_to_goal(&m, FLOOD_UNKNOWN_CLOSED, &f);
    /* expected distances, printed north row first:
     *   2 1 2
     *   3 0 1
     *   4 3 2   ((0,0) must go up the west side and over the top) */
    assert(f.dist[1][1] == 0);
    assert(f.dist[2][1] == 1 && f.dist[1][2] == 1);
    assert(f.dist[0][2] == 2 && f.dist[2][2] == 2 && f.dist[2][0] == 2);
    assert(f.dist[0][1] == 3 && f.dist[1][0] == 3);
    assert(f.dist[0][0] == 4);
}

static void test_flood_unknown_open_vs_closed(void)
{
    maze_t m;
    flood_t f;
    maze_init(&m, 4, 4);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_CLOSED, &f);
    assert(f.dist[0][0] == FLOOD_INF); /* nothing proven yet */
    assert(f.dist[1][1] == 0);

    /* prove a route (0,0) -> (0,1) -> (1,1) */
    maze_set_wall(&m, 0, 0, DIR_N, false);
    maze_set_wall(&m, 0, 1, DIR_E, false);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_CLOSED, &f);
    assert(f.dist[0][1] == 1 && f.dist[0][0] == 2);
    assert(f.dist[3][3] == FLOOD_INF);

    /* a known wall blocks both modes */
    maze_set_wall(&m, 0, 1, DIR_E, true);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_CLOSED, &f);
    assert(f.dist[0][0] == FLOOD_INF);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_OPEN, &f);
    assert(f.dist[0][1] == 2 && f.dist[0][0] == 2); /* (0,0) via (1,0) */
}

static void test_flood_unreachable_goal(void)
{
    maze_t m;
    flood_t f;
    maze_init(&m, 5, 5); /* goal (2,2) */
    for (dir_t d = DIR_N; d <= DIR_W; d++) {
        maze_set_wall(&m, 2, 2, d, true);
    }
    floodfill_to_goal(&m, FLOOD_UNKNOWN_OPEN, &f);
    assert(f.dist[2][2] == 0);
    assert(f.dist[0][0] == FLOOD_INF && f.dist[2][3] == FLOOD_INF);
}

static void test_flood_to_start(void)
{
    maze_t m;
    flood_t f;
    maze_init(&m, 16, 16);
    floodfill_to_start(&m, FLOOD_UNKNOWN_OPEN, &f);
    assert(f.dist[0][0] == 0 && f.dist[15][15] == 30 && f.dist[7][8] == 15);
}

/* ------------------------------------------------------------------------ */
/* planner                                                                   */
/* ------------------------------------------------------------------------ */

static void test_planner_prefers_straight(void)
{
    maze_t m;
    flood_t f;
    maze_init(&m, 4, 4);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_OPEN, &f);
    /* at (0,0) north (0,1) and east (1,0) are both distance 1 */
    pose_t p = { 0, 0, DIR_N };
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_N);
    p.heading = DIR_E;
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_E);
    /* facing away: right before left. Facing south, right = west (wall), so the
     * candidates are east (left) and north (back); left wins over back. */
    p.heading = DIR_S;
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_E);
    p.heading = DIR_W;
    /* facing west: right = north, left = south (wall), back = east -> right wins */
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_N);
}

static void test_planner_right_before_left(void)
{
    /* 3x3, goals in both top corners, wall straight ahead of the mouse at (1,0). */
    maze_t m;
    flood_t f;
    maze_init(&m, 3, 3);
    const cell_t goals[2] = { { 0, 2 }, { 2, 2 } };
    maze_set_goals(&m, goals, 2);
    maze_set_wall(&m, 1, 0, DIR_N, true);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_OPEN, &f);
    pose_t p = { 1, 0, DIR_N };
    assert(f.dist[0][0] == f.dist[2][0]);
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_E);
}

static void test_planner_picks_lower_distance_over_straight(void)
{
    maze_t m;
    flood_t f;
    maze_init(&m, 16, 16);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_OPEN, &f);
    /* at (0,7) facing south: straight goes away from the goal, east goes toward it */
    pose_t p = { 0, 7, DIR_S };
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_E);
}

static void test_planner_respects_walls_and_goal(void)
{
    maze_t m;
    flood_t f;
    maze_init(&m, 4, 4);
    maze_set_wall(&m, 0, 0, DIR_N, true);
    floodfill_to_goal(&m, FLOOD_UNKNOWN_OPEN, &f);
    pose_t p = { 0, 0, DIR_N };
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_E);
    p.x = 1;
    p.y = 1;
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_OPEN) == DIR_NONE); /* at goal */

    /* closed mode: unknown walls cannot be used */
    floodfill_to_goal(&m, FLOOD_UNKNOWN_CLOSED, &f);
    p.x = 0;
    p.y = 0;
    assert(planner_next_dir(&m, &f, p, FLOOD_UNKNOWN_CLOSED) == DIR_NONE);
}

static void test_build_path_compresses_straights(void)
{
    /* 5x5 with a single corridor:  (0,0) north to (0,3), east to (2,3), south to (2,2) */
    static const char *const rows[] = {
        "+---+---+---+---+---+",
        "|   |   |   |   |   |",
        "+---+---+---+---+---+",
        "|           |   |   |",
        "+   +---+   +---+---+",
        "|   |   |   |   |   |",
        "+   +---+---+---+---+",
        "|   |   |   |   |   |",
        "+   +---+---+---+---+",
        "|   |   |   |   |   |",
        "+---+---+---+---+---+",
    };
    maze_t m;
    flood_t f;
    path_t path;
    maze_from_ascii(&m, rows, 5, 5);
    pose_t start = { 0, 0, DIR_N };
    assert(planner_build_path(&m, start, TARGET_GOAL, FLOOD_UNKNOWN_CLOSED, &f, &path));
    assert(path.count == 5);
    assert(path.moves[0].type == MOVE_FORWARD && path.moves[0].cells == 3);
    assert(path.moves[1].type == MOVE_TURN_RIGHT);
    assert(path.moves[2].type == MOVE_FORWARD && path.moves[2].cells == 2);
    assert(path.moves[3].type == MOVE_TURN_RIGHT);
    assert(path.moves[4].type == MOVE_FORWARD && path.moves[4].cells == 1);
    assert(path.cells == 6);
    assert(path.end.x == 2 && path.end.y == 2 && path.end.heading == DIR_S);

    /* and back to the start from the goal facing south: turn around first */
    assert(planner_build_path(&m, path.end, TARGET_START, FLOOD_UNKNOWN_CLOSED, &f, &path));
    assert(path.moves[0].type == MOVE_TURN_AROUND);
    assert(path.moves[1].type == MOVE_FORWARD && path.moves[1].cells == 1);
    assert(path.moves[2].type == MOVE_TURN_LEFT);
    assert(path.end.x == 0 && path.end.y == 0 && path.end.heading == DIR_S);

    /* block the corridor: no path */
    maze_set_wall(&m, 1, 3, DIR_E, true);
    assert(!planner_build_path(&m, start, TARGET_GOAL, FLOOD_UNKNOWN_CLOSED, &f, &path));
}

static void test_search_end_to_end(void)
{
    /* Search to the goal and back on several random 16x16 mazes, then check the fast
     * path is as short as the true shortest path once it is proven. */
    for (uint32_t seed = 1; seed <= 20; seed++) {
        maze_t truth, known;
        flood_t f, a, b;
        path_t path;
        maze_random(&truth, 16, seed);
        uint16_t shortest = true_distance(&truth);
        assert(shortest != FLOOD_INF);

        maze_init(&known, 16, 16);
        pose_t p = { 0, 0, DIR_N };
        int out = simulate_search(&known, &truth, &p, TARGET_GOAL);
        assert(maze_is_goal(&known, p.x, p.y));
        int back = simulate_search(&known, &truth, &p, TARGET_START);
        assert(p.x == 0 && p.y == 0);
        assert(out >= shortest && back >= shortest);

        /* the proven path exists and is never shorter than the truth */
        assert(planner_build_path(&known, p, TARGET_GOAL, FLOOD_UNKNOWN_CLOSED, &f, &path));
        assert(path.cells >= shortest);
        if (planner_shortest_path_proven(&known, &a, &b)) {
            assert(path.cells == shortest);
        }
    }
}

int main(void)
{
    printf("maze tests\n");
    RUN(test_init_boundaries_and_goal);
    RUN(test_init_odd_and_bad_sizes);
    RUN(test_wall_is_shared);
    RUN(test_boundary_cannot_be_removed);
    RUN(test_update_relative);
    RUN(test_direction_helpers);
    printf("floodfill tests\n");
    RUN(test_flood_empty_maze);
    RUN(test_flood_handmade);
    RUN(test_flood_unknown_open_vs_closed);
    RUN(test_flood_unreachable_goal);
    RUN(test_flood_to_start);
    printf("planner tests\n");
    RUN(test_planner_prefers_straight);
    RUN(test_planner_right_before_left);
    RUN(test_planner_picks_lower_distance_over_straight);
    RUN(test_planner_respects_walls_and_goal);
    RUN(test_build_path_compresses_straights);
    RUN(test_search_end_to_end);
    printf("all %d tests passed\n", tests_run);
    return 0;
}
