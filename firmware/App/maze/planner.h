/*
 * planner.h - decides where the mouse goes next.
 *
 * Pure C: no HAL, no hardware headers. The same code drives the real robot (app.c)
 * and the simulator (tools/sim).
 *
 * Search: after the walls around the current cell are recorded, the floodfill is
 * re-run with unknown walls OPEN and the mouse steps to the neighbour with the
 * smallest distance. Ties are broken front > right > left > back, so straight moves
 * are preferred.
 *
 * Fast run: the floodfill is run with unknown walls CLOSED and the descent is turned
 * into a list of moves (turns and multi-cell straights).
 */
#ifndef PLANNER_H
#define PLANNER_H

#include <stdbool.h>
#include <stdint.h>

#include "floodfill.h"
#include "maze.h"

typedef struct {
    uint8_t x;
    uint8_t y;
    dir_t heading;
} pose_t;

typedef enum {
    TARGET_GOAL = 0,
    TARGET_START = 1
} target_t;

typedef enum {
    MOVE_FORWARD = 0,     /* `cells` cells straight ahead */
    MOVE_TURN_LEFT,       /* pivot 90 degrees counter-clockwise */
    MOVE_TURN_RIGHT,      /* pivot 90 degrees clockwise */
    MOVE_TURN_AROUND      /* pivot 180 degrees */
} move_type_t;

typedef struct {
    move_type_t type;
    uint8_t cells;        /* MOVE_FORWARD only */
} move_t;

#define PLANNER_MAX_MOVES (MAZE_MAX_SIZE * MAZE_MAX_SIZE * 2)

typedef struct {
    uint16_t count;
    move_t moves[PLANNER_MAX_MOVES];
    pose_t end;           /* pose after the last move */
    uint16_t cells;       /* total cells travelled */
} path_t;

/* ---- pose helpers ---- */

pose_t pose_forward(pose_t p, int cells);
pose_t pose_turn(pose_t p, rel_dir_t turn);
bool planner_at_target(const maze_t *m, pose_t p, target_t target);

/* Floodfill toward the target. */
void planner_flood(const maze_t *m, target_t target, flood_mode_t mode, flood_t *f);

/* Best direction out of the current cell using an existing flood map.
 * Returns DIR_NONE if the cell cannot reach the target (or is already on it). */
dir_t planner_next_dir(const maze_t *m, const flood_t *f, pose_t p, flood_mode_t mode);

/* One search step: record the walls seen at pose `p`, re-flood with unknown walls open,
 * and return the direction to move next (DIR_NONE if at the target or no path exists).
 * `f` receives the updated flood map (useful for display). */
dir_t planner_search_step(maze_t *m, flood_t *f, pose_t p, target_t target,
                          bool wall_left, bool wall_front, bool wall_right);

/* Build a move list from `start` to the target. Returns false if no path exists.
 * `f` is scratch space and holds the flood map afterwards. */
bool planner_build_path(const maze_t *m, pose_t start, target_t target,
                        flood_mode_t mode, flood_t *f, path_t *out);

/* True if exploring more cannot shorten the path from start to goal, i.e. the
 * optimistic (unknown = open) and proven (unknown = closed) distances are equal.
 * `a` and `b` are scratch flood maps. */
bool planner_shortest_path_proven(const maze_t *m, flood_t *a, flood_t *b);

#endif /* PLANNER_H */
