/*
 * floodfill.h - distance-to-target map by breadth-first search.
 *
 * Pure C: no HAL, no hardware headers.
 *
 * The BFS starts at the target cells (distance 0) and spreads through openings.
 * Unknown walls are treated as OPEN while searching (optimistic: the mouse goes and
 * looks) and as CLOSED for the fast run (only proven paths are used).
 * Cells that cannot reach a target get FLOOD_INF.
 */
#ifndef FLOODFILL_H
#define FLOODFILL_H

#include <stdint.h>

#include "maze.h"

#define FLOOD_INF 0xFFFFu

typedef enum {
    FLOOD_UNKNOWN_OPEN = 0,   /* search: unknown walls are open   */
    FLOOD_UNKNOWN_CLOSED = 1  /* fast run: unknown walls are closed */
} flood_mode_t;

typedef struct {
    uint16_t dist[MAZE_MAX_SIZE][MAZE_MAX_SIZE]; /* [x][y] */
} flood_t;

/* True if the mouse may pass from (x,y) in direction d under the given mode. */
bool flood_can_pass(const maze_t *m, int x, int y, dir_t d, flood_mode_t mode);

/* Fill `f` with the distance (in cells) from every cell to the nearest target.
 * Out-of-range targets are ignored. */
void floodfill(const maze_t *m, const cell_t *targets, uint8_t target_count,
               flood_mode_t mode, flood_t *f);

/* Convenience: target = the maze goal cells. */
void floodfill_to_goal(const maze_t *m, flood_mode_t mode, flood_t *f);

/* Convenience: target = the start cell (0,0). */
void floodfill_to_start(const maze_t *m, flood_mode_t mode, flood_t *f);

#endif /* FLOODFILL_H */
