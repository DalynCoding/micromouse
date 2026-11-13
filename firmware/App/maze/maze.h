/*
 * maze.h - wall map of the maze.
 *
 * Pure C: no HAL, no hardware headers. Also built for the mms simulator (tools/sim)
 * and the host unit tests (tests/).
 *
 * Coordinates: x grows east, y grows north, cell (0,0) is the start corner and the
 * mouse starts there facing north. Each cell stores four "wall present" bits (N/E/S/W)
 * and four "wall known" bits. Walls are shared, so setting a wall also updates the
 * neighbouring cell. The outer boundary is always a known wall.
 *
 * The maze size is set at runtime (up to MAZE_MAX_SIZE) so tests can use small mazes
 * and the simulator can load any maze the hardware could see.
 */
#ifndef MAZE_H
#define MAZE_H

#include <stdbool.h>
#include <stdint.h>

#ifndef MAZE_MAX_SIZE
#define MAZE_MAX_SIZE 16
#endif

#define MAZE_MAX_GOALS 4

typedef enum {
    DIR_N = 0,
    DIR_E = 1,
    DIR_S = 2,
    DIR_W = 3,
    DIR_NONE = 4
} dir_t;

/* Direction relative to the mouse's heading */
typedef enum {
    REL_FRONT = 0,
    REL_RIGHT = 1,
    REL_BACK = 2,
    REL_LEFT = 3
} rel_dir_t;

typedef struct {
    uint8_t x;
    uint8_t y;
} cell_t;

typedef struct {
    uint8_t width;
    uint8_t height;
    uint8_t goal_count;
    cell_t goals[MAZE_MAX_GOALS];
    uint8_t cells[MAZE_MAX_SIZE][MAZE_MAX_SIZE]; /* [x][y], wall + known bits */
} maze_t;

/* ---- direction helpers ---- */

static inline dir_t dir_right(dir_t d)    { return (dir_t)((d + 1) & 3); }
static inline dir_t dir_left(dir_t d)     { return (dir_t)((d + 3) & 3); }
static inline dir_t dir_opposite(dir_t d) { return (dir_t)((d + 2) & 3); }

/* Absolute direction of a relative direction, given the heading */
static inline dir_t dir_from_rel(dir_t heading, rel_dir_t rel)
{
    return (dir_t)((heading + rel) & 3);
}

/* Relative direction of absolute direction `d`, given the heading */
static inline rel_dir_t rel_from_dir(dir_t heading, dir_t d)
{
    return (rel_dir_t)((d - heading + 4) & 3);
}

static inline int dir_dx(dir_t d) { return d == DIR_E ? 1 : (d == DIR_W ? -1 : 0); }
static inline int dir_dy(dir_t d) { return d == DIR_N ? 1 : (d == DIR_S ? -1 : 0); }

/* Single character 'n','e','s','w' (mms format) */
char dir_to_char(dir_t d);

/* ---- maze ---- */

/* Clear the maze to `width` x `height` (each 1..MAZE_MAX_SIZE), set the boundary walls
 * as known and set the goal to the centre cells (4 cells for even sizes, fewer for odd).
 * Returns false if the size is out of range (maze is then left as 1 x 1). */
bool maze_init(maze_t *m, int width, int height);

/* Replace the goal cell list (1..MAZE_MAX_GOALS cells). */
void maze_set_goals(maze_t *m, const cell_t *goals, uint8_t count);

bool maze_in_bounds(const maze_t *m, int x, int y);
bool maze_is_goal(const maze_t *m, int x, int y);

/* Wall present (true also for out-of-bounds cells). */
bool maze_has_wall(const maze_t *m, int x, int y, dir_t d);

/* Wall has been observed (or is a boundary wall). */
bool maze_wall_known(const maze_t *m, int x, int y, dir_t d);

/* Record a wall as observed (present or absent) on both sides. Boundary walls cannot be
 * removed. Returns true if this changed the map (new information). */
bool maze_set_wall(maze_t *m, int x, int y, dir_t d, bool present);

/* Record the three walls seen from cell (x,y) with the given heading. */
bool maze_update_relative(maze_t *m, int x, int y, dir_t heading,
                          bool wall_left, bool wall_front, bool wall_right);

/* True if all four walls of the cell are known. */
bool maze_cell_explored(const maze_t *m, int x, int y);

#endif /* MAZE_H */
