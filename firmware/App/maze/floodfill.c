/*
 * floodfill.c - BFS distance map. See floodfill.h.
 */
#include "floodfill.h"

bool flood_can_pass(const maze_t *m, int x, int y, dir_t d, flood_mode_t mode)
{
    if (!maze_in_bounds(m, x + dir_dx(d), y + dir_dy(d))) {
        return false;
    }
    if (maze_has_wall(m, x, y, d)) {
        return false;
    }
    if (mode == FLOOD_UNKNOWN_CLOSED && !maze_wall_known(m, x, y, d)) {
        return false;
    }
    return true;
}

void floodfill(const maze_t *m, const cell_t *targets, uint8_t target_count,
               flood_mode_t mode, flood_t *f)
{
    /* Each cell is queued at most once, so a fixed array of all cells is enough. */
    static cell_t queue[MAZE_MAX_SIZE * MAZE_MAX_SIZE];
    unsigned head = 0, tail = 0;

    for (int x = 0; x < MAZE_MAX_SIZE; x++) {
        for (int y = 0; y < MAZE_MAX_SIZE; y++) {
            f->dist[x][y] = FLOOD_INF;
        }
    }

    for (uint8_t i = 0; i < target_count; i++) {
        cell_t c = targets[i];
        if (maze_in_bounds(m, c.x, c.y) && f->dist[c.x][c.y] == FLOOD_INF) {
            f->dist[c.x][c.y] = 0;
            queue[tail++] = c;
        }
    }

    while (head < tail) {
        cell_t c = queue[head++];
        uint16_t next = (uint16_t)(f->dist[c.x][c.y] + 1u);
        for (dir_t d = DIR_N; d <= DIR_W; d++) {
            if (!flood_can_pass(m, c.x, c.y, d, mode)) {
                continue;
            }
            int nx = c.x + dir_dx(d);
            int ny = c.y + dir_dy(d);
            if (f->dist[nx][ny] == FLOOD_INF) {
                f->dist[nx][ny] = next;
                queue[tail].x = (uint8_t)nx;
                queue[tail].y = (uint8_t)ny;
                tail++;
            }
        }
    }
}

void floodfill_to_goal(const maze_t *m, flood_mode_t mode, flood_t *f)
{
    floodfill(m, m->goals, m->goal_count, mode, f);
}

void floodfill_to_start(const maze_t *m, flood_mode_t mode, flood_t *f)
{
    const cell_t start = { 0, 0 };
    floodfill(m, &start, 1, mode, f);
}
