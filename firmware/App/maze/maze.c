/*
 * maze.c - wall map storage. See maze.h.
 */
#include "maze.h"

#include <string.h>

#define WALL_BIT(d)  ((uint8_t)(1u << (d)))
#define KNOWN_BIT(d) ((uint8_t)(1u << ((d) + 4)))

char dir_to_char(dir_t d)
{
    static const char c[4] = { 'n', 'e', 's', 'w' };
    return (d <= DIR_W) ? c[d] : '?';
}

bool maze_in_bounds(const maze_t *m, int x, int y)
{
    return x >= 0 && y >= 0 && x < m->width && y < m->height;
}

static bool is_boundary(const maze_t *m, int x, int y, dir_t d)
{
    return !maze_in_bounds(m, x + dir_dx(d), y + dir_dy(d));
}

bool maze_init(maze_t *m, int width, int height)
{
    bool ok = true;
    memset(m, 0, sizeof(*m));
    if (width < 1 || height < 1 || width > MAZE_MAX_SIZE || height > MAZE_MAX_SIZE) {
        width = 1;
        height = 1;
        ok = false;
    }
    m->width = (uint8_t)width;
    m->height = (uint8_t)height;

    for (int x = 0; x < width; x++) {
        for (int y = 0; y < height; y++) {
            for (dir_t d = DIR_N; d <= DIR_W; d++) {
                if (is_boundary(m, x, y, d)) {
                    m->cells[x][y] |= (uint8_t)(WALL_BIT(d) | KNOWN_BIT(d));
                }
            }
        }
    }

    /* Goal = centre cells: 2 per axis for even sizes, 1 for odd. */
    int xs[2], ys[2], nx = 0, ny = 0;
    if (width % 2 == 0) { xs[nx++] = width / 2 - 1; }
    xs[nx++] = width / 2;
    if (height % 2 == 0) { ys[ny++] = height / 2 - 1; }
    ys[ny++] = height / 2;
    m->goal_count = 0;
    for (int i = 0; i < nx; i++) {
        for (int j = 0; j < ny; j++) {
            m->goals[m->goal_count].x = (uint8_t)xs[i];
            m->goals[m->goal_count].y = (uint8_t)ys[j];
            m->goal_count++;
        }
    }
    return ok;
}

void maze_set_goals(maze_t *m, const cell_t *goals, uint8_t count)
{
    if (count > MAZE_MAX_GOALS) {
        count = MAZE_MAX_GOALS;
    }
    m->goal_count = 0;
    for (uint8_t i = 0; i < count; i++) {
        if (maze_in_bounds(m, goals[i].x, goals[i].y)) {
            m->goals[m->goal_count++] = goals[i];
        }
    }
}

bool maze_is_goal(const maze_t *m, int x, int y)
{
    for (uint8_t i = 0; i < m->goal_count; i++) {
        if (m->goals[i].x == x && m->goals[i].y == y) {
            return true;
        }
    }
    return false;
}

bool maze_has_wall(const maze_t *m, int x, int y, dir_t d)
{
    if (!maze_in_bounds(m, x, y) || d > DIR_W) {
        return true;
    }
    return (m->cells[x][y] & WALL_BIT(d)) != 0;
}

bool maze_wall_known(const maze_t *m, int x, int y, dir_t d)
{
    if (!maze_in_bounds(m, x, y) || d > DIR_W) {
        return true;
    }
    return (m->cells[x][y] & KNOWN_BIT(d)) != 0;
}

static bool set_one_side(maze_t *m, int x, int y, dir_t d, bool present)
{
    uint8_t before = m->cells[x][y];
    uint8_t after = (uint8_t)(before | KNOWN_BIT(d));
    if (present) {
        after |= WALL_BIT(d);
    } else {
        after &= (uint8_t)~WALL_BIT(d);
    }
    m->cells[x][y] = after;
    return after != before;
}

bool maze_set_wall(maze_t *m, int x, int y, dir_t d, bool present)
{
    if (!maze_in_bounds(m, x, y) || d > DIR_W) {
        return false;
    }
    if (is_boundary(m, x, y, d)) {
        return false; /* boundary walls are fixed */
    }
    bool changed = set_one_side(m, x, y, d, present);
    changed |= set_one_side(m, x + dir_dx(d), y + dir_dy(d), dir_opposite(d), present);
    return changed;
}

bool maze_update_relative(maze_t *m, int x, int y, dir_t heading,
                          bool wall_left, bool wall_front, bool wall_right)
{
    bool changed = false;
    changed |= maze_set_wall(m, x, y, dir_from_rel(heading, REL_LEFT), wall_left);
    changed |= maze_set_wall(m, x, y, dir_from_rel(heading, REL_FRONT), wall_front);
    changed |= maze_set_wall(m, x, y, dir_from_rel(heading, REL_RIGHT), wall_right);
    return changed;
}

bool maze_cell_explored(const maze_t *m, int x, int y)
{
    if (!maze_in_bounds(m, x, y)) {
        return false;
    }
    return (m->cells[x][y] & 0xF0u) == 0xF0u;
}
