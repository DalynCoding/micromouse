/*
 * planner.c - next-move selection and fast-run path building. See planner.h.
 */
#include "planner.h"

pose_t pose_forward(pose_t p, int cells)
{
    p.x = (uint8_t)(p.x + dir_dx(p.heading) * cells);
    p.y = (uint8_t)(p.y + dir_dy(p.heading) * cells);
    return p;
}

pose_t pose_turn(pose_t p, rel_dir_t turn)
{
    p.heading = dir_from_rel(p.heading, turn);
    return p;
}

bool planner_at_target(const maze_t *m, pose_t p, target_t target)
{
    if (target == TARGET_START) {
        return p.x == 0 && p.y == 0;
    }
    return maze_is_goal(m, p.x, p.y);
}

void planner_flood(const maze_t *m, target_t target, flood_mode_t mode, flood_t *f)
{
    if (target == TARGET_START) {
        floodfill_to_start(m, mode, f);
    } else {
        floodfill_to_goal(m, mode, f);
    }
}

dir_t planner_next_dir(const maze_t *m, const flood_t *f, pose_t p, flood_mode_t mode)
{
    /* Tie-break order: straight first, then right, left, back. */
    static const rel_dir_t order[4] = { REL_FRONT, REL_RIGHT, REL_LEFT, REL_BACK };

    uint16_t here = f->dist[p.x][p.y];
    if (here == FLOOD_INF || here == 0) {
        return DIR_NONE;
    }

    dir_t best = DIR_NONE;
    uint16_t best_dist = here; /* must strictly improve */
    for (int i = 0; i < 4; i++) {
        dir_t d = dir_from_rel(p.heading, order[i]);
        if (!flood_can_pass(m, p.x, p.y, d, mode)) {
            continue;
        }
        uint16_t nd = f->dist[p.x + dir_dx(d)][p.y + dir_dy(d)];
        if (nd < best_dist) {
            best_dist = nd;
            best = d;
        }
    }
    return best;
}

dir_t planner_search_step(maze_t *m, flood_t *f, pose_t p, target_t target,
                          bool wall_left, bool wall_front, bool wall_right)
{
    maze_update_relative(m, p.x, p.y, p.heading, wall_left, wall_front, wall_right);
    planner_flood(m, target, FLOOD_UNKNOWN_OPEN, f);
    return planner_next_dir(m, f, p, FLOOD_UNKNOWN_OPEN);
}

static bool push_move(path_t *out, move_type_t type, uint8_t cells)
{
    if (out->count >= PLANNER_MAX_MOVES) {
        return false;
    }
    out->moves[out->count].type = type;
    out->moves[out->count].cells = cells;
    out->count++;
    return true;
}

bool planner_build_path(const maze_t *m, pose_t start, target_t target,
                        flood_mode_t mode, flood_t *f, path_t *out)
{
    out->count = 0;
    out->cells = 0;
    out->end = start;

    planner_flood(m, target, mode, f);
    if (f->dist[start.x][start.y] == FLOOD_INF) {
        return false;
    }

    pose_t p = start;
    uint8_t run = 0;
    /* Each step strictly lowers the distance, so this terminates. */
    while (!planner_at_target(m, p, target)) {
        dir_t d = planner_next_dir(m, f, p, mode);
        if (d == DIR_NONE) {
            return false;
        }
        rel_dir_t rel = rel_from_dir(p.heading, d);
        if (rel != REL_FRONT) {
            if (run > 0 && !push_move(out, MOVE_FORWARD, run)) {
                return false;
            }
            run = 0;
            move_type_t t = (rel == REL_LEFT) ? MOVE_TURN_LEFT
                          : (rel == REL_RIGHT) ? MOVE_TURN_RIGHT
                          : MOVE_TURN_AROUND;
            if (!push_move(out, t, 0)) {
                return false;
            }
            p.heading = d;
        }
        p = pose_forward(p, 1);
        run++;
        out->cells++;
    }
    if (run > 0 && !push_move(out, MOVE_FORWARD, run)) {
        return false;
    }
    out->end = p;
    return true;
}

bool planner_shortest_path_proven(const maze_t *m, flood_t *a, flood_t *b)
{
    floodfill_to_goal(m, FLOOD_UNKNOWN_OPEN, a);
    floodfill_to_goal(m, FLOOD_UNKNOWN_CLOSED, b);
    return b->dist[0][0] != FLOOD_INF && a->dist[0][0] == b->dist[0][0];
}
