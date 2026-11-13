/*
 * profile.c - see profile.h.
 */
#include "control/profile.h"

#include <math.h>

/* Minimum setpoint speed while short of the target, as a fraction of max_speed, so the
 * last few micrometres are always covered even when end_speed = 0. */
#define MIN_SPEED_FRACTION 0.02f

void profile_reset(profile_t *p)
{
    p->distance = 0.0f;
    p->max_speed = 0.0f;
    p->end_speed = 0.0f;
    p->accel = 0.0f;
    p->position = 0.0f;
    p->speed = 0.0f;
    p->accel_now = 0.0f;
    p->done = true;
}

void profile_start(profile_t *p, float distance, float max_speed, float end_speed,
                   float accel, float start_speed)
{
    p->distance = distance;
    p->max_speed = fabsf(max_speed);
    p->end_speed = fabsf(end_speed);
    p->accel = fabsf(accel);
    p->position = 0.0f;
    p->speed = (distance < 0.0f) ? -fabsf(start_speed) : fabsf(start_speed);
    p->accel_now = 0.0f;
    p->done = (distance == 0.0f);
}

void profile_extend(profile_t *p, float extra)
{
    p->distance += extra;
    if (fabsf(p->distance) > fabsf(p->position)) {
        p->done = false;
    }
}

void profile_set_end_speed(profile_t *p, float end_speed)
{
    p->end_speed = fabsf(end_speed);
}

float profile_remaining(const profile_t *p)
{
    return p->distance - p->position;
}

bool profile_step(profile_t *p, float dt_s)
{
    if (p->done) {
        p->accel_now = 0.0f;
        return false;
    }

    float sign = (p->distance < 0.0f) ? -1.0f : 1.0f;
    float remaining = sign * (p->distance - p->position); /* >= 0 while running */
    float v = sign * p->speed;                            /* along the move */

    float v_accel = v + p->accel * dt_s;
    if (v_accel > p->max_speed) {
        v_accel = p->max_speed;
    }
    /* Discrete-time braking speed: decelerating by accel*dt per tick from this speed
     * covers exactly `remaining` (continuous form: sqrt(v_end^2 + 2*a*d)). */
    float half_dv = 0.5f * p->accel * dt_s;
    float v_brake = sqrtf(p->end_speed * p->end_speed + 2.0f * p->accel * remaining +
                          half_dv * half_dv) - half_dv;
    float v_new = v_accel;
    if (v_brake < v_new) {
        /* braking: follow the curve, but never crawl below v_min short of the target */
        float v_min = p->max_speed * MIN_SPEED_FRACTION;
        v_new = (v_brake > v_min) ? v_brake : v_min;
    }

    float step = v_new * dt_s;
    if (step >= remaining) {
        p->position = p->distance;
        p->speed = sign * p->end_speed;
        p->accel_now = 0.0f;
        p->done = true;
        return false;
    }

    p->position += sign * step;
    p->accel_now = sign * (v_new - v) / dt_s;
    p->speed = sign * v_new;
    return true;
}
