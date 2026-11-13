/*
 * profile.h - trapezoidal velocity profile.
 *
 * Pure C (no HAL). Generates a position / velocity setpoint each control tick for a
 * move of a given signed distance: accelerate at `accel` up to `max_speed`, cruise,
 * then brake so the speed reaches `end_speed` exactly at the target. Units are
 * whatever the caller uses (mm and mm/s for straights, deg and deg/s for turns).
 *
 * The braking speed is computed as sqrt(end_speed^2 + 2 * accel * remaining), so the
 * profile cannot stall short of the target. The target can be extended while the move
 * is running (profile_extend), which is how the search keeps driving straight
 * through cells without stopping.
 */
#ifndef CONTROL_PROFILE_H
#define CONTROL_PROFILE_H

#include <stdbool.h>

typedef struct {
    /* settings */
    float distance;   /* signed target distance */
    float max_speed;  /* > 0 */
    float end_speed;  /* >= 0, speed at the target */
    float accel;      /* > 0 */
    /* state (magnitudes along the move direction) */
    float position;   /* signed, same sign as distance */
    float speed;      /* signed setpoint speed */
    float accel_now;  /* signed setpoint acceleration (for feed-forward) */
    bool done;
} profile_t;

/* Idle profile (done, everything 0). */
void profile_reset(profile_t *p);

/* Start a move from position 0 at `start_speed` (>= 0, along the move direction). */
void profile_start(profile_t *p, float distance, float max_speed, float end_speed,
                   float accel, float start_speed);

/* Add `extra` (same sign as the move) to the target distance. Revives a finished
 * profile. */
void profile_extend(profile_t *p, float extra);

/* Change the end speed of a running move. */
void profile_set_end_speed(profile_t *p, float end_speed);

/* Advance by dt_s. Returns true while the move is running. */
bool profile_step(profile_t *p, float dt_s);

/* Remaining distance (signed). */
float profile_remaining(const profile_t *p);

#endif /* CONTROL_PROFILE_H */
