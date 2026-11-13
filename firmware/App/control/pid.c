/*
 * pid.c - see pid.h.
 */
#include "control/pid.h"

static float clampf(float v, float limit)
{
    if (limit <= 0.0f) return v;
    if (v > limit)     return limit;
    if (v < -limit)    return -limit;
    return v;
}

void pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float integral_limit,
              float output_limit)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->integral_limit = integral_limit;
    p->output_limit = output_limit;
    pid_reset(p);
}

void pid_reset(pid_ctrl_t *p)
{
    p->integral = 0.0f;
    p->prev_error = 0.0f;
    p->has_prev = false;
}

float pid_update(pid_ctrl_t *p, float error, float dt_s)
{
    float out = p->kp * error;

    if (p->ki != 0.0f) {
        p->integral += p->ki * error * dt_s;
        p->integral = clampf(p->integral, p->integral_limit);
        out += p->integral;
    }

    if (p->has_prev && dt_s > 0.0f) {
        out += p->kd * (error - p->prev_error) / dt_s;
    }
    p->prev_error = error;
    p->has_prev = true;

    return clampf(out, p->output_limit);
}
