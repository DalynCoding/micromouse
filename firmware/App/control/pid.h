/*
 * pid.h - PID controller with integrator clamp and output clamp.
 *
 * Pure C (no HAL). The derivative acts on the error; call pid_reset() at the start of
 * each move so the first derivative sample does not kick.
 */
#ifndef CONTROL_PID_H
#define CONTROL_PID_H

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral_limit;  /* |integral term contribution| limit (output units) */
    float output_limit;    /* |output| limit; 0 = no limit */
    /* state */
    float integral;
    float prev_error;
    bool has_prev;
} pid_ctrl_t;

void pid_init(pid_ctrl_t *p, float kp, float ki, float kd, float integral_limit,
              float output_limit);

/* Clear integral and derivative history. */
void pid_reset(pid_ctrl_t *p);

/* One step. `error` = setpoint - measurement, `dt_s` = time since the last call. */
float pid_update(pid_ctrl_t *p, float error, float dt_s);

#endif /* CONTROL_PID_H */
