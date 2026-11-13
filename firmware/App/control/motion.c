/*
 * motion.c - see motion.h.
 *
 * Sign conventions inside this file:
 *   forward: mm, positive = ahead (encoder distance)
 *   heading: degrees CLOCKWISE (= -imu_heading_deg(), which is CCW positive), so a
 *            positive rotation command and a positive heading error both mean
 *            "turn right", matching left = fwd + rot, right = fwd - rot.
 */
#include "control/motion.h"

#include <math.h>

#include "config.h"
#include "control/control_loop.h"
#include "control/pid.h"
#include "control/profile.h"
#include "hw/board.h"
#include "hw/encoders.h"
#include "hw/imu.h"
#include "hw/ir_sensors.h"
#include "hw/led.h"

#define TURN_SETTLE_DEG       2.0f
#define TURN_SETTLE_MAX_MS    200u
#define OUTPUT_LIMIT_DUTY     1.0f  /* motors.c clamps to MOTOR_MAX_DUTY anyway */

/* ---- state shared with the control tick ---- */
static profile_t s_fwd;                 /* relative to s_fwd_base_mm */
static profile_t s_rot;                 /* relative to s_heading_target_cw */
static pid_ctrl_t s_fwd_pid;
static pid_ctrl_t s_rot_pid;
static float s_fwd_base_mm;             /* encoder distance at the move origin */
static float s_heading_target_cw;       /* absolute heading target (deg CW) */
static float s_next_boundary_mm;        /* relative to s_fwd_base_mm */
static bool s_boundary_enabled;
static volatile uint32_t s_boundary_count;
static uint32_t s_boundary_taken;
static volatile bool s_wall_centering = true;
static volatile float s_fwd_err;
static volatile float s_rot_err;
static volatile uint32_t s_move_ms;
static const char *volatile s_fault_reason = "";

static float heading_cw(void)
{
    return -imu_heading_deg();
}

/* Wall centring: heading correction (deg, CW positive) from the side sensors.
 * Positive when the mouse is closer to the left wall (steer right). */
static float wall_centering_deg(void)
{
    if (WALL_CENTER_KP_DEG_PER_MM <= 0.0f) {
        return 0.0f; /* TODO: enable after the IR calibration tables are measured */
    }
    bool left = ir_wall_present(IR_LEFT);
    bool right = ir_wall_present(IR_RIGHT);
    float error_mm;
    if (left && right) {
        error_mm = 0.5f * (ir_sensor_mm(IR_RIGHT) - ir_sensor_mm(IR_LEFT));
    } else if (left && SIDE_WALL_NOMINAL_MM > 0.0f) {
        error_mm = SIDE_WALL_NOMINAL_MM - ir_sensor_mm(IR_LEFT);
    } else if (right && SIDE_WALL_NOMINAL_MM > 0.0f) {
        error_mm = ir_sensor_mm(IR_RIGHT) - SIDE_WALL_NOMINAL_MM;
    } else {
        return 0.0f;
    }
    float corr = WALL_CENTER_KP_DEG_PER_MM * error_mm;
    if (corr > WALL_CENTER_MAX_DEG)  corr = WALL_CENTER_MAX_DEG;
    if (corr < -WALL_CENTER_MAX_DEG) corr = -WALL_CENTER_MAX_DEG;
    return corr;
}

/*
 * Wall-edge (post) correction. TODO: implement after the IR sensors are calibrated.
 *
 * Idea: while driving straight, a side reading that drops from "wall" to "no wall"
 * (or rises the other way) marks a wall end at a cell post. The side sensors are
 * IR_SIDE_SENSOR_AHEAD_MM ahead of the turning centre, so at that moment the centre is
 * IR_SIDE_SENSOR_AHEAD_MM (+ a calibrated offset for the beam width) before the
 * boundary between cells. Comparing that with the distance the encoders say should
 * remain to the boundary gives an error to add to s_fwd_base_mm.
 * Returns the correction in mm (0 = none).
 */
static float wall_edge_correction_mm(void)
{
    return 0.0f;
}

bool motion_tick(float *left_duty, float *right_duty)
{
    const float dt = CONTROL_DT_S;
    *left_duty = 0.0f;
    *right_duty = 0.0f;

    bool running = !s_fwd.done || !s_rot.done;
    profile_step(&s_fwd, dt);
    profile_step(&s_rot, dt);
    if (running) {
        s_move_ms++;
        if (s_move_ms > MOTION_TIMEOUT_MS) {
            s_fault_reason = "move timeout";
            return false;
        }
    }

    s_fwd_base_mm += wall_edge_correction_mm();
    float dist = encoders_distance_mm() - s_fwd_base_mm;

    /* cell boundary flag */
    if (s_boundary_enabled && dist >= s_next_boundary_mm) {
        s_boundary_count++;
        s_next_boundary_mm += CELL_SIZE_MM;
    }

    /* setpoints */
    float steer = 0.0f;
    if (s_wall_centering && s_rot.done && s_fwd.speed > 1.0f) {
        steer = wall_centering_deg();
    }
    float fwd_err = s_fwd.position - dist;
    float rot_err = (s_heading_target_cw + s_rot.position + steer) - heading_cw();
    s_fwd_err = fwd_err;
    s_rot_err = rot_err;

    if (fabsf(fwd_err) > MOTION_MAX_FWD_ERROR_MM) {
        s_fault_reason = "forward tracking error (check motor/encoder signs)";
        return false;
    }
    if (fabsf(rot_err) > MOTION_MAX_ROT_ERROR_DEG) {
        s_fault_reason = "rotation tracking error (check gyro sign)";
        return false;
    }

    float fwd_out = FWD_FF_PER_MM_S * s_fwd.speed + pid_update(&s_fwd_pid, fwd_err, dt);
    float rot_out = ROT_FF_PER_DEG_S * s_rot.speed + pid_update(&s_rot_pid, rot_err, dt);
    *left_duty = fwd_out + rot_out;
    *right_duty = fwd_out - rot_out;

    /* Re-base finished moves so the next move starts at 0. The setpoint stays at the
     * same absolute place, so the error is continuous. */
    if (s_fwd.done && s_fwd.distance != 0.0f) {
        s_fwd_base_mm += s_fwd.distance;
        s_next_boundary_mm -= s_fwd.distance;
        profile_reset(&s_fwd);
    }
    if (s_rot.done && s_rot.distance != 0.0f) {
        s_heading_target_cw += s_rot.distance;
        profile_reset(&s_rot);
    }
    return true;
}

void motion_reset_controllers(void)
{
    pid_init(&s_fwd_pid, FWD_KP_PER_MM, FWD_KI_PER_MM_S, FWD_KD_PER_MM_S,
             0.2f, OUTPUT_LIMIT_DUTY);
    pid_init(&s_rot_pid, ROT_KP_PER_DEG, ROT_KI_PER_DEG_S, ROT_KD_PER_DEG_S,
             0.2f, OUTPUT_LIMIT_DUTY);
    profile_reset(&s_fwd);
    profile_reset(&s_rot);
    s_fwd_base_mm = encoders_distance_mm();
    /* Snap the heading target to the nearest multiple of 90 degrees. The gyro heading
     * was zeroed facing north by the start-up calibration, so this keeps the target
     * aligned with the maze grid when motion is re-enabled between runs. */
    s_heading_target_cw = 90.0f * roundf(heading_cw() / 90.0f);
    s_boundary_enabled = false;
    s_move_ms = 0;
    s_fwd_err = 0.0f;
    s_rot_err = 0.0f;
}

/* ---------------- main-loop side ---------------- */

void motion_init(void)
{
    profile_reset(&s_fwd);
    profile_reset(&s_rot);
    s_boundary_count = 0;
    s_boundary_taken = 0;
    s_fault_reason = "";
}

bool motion_enable(void)
{
    if (config_missing_hardware_values() != 0 || !encoders_calibrated()) {
        return false;
    }
    if (!imu_ok() || control_faulted()) {
        return false;
    }
    control_set_mode(CONTROL_MODE_MOTION);
    return control_get_mode() == CONTROL_MODE_MOTION;
}

void motion_disable(void)
{
    control_set_mode(CONTROL_MODE_OFF);
}

void motion_start_forward(float distance_mm, float max_speed_mm_s, float accel_mm_s2,
                          float first_boundary_mm)
{
    uint32_t irq = board_critical_enter();
    profile_start(&s_fwd, distance_mm, max_speed_mm_s, 0.0f, accel_mm_s2, 0.0f);
    s_boundary_enabled = (first_boundary_mm >= 0.0f);
    s_next_boundary_mm = first_boundary_mm;
    s_boundary_taken = s_boundary_count; /* forget stale boundaries */
    s_move_ms = 0;
    board_critical_exit(irq);
}

void motion_extend_mm(float extra_mm)
{
    uint32_t irq = board_critical_enter();
    profile_extend(&s_fwd, extra_mm);
    board_critical_exit(irq);
}

bool motion_busy(void)
{
    /* volatile reads: the control tick finishes the profiles */
    return !*(volatile bool *)&s_fwd.done || !*(volatile bool *)&s_rot.done;
}

bool motion_take_boundary(void)
{
    if (s_boundary_taken != s_boundary_count) {
        s_boundary_taken++;
        return true;
    }
    return false;
}

static bool idle_step(void)
{
    control_heartbeat();
    led_update(board_millis());
    return !control_faulted() && control_get_mode() == CONTROL_MODE_MOTION;
}

bool motion_wait(void)
{
    while (motion_busy()) {
        if (!idle_step()) {
            return false;
        }
    }
    return idle_step();
}

bool motion_forward_mm(float distance_mm, float max_speed_mm_s, float accel_mm_s2)
{
    if (control_get_mode() != CONTROL_MODE_MOTION) {
        return false;
    }
    motion_start_forward(distance_mm, max_speed_mm_s, accel_mm_s2, MOTION_NO_BOUNDARY);
    return motion_wait();
}

bool motion_forward_cells(uint8_t cells, float max_speed_mm_s, float accel_mm_s2)
{
    return motion_forward_mm((float)cells * CELL_SIZE_MM, max_speed_mm_s, accel_mm_s2);
}

bool motion_turn(turn_t turn)
{
    if (control_get_mode() != CONTROL_MODE_MOTION) {
        return false;
    }
    float angle_cw = (turn == TURN_LEFT) ? -90.0f : (turn == TURN_RIGHT) ? 90.0f : 180.0f;

    uint32_t irq = board_critical_enter();
    profile_start(&s_rot, angle_cw, TURN_SPEED_DEG_S, 0.0f, TURN_ACCEL_DEG_S2, 0.0f);
    s_boundary_enabled = false;
    s_move_ms = 0;
    board_critical_exit(irq);

    if (!motion_wait()) {
        return false;
    }
    /* let the heading settle before the next straight */
    uint32_t t0 = board_millis();
    while (fabsf(s_rot_err) > TURN_SETTLE_DEG && (board_millis() - t0) < TURN_SETTLE_MAX_MS) {
        if (!idle_step()) {
            return false;
        }
    }
    return true;
}

bool motion_stop_at_front_wall(void)
{
    if (control_get_mode() != CONTROL_MODE_MOTION) {
        return false;
    }
    if (FRONT_WALL_CENTERED_MM <= 0.0f) {
        return true; /* TODO: not calibrated yet, skip alignment */
    }
    /* wait for two fresh IR cycles */
    uint32_t c0 = ir_sensors_cycle_count();
    while ((ir_sensors_cycle_count() - c0) < 2u) {
        if (!idle_step()) {
            return false;
        }
    }
    if (!ir_wall_present(IR_FRONT)) {
        return true;
    }
    float err = ir_sensor_mm(IR_FRONT) - FRONT_WALL_CENTERED_MM;
    if (err > FRONT_WALL_MAX_CORRECTION_MM)  err = FRONT_WALL_MAX_CORRECTION_MM;
    if (err < -FRONT_WALL_MAX_CORRECTION_MM) err = -FRONT_WALL_MAX_CORRECTION_MM;
    if (fabsf(err) < 1.0f) {
        return true;
    }
    return motion_forward_mm(err, CREEP_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
}

void motion_set_wall_centering(bool enabled) { s_wall_centering = enabled; }
float motion_forward_error_mm(void)          { return s_fwd_err; }
float motion_rotation_error_deg(void)        { return s_rot_err; }
const char *motion_fault_reason(void)        { return s_fault_reason; }
