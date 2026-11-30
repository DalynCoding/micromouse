/*
 * motion.h - straight moves and pivot turns.
 *
 * Two halves:
 *   - motion_tick() runs in the control loop (CONTROL_MODE_MOTION). It steps a forward
 *     profile (mm) and a rotation profile (deg), and closes two loops:
 *         forward:  encoder distance (average of both sides)  -> forward PID
 *         rotation: gyro heading (skid steer: never encoders)  -> rotation PID
 *     plus wall centring on straights (disabled during turns), then mixes
 *         left = forward + rotation,  right = forward - rotation
 *     so a positive rotation command turns clockwise (right).
 *   - The rest is called from the main loop. motion_forward_*(), motion_turn() and
 *     motion_stop_at_front_wall() block until the move is finished (they keep feeding
 *     the control-loop heartbeat while they wait). motion_start_forward() and
 *     motion_extend_mm() are non-blocking, for the search, which decides while moving.
 *
 * Heading is held as an absolute target: each turn adds exactly +/-90 or 180 degrees,
 * so turn errors do not add up over a run.
 *
 * Cell boundary flag: a forward move can be given the distance of its first cell
 * boundary. Each time the measured distance passes a boundary (then every
 * CELL_SIZE_MM), the boundary counter increments. The planner uses this to update the
 * mouse position and read the walls of the cell it has just entered. The search puts
 * the first boundary WALL_SENSE_PAST_BOUNDARY_MM past the real cell edge, so the front
 * sensor is within range of the new cell's far wall and the side sensors (also
 * IR_SIDE_SENSOR_AHEAD_MM ahead of the centre) are well inside the cell.
 *
 * Forward speeds are clamped to MAX_SPEED_MM_S.
 */
#ifndef CONTROL_MOTION_H
#define CONTROL_MOTION_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    TURN_LEFT = 0,    /* 90 deg counter-clockwise */
    TURN_RIGHT,       /* 90 deg clockwise */
    TURN_AROUND       /* 180 deg */
} turn_t;

#define MOTION_NO_BOUNDARY (-1.0f)

/* ---------- control-loop side ---------- */

/* Compute left/right duties for this tick. Returns false on a motion fault (tracking
 * error too large or timeout); the control loop then stops the motors. */
bool motion_tick(float *left_duty, float *right_duty);

/* Clear PID state and re-zero the setpoints at the current position and heading.
 * Called by control_set_mode() when entering CONTROL_MODE_MOTION. */
void motion_reset_controllers(void);

/* ---------- main-loop side ---------- */

void motion_init(void);

/* Enter CONTROL_MODE_MOTION holding the current position/heading. Returns false if
 * the gyro is not working or a fault is latched. */
bool motion_enable(void);

/* Back to CONTROL_MODE_OFF (motors off). */
void motion_disable(void);

/* Blocking moves. Return false on a fault. */
bool motion_forward_mm(float distance_mm, float max_speed_mm_s, float accel_mm_s2);
bool motion_forward_cells(uint8_t cells, float max_speed_mm_s, float accel_mm_s2);
bool motion_turn(turn_t turn);

/* If a wall is ahead and the front sensor is calibrated (FRONT_WALL_CENTERED_MM),
 * creep forward/back until the mouse is centred in the cell. Blocking. */
bool motion_stop_at_front_wall(void);

/* During a forward move that will stop in this cell: if the front sensor sees the far
 * wall, move the end of the move to where the front sensor will read
 * FRONT_WALL_CENTERED_MM (at most FRONT_WALL_MAX_CORRECTION_MM change, never shorter
 * than the braking distance). Corrects the encoder position at every front wall,
 * instead of running into it when the maze is a little off the nominal pitch.
 * Returns true if the move was adjusted. */
bool motion_end_at_front_wall(void);

/* Non-blocking forward move ending at speed 0. `first_boundary_mm` = distance to the
 * first cell boundary, or MOTION_NO_BOUNDARY. */
void motion_start_forward(float distance_mm, float max_speed_mm_s, float accel_mm_s2,
                          float first_boundary_mm);

/* Lengthen the running forward move (keep driving straight). */
void motion_extend_mm(float extra_mm);

/* Segment runs (fast runs with smooth turns): a list of straights and smooth 90 deg
 * turns played back by the control tick without stopping in between - each segment
 * starts in the tick the previous one ends, at the previous segment's end speed.
 * A turn segment drives SMOOTH_TURN_SPEED_MM_S while the heading turns 90 deg; the
 * straight before it must end at that speed, motion_smooth_turn_offset_mm() before
 * the corner cell's centre. */
#define MOTION_MAX_SEGMENTS 64u
typedef struct {
    bool turn;            /* true = smooth turn, false = straight */
    turn_t dir;           /* turn: TURN_LEFT or TURN_RIGHT */
    float distance_mm;    /* straight */
    float max_speed_mm_s; /* straight */
    float end_speed_mm_s; /* straight: speed at its end (next segment starts at it) */
    float accel_mm_s2;    /* straight */
} motion_seg_t;
/* Start playing `n` segments (copied). Use motion_busy()/motion_wait() to follow. */
bool motion_run_segments(const motion_seg_t *segs, uint8_t n);
/* Index of the segment being played (0-based), n when all are done. */
uint8_t motion_segment_index(void);
/* Distance before the corner cell's centre where a smooth turn starts (= distance past
 * the centre, along the new direction, where it ends), from the turn profile. */
float motion_smooth_turn_offset_mm(void);

/* Move recorder (tuning): while on, the control tick stores one sample every
 * MOTION_REC_PERIOD_MS, up to MOTION_REC_MAX samples. Positions are relative to the
 * encoder distance when recording started. */
#define MOTION_REC_MAX        800u
#define MOTION_REC_PERIOD_MS  10u
typedef struct {
    int16_t set_01mm;    /* forward setpoint, 0.1 mm */
    int16_t pos_01mm;    /* measured forward position, 0.1 mm */
    int16_t vset_mm_s;   /* setpoint speed, mm/s */
    int16_t fwd_milli;   /* forward controller output, duty x 1000 (before clamp) */
    int16_t rot_milli;   /* rotation controller output, duty x 1000 */
    int16_t rset_01deg;  /* heading setpoint, 0.1 deg clockwise */
    int16_t rpos_01deg;  /* measured heading (gyro), 0.1 deg clockwise */
    int16_t irl_01mm;    /* left side sensor distance, 0.1 mm (0 = no wall) */
    int16_t irr_01mm;    /* right side sensor distance, 0.1 mm (0 = no wall) */
    int16_t steer_01deg; /* wall-centring heading offset, 0.1 deg clockwise */
    int16_t irf_01mm;    /* front sensor distance, 0.1 mm (0 = no wall) */
} motion_rec_t;
void motion_record_start(void);
/* Ring mode for maze runs: records continuously, keeping the last MOTION_REC_MAX
 * samples (for a dump after an error). Positions are relative to the current move's
 * origin, headings wrapped to +/-180 deg. motion_record_get(0) is the oldest. */
void motion_record_start_ring(void);
void motion_record_stop(void);
uint16_t motion_record_count(void);
const motion_rec_t *motion_record_get(uint16_t i);

/* True while a profile is running. */
bool motion_busy(void);

/* Wait for the current move to finish (feeds the heartbeat). False on a fault. */
bool motion_wait(void);

/* Returns true once for every cell boundary crossed since the last call. */
bool motion_take_boundary(void);

/* Enable/disable wall centring on straights (default on; still needs
 * WALL_CENTER_KP_DEG_PER_MM > 0 to do anything). */
void motion_set_wall_centering(bool enabled);

/* Tracking errors from the last tick, for telemetry. */
float motion_forward_error_mm(void);
float motion_rotation_error_deg(void);
/* How far wall centring's heading trim has moved the gyro heading target from the
 * nearest multiple of 90 deg (deg CW): the gyro drift (or skew) seen by the walls. */
float motion_heading_trim_deg(void);
/* Controller variant (see CTRL_VARIANT in config.h). Only a CTRL_RUNTIME build can
 * switch it (while motion is off; it applies at the next motion_enable()). */
const char *motion_ctrl_variant_name(void);
bool motion_set_ctrl_variant(uint8_t variant);

const char *motion_fault_reason(void);

#endif /* CONTROL_MOTION_H */
