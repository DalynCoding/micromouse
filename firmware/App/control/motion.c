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
#define TURN_SETTLE_MAX_MS    500u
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
/* segment runs */
static motion_seg_t s_segs[MOTION_MAX_SEGMENTS];
static volatile uint8_t s_seg_count;
static volatile uint8_t s_seg_next;
static float s_seg_speed;              /* end speed of the segment being played */
static volatile bool s_smooth;         /* a smooth (moving) turn is running */
static float s_turn_offset_mm;         /* see motion_smooth_turn_offset_mm() */
static float s_turn_arc_mm;            /* forward distance driven during a smooth turn */
static float s_steer_deg; /* last wall-centring offset (recorder) */
typedef struct {
    float avg_mm;          /* WALL_CENTER_FILTER_MS running average of the reading */
    float holdoff_end_mm;  /* encoder distance before which the side is not used */
} side_track_t;
static side_track_t s_side_track[2];   /* [0] left, [1] right */
static bool s_centering_active;        /* centring ran on the previous tick */
static float s_last_steer_deg;         /* last offset from a usable reading */
static float s_last_usable_mm;         /* encoder distance of that reading */
static bool s_steer_fresh;             /* this tick's offset came from a reading */
static volatile float s_fwd_err;
static volatile float s_rot_err;
static volatile uint32_t s_move_ms;
static volatile uint32_t s_move_limit_ms = MOTION_TIMEOUT_MS;
static float s_fwd_max_speed_mm_s = 1.0f;
static const char *volatile s_fault_reason = "";

/* move recorder */
static motion_rec_t s_rec[MOTION_REC_MAX];
static volatile uint16_t s_rec_n;
static volatile bool s_rec_on;
static uint16_t s_rec_div;
static float s_rec_base_mm;
static float s_rec_base_deg;
static bool s_rec_ring;
static uint16_t s_rec_head;   /* ring mode: next slot to write */

static float wrap180(float deg)
{
    while (deg > 180.0f)   deg -= 360.0f;
    while (deg <= -180.0f) deg += 360.0f;
    return deg;
}

/* Controller variant (CTRL_VARIANT in config.h). CTRL_TUNED maps every name straight to
 * the tuned constant, so it compiles to the normal controller; the test variants
 * switch terms off for the report's before/after comparison. */
#if CTRL_VARIANT == CTRL_TUNED
#define C_FWD_KP          FWD_KP_PER_MM
#define C_FWD_KI          FWD_KI_PER_MM_S
#define C_FWD_KD          FWD_KD_PER_MM_S
#define C_ROT_KP          ROT_KP_PER_DEG
#define C_ROT_KI          ROT_KI_PER_DEG_S
#define C_ROT_KD          ROT_KD_PER_DEG_S
#define C_FWD_STATIC      FWD_STATIC_DUTY
#define C_FWD_FF          FWD_FF_PER_MM_S
#define C_FWD_ACCEL_FF    FWD_ACCEL_FF_PER_MM_S2
#define C_ROT_STATIC      ROT_STATIC_DUTY
#define C_SMOOTH_STATIC   SMOOTH_ROT_STATIC_DUTY
#define C_ROT_FF          ROT_FF_PER_DEG_S
#define C_ROT_ACCEL_FF    ROT_ACCEL_FF_PER_DEG_S2
#define C_MAX_FWD_ERR     MOTION_MAX_FWD_ERROR_MM
#define C_MAX_ROT_ERR     MOTION_MAX_ROT_ERROR_DEG
#else
#if CTRL_VARIANT == CTRL_RUNTIME
/* TEST_MODE_CTRL_COMPARE: one build runs every variant, chosen before each test */
static volatile uint8_t s_ctrl_variant = CTRL_TUNED;
#define C_USE_FF          (s_ctrl_variant == CTRL_TUNED || s_ctrl_variant == CTRL_P_FF)
#define C_USE_ID          (s_ctrl_variant == CTRL_TUNED || s_ctrl_variant == CTRL_PID_NO_FF)
#else
#define C_USE_FF          (CTRL_VARIANT == CTRL_P_FF)
#define C_USE_ID          (CTRL_VARIANT == CTRL_PID_NO_FF)
#endif
#define C_FWD_KP          FWD_KP_PER_MM
#define C_FWD_KI          (C_USE_ID ? FWD_KI_PER_MM_S : 0.0f)
#define C_FWD_KD          (C_USE_ID ? FWD_KD_PER_MM_S : 0.0f)
#define C_ROT_KP          ROT_KP_PER_DEG
#define C_ROT_KI          (C_USE_ID ? ROT_KI_PER_DEG_S : 0.0f)
#define C_ROT_KD          (C_USE_ID ? ROT_KD_PER_DEG_S : 0.0f)
#define C_FWD_STATIC      (C_USE_FF ? FWD_STATIC_DUTY : 0.0f)
#define C_FWD_FF          (C_USE_FF ? FWD_FF_PER_MM_S : 0.0f)
#define C_FWD_ACCEL_FF    (C_USE_FF ? FWD_ACCEL_FF_PER_MM_S2 : 0.0f)
#define C_ROT_STATIC      (C_USE_FF ? ROT_STATIC_DUTY : 0.0f)
#define C_SMOOTH_STATIC   (C_USE_FF ? SMOOTH_ROT_STATIC_DUTY : 0.0f)
#define C_ROT_FF          (C_USE_FF ? ROT_FF_PER_DEG_S : 0.0f)
#define C_ROT_ACCEL_FF    (C_USE_FF ? ROT_ACCEL_FF_PER_DEG_S2 : 0.0f)
#define C_MAX_FWD_ERR     CTRL_VARIANT_MAX_FWD_ERROR_MM
#define C_MAX_ROT_ERR     CTRL_VARIANT_MAX_ROT_ERROR_DEG
#endif

static int16_t sat16(float v)
{
    if (v > 32767.0f)  return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lroundf(v);
}

static float heading_cw(void)
{
    return -imu_heading_deg();
}

/* One side's reading, if centring may use it (see WALL_CENTER_* in config.h).
 * restart = first tick of a straight: forget the old average and hold-off. */
static bool side_usable(side_track_t *t, ir_id_t id, float travel_mm, bool restart,
                        float *mm_out)
{
    float mm = ir_sensor_mm(id);
    if (restart) {
        t->avg_mm = mm;
        t->holdoff_end_mm = travel_mm;
    }
    t->avg_mm += (CONTROL_DT_S * 1000.0f / WALL_CENTER_FILTER_MS) * (mm - t->avg_mm);
    bool ok = ir_wall_present(id) &&
              fabsf(mm - SIDE_WALL_NOMINAL_MM) <= WALL_CENTER_MAX_OFFSET_MM &&
              fabsf(mm - t->avg_mm) <= WALL_CENTER_EDGE_MM;
    if (!ok) {
        t->holdoff_end_mm = travel_mm + WALL_CENTER_HOLDOFF_MM;
    }
    *mm_out = mm;
    return ok && travel_mm >= t->holdoff_end_mm;
}

/* Wall centring: heading correction (deg, CW positive) from the side sensors.
 * Positive when the mouse is closer to the left wall (steer right). */
static float wall_centering_deg(bool restart)
{
    if (WALL_CENTER_KP_DEG_PER_MM <= 0.0f || SIDE_WALL_NOMINAL_MM <= 0.0f) {
        return 0.0f; /* disabled */
    }
    float travel = encoders_distance_mm();
    s_steer_fresh = false;
    if (restart) {
        s_last_steer_deg = 0.0f;
        s_last_usable_mm = travel;
    }
    float l_mm, r_mm;
    bool left = side_usable(&s_side_track[0], IR_LEFT, travel, restart, &l_mm);
    bool right = side_usable(&s_side_track[1], IR_RIGHT, travel, restart, &r_mm);
    float error_mm;
    if (left && right) {
        error_mm = 0.5f * (r_mm - l_mm);
    } else if (left) {
        error_mm = SIDE_WALL_NOMINAL_MM - l_mm;
    } else if (right) {
        error_mm = r_mm - SIDE_WALL_NOMINAL_MM;
    } else {
        /* gap: keep steering as before for a short way, then hold the gyro heading */
        return (travel - s_last_usable_mm < WALL_CENTER_GAP_HOLD_MM) ? s_last_steer_deg
                                                                     : 0.0f;
    }
    float corr = WALL_CENTER_KP_DEG_PER_MM * error_mm;
    if (corr > WALL_CENTER_MAX_DEG)  corr = WALL_CENTER_MAX_DEG;
    if (corr < -WALL_CENTER_MAX_DEG) corr = -WALL_CENTER_MAX_DEG;
    s_last_steer_deg = corr;
    s_last_usable_mm = travel;
    s_steer_fresh = true;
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

/* Start s_segs[s_seg_next] at the previous segment's end speed (tick context or with
 * interrupts off). */
static void start_segment(void)
{
    const motion_seg_t *g = &s_segs[s_seg_next];
    float v0 = s_seg_speed;
    float planned_s;
    if (g->turn) {
        float v = SMOOTH_TURN_SPEED_MM_S;
        profile_start(&s_fwd, s_turn_arc_mm, v, v, SEARCH_ACCEL_MM_S2, v);
        profile_start(&s_rot, (g->dir == TURN_LEFT) ? -90.0f : 90.0f,
                      SMOOTH_TURN_RATE_DEG_S, 0.0f, SMOOTH_TURN_ACCEL_DEG_S2, 0.0f);
        s_smooth = true;
        s_seg_speed = v;
        planned_s = s_turn_arc_mm / v;
    } else {
        float vmax = (g->max_speed_mm_s > MAX_SPEED_MM_S) ? MAX_SPEED_MM_S : g->max_speed_mm_s;
        profile_start(&s_fwd, g->distance_mm, vmax, g->end_speed_mm_s, g->accel_mm_s2, v0);
        s_fwd_max_speed_mm_s = vmax;
        s_seg_speed = g->end_speed_mm_s;
        planned_s = g->distance_mm / vmax + vmax / g->accel_mm_s2;
    }
    s_boundary_enabled = false;
    s_move_ms = 0;
    s_move_limit_ms = MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * planned_s);
    s_seg_next++;
}

bool motion_run_segments(const motion_seg_t *segs, uint8_t n)
{
    if (control_get_mode() != CONTROL_MODE_MOTION || n == 0 || n > MOTION_MAX_SEGMENTS) {
        return false;
    }
    for (uint8_t i = 0; i < n; i++) {
        s_segs[i] = segs[i];
    }
    uint32_t irq = board_critical_enter();
    s_seg_count = n;
    s_seg_next = 0;
    s_seg_speed = 0.0f;
    start_segment();
    board_critical_exit(irq);
    return true;
}

uint8_t motion_segment_index(void)
{
    uint8_t next = s_seg_next;
    bool playing = !s_fwd.done || !s_rot.done;
    return (playing && next > 0) ? (uint8_t)(next - 1) : next;
}

float motion_smooth_turn_offset_mm(void) { return s_turn_offset_mm; }

/* Where a smooth turn ends up: simulate the turn profile at constant speed. */
static void compute_smooth_turn(void)
{
    profile_t p;
    profile_start(&p, 90.0f, SMOOTH_TURN_RATE_DEG_S, 0.0f, SMOOTH_TURN_ACCEL_DEG_S2, 0.0f);
    float x = 0.0f;
    uint32_t steps = 0;
    const float v = SMOOTH_TURN_SPEED_MM_S;
    while (!p.done && steps < 10000u) {
        profile_step(&p, CONTROL_DT_S);
        x += v * cosf(p.position * (3.14159265f / 180.0f)) * CONTROL_DT_S;
        steps++;
    }
    s_turn_arc_mm = v * CONTROL_DT_S * (float)steps;
    s_turn_offset_mm = x; /* symmetric profile: forward and sideways offsets are equal */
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
        if (s_move_ms > s_move_limit_ms) {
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
    bool centering = s_wall_centering && s_rot.done && s_fwd.speed > 1.0f;
    if (centering) {
        steer = wall_centering_deg(!s_centering_active);
        /* heading trim: line the gyro target up with the walls (from real readings
         * only). It also runs while the offset is capped: on 2026-11-28 the mouse sat
         * at the 5 deg cap for whole straights while the gyro was ~15 deg off the
         * walls, and a trim that waited for the cap to clear never caught up. */
        if (s_steer_fresh) {
            s_heading_target_cw += WALL_HEADING_TRIM_PER_S * steer * dt;
        }
    }
    s_centering_active = centering;
    s_steer_deg = steer;
    float fwd_err = s_fwd.position - dist;
    float rot_err = (s_heading_target_cw + s_rot.position + steer) - heading_cw();
    s_fwd_err = fwd_err;
    s_rot_err = rot_err;

    /* about to hit a wall ahead: the planned move goes through a wall the mouse did
     * not see (or the position is off). Stop before driving into it. */
    if (s_fwd.speed > 1.0f && ir_wall_present(IR_FRONT) &&
        ir_sensor_mm(IR_FRONT) < MOTION_FRONT_GUARD_MM) {
        s_fault_reason = "wall ahead too close while driving forward";
        return false;
    }
    if (fabsf(fwd_err) > C_MAX_FWD_ERR) {
        s_fault_reason = "forward tracking error (check motor/encoder signs)";
        return false;
    }
    if (fabsf(rot_err) > C_MAX_ROT_ERR) {
        s_fault_reason = "rotation tracking error (check gyro sign)";
        return false;
    }

    float fwd_static = (s_fwd.speed > 1.0f) ? C_FWD_STATIC
                     : (s_fwd.speed < -1.0f) ? -C_FWD_STATIC : 0.0f;
    /* During a pivot the rotation has priority: the tires skid, so the forward
     * position drifts a few mm. Holding it hard (integral, big output) takes the drive
     * away from one side and stalls the turn (recorded 2026-11-27). */
    bool turning = !s_rot.done && !s_smooth; /* pivot */
    if (turning) {
        s_fwd_pid.integral = 0.0f;
    }
    float fwd_corr = pid_update(&s_fwd_pid, fwd_err, dt);
    if (turning) {
        if (fwd_corr > FWD_HOLD_IN_TURN_MAX_DUTY)  fwd_corr = FWD_HOLD_IN_TURN_MAX_DUTY;
        if (fwd_corr < -FWD_HOLD_IN_TURN_MAX_DUTY) fwd_corr = -FWD_HOLD_IN_TURN_MAX_DUTY;
    }
    float fwd_out = fwd_static + C_FWD_FF * s_fwd.speed +
                    C_FWD_ACCEL_FF * s_fwd.accel_now + fwd_corr;
    float rot_static_duty = s_smooth ? C_SMOOTH_STATIC : C_ROT_STATIC;
    float rot_static = (s_rot.speed > 1.0f) ? rot_static_duty
                     : (s_rot.speed < -1.0f) ? -rot_static_duty : 0.0f;
    float rot_out = rot_static + C_ROT_FF * s_rot.speed +
                    C_ROT_ACCEL_FF * s_rot.accel_now +
                    pid_update(&s_rot_pid, rot_err, dt);
    /* Steering has priority: if forward + rotation would push a side past
     * MOTOR_MAX_DUTY, cut the forward part instead of letting the motor clamp eat the
     * heading correction. At 340 mm/s the forward part alone is ~0.8 of 0.9, and a
     * clipped correction let the heading run off 40 deg into a wall (2026-11-28). */
    float fwd_room = MOTOR_MAX_DUTY - fabsf(rot_out);
    if (fwd_room < 0.0f) {
        fwd_room = 0.0f;
    }
    if (fwd_out > fwd_room) {
        fwd_out = fwd_room;
    } else if (fwd_out < -fwd_room) {
        fwd_out = -fwd_room;
    }
    *left_duty = fwd_out + rot_out;
    *right_duty = fwd_out - rot_out;

    if (s_rec_on && ++s_rec_div >= MOTION_REC_PERIOD_MS) {
        s_rec_div = 0;
        if (s_rec_ring || s_rec_n < MOTION_REC_MAX) {
            motion_rec_t *r = &s_rec[s_rec_ring ? s_rec_head : s_rec_n];
            float base_mm = s_rec_ring ? s_fwd_base_mm : s_rec_base_mm;
            r->set_01mm = sat16(10.0f * (s_fwd_base_mm + s_fwd.position - base_mm));
            r->pos_01mm = sat16(10.0f * (s_fwd_base_mm + dist - base_mm));
            r->vset_mm_s = sat16(s_fwd.speed);
            r->fwd_milli = sat16(1000.0f * fwd_out);
            r->rot_milli = sat16(1000.0f * rot_out);
            float rset = s_heading_target_cw + s_rot.position - s_rec_base_deg;
            float rpos = heading_cw() - s_rec_base_deg;
            r->rset_01deg = sat16(10.0f * (s_rec_ring ? wrap180(rset) : rset));
            r->rpos_01deg = sat16(10.0f * (s_rec_ring ? wrap180(rpos) : rpos));
            r->irl_01mm = ir_wall_present(IR_LEFT) ? sat16(10.0f * ir_sensor_mm(IR_LEFT)) : 0;
            r->irr_01mm = ir_wall_present(IR_RIGHT) ? sat16(10.0f * ir_sensor_mm(IR_RIGHT)) : 0;
            r->steer_01deg = sat16(10.0f * s_steer_deg);
            r->irf_01mm = ir_wall_present(IR_FRONT) ? sat16(10.0f * ir_sensor_mm(IR_FRONT)) : 0;
            if (s_rec_ring) {
                s_rec_head = (uint16_t)((s_rec_head + 1u) % MOTION_REC_MAX);
                if (s_rec_n < MOTION_REC_MAX) {
                    s_rec_n++;
                }
            } else {
                s_rec_n++;
            }
        }
    }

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
    if (s_rot.done) {
        s_smooth = false;
    }
    /* segment runs: start the next segment in the tick the previous one ends */
    if (s_fwd.done && s_rot.done && s_seg_next < s_seg_count) {
        start_segment();
    }
    return true;
}

void motion_reset_controllers(void)
{
    s_seg_count = 0;
    s_seg_next = 0;
    s_smooth = false;
    pid_init(&s_fwd_pid, C_FWD_KP, C_FWD_KI, C_FWD_KD,
             0.2f, OUTPUT_LIMIT_DUTY);
    pid_init(&s_rot_pid, C_ROT_KP, C_ROT_KI, C_ROT_KD,
             0.2f, OUTPUT_LIMIT_DUTY);
    profile_reset(&s_fwd);
    profile_reset(&s_rot);
    s_fwd_base_mm = encoders_distance_mm();
    /* Snap the heading target to the nearest maze direction. The gyro heading was zeroed
     * facing north by the start-up calibration; the wall-centring trim has since
     * learned how far the gyro has drifted from the walls, so keep that offset and snap
     * relative to it. Snapping to plain multiples of 90 dropped a 15.6 deg trim before
     * a fast run and the mouse turned into a wall (2026-11-28). */
    float trim = s_heading_target_cw - 90.0f * roundf(s_heading_target_cw / 90.0f);
    s_heading_target_cw = trim + 90.0f * roundf((heading_cw() - trim) / 90.0f);
    s_boundary_enabled = false;
    s_move_ms = 0;
    s_move_limit_ms = MOTION_TIMEOUT_MS;
    s_fwd_err = 0.0f;
    s_rot_err = 0.0f;
}

/* ---------------- main-loop side ---------------- */

void motion_init(void)
{
    profile_reset(&s_fwd);
    profile_reset(&s_rot);
    compute_smooth_turn();
    s_boundary_count = 0;
    s_boundary_taken = 0;
    s_fault_reason = "";
}

bool motion_enable(void)
{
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
    if (max_speed_mm_s > MAX_SPEED_MM_S) {
        max_speed_mm_s = MAX_SPEED_MM_S;
    }
    if (max_speed_mm_s < 1.0f) {
        max_speed_mm_s = 1.0f;
    }
    if (accel_mm_s2 < 1.0f) {
        accel_mm_s2 = 1.0f;
    }
    /* Timeout scales with the move: twice the planned time plus MOTION_TIMEOUT_MS. */
    float planned_s = fabsf(distance_mm) / max_speed_mm_s + max_speed_mm_s / accel_mm_s2;
    uint32_t limit_ms = MOTION_TIMEOUT_MS + (uint32_t)(2000.0f * planned_s);
    uint32_t irq = board_critical_enter();
    profile_start(&s_fwd, distance_mm, max_speed_mm_s, 0.0f, accel_mm_s2, 0.0f);
    s_fwd_max_speed_mm_s = max_speed_mm_s;
    s_move_limit_ms = limit_ms;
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
    s_move_limit_ms += (uint32_t)(2000.0f * fabsf(extra_mm) / s_fwd_max_speed_mm_s);
    board_critical_exit(irq);
}

bool motion_busy(void)
{
    /* volatile reads: the control tick finishes the profiles */
    return !*(volatile bool *)&s_fwd.done || !*(volatile bool *)&s_rot.done ||
           s_seg_next < s_seg_count;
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
    s_move_limit_ms = MOTION_TIMEOUT_MS;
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
    /* Accept the pivot's skid: hold the forward position where the mouse ended up. */
    irq = board_critical_enter();
    if (s_fwd.done) {
        s_fwd_base_mm = encoders_distance_mm();
        profile_reset(&s_fwd);
        pid_reset(&s_fwd_pid);
    }
    board_critical_exit(irq);
    return true;
}

bool motion_end_at_front_wall(void)
{
    if (FRONT_WALL_CENTERED_MM <= 0.0f || !ir_wall_present(IR_FRONT)) {
        return false;
    }
    float to_centre = ir_sensor_mm(IR_FRONT) - FRONT_WALL_CENTERED_MM;
    uint32_t irq = board_critical_enter();
    if (s_fwd.done || s_fwd.distance <= 0.0f) {
        board_critical_exit(irq);
        return false;
    }
    float remaining = profile_remaining(&s_fwd);
    float target = to_centre;
    if (to_centre < remaining) {
        /* Shorter: never closer than the braking distance, and never longer than the
         * move already is. (With a +2 mm margin re-applied on every reading the end
         * kept moving out ahead of the mouse and it never braked - 2026-11-28.) */
        float v = fabsf(s_fwd.speed);
        float braking = v * v / (2.0f * s_fwd.accel);
        if (target < braking) {
            target = braking;
        }
        if (target > remaining) {
            target = remaining;
        }
    }
    float extra = target - remaining;
    if (extra > FRONT_WALL_MAX_CORRECTION_MM)  extra = FRONT_WALL_MAX_CORRECTION_MM;
    if (extra < -FRONT_WALL_MAX_CORRECTION_MM) extra = -FRONT_WALL_MAX_CORRECTION_MM;
    profile_extend(&s_fwd, extra);
    board_critical_exit(irq);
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
    if (fabsf(err) < FRONT_WALL_ALIGN_TOLERANCE_MM) {
        return true;
    }
    return motion_forward_mm(err, CREEP_SPEED_MM_S, SEARCH_ACCEL_MM_S2);
}

void motion_record_start(void)
{
    uint32_t irq = board_critical_enter();
    s_rec_n = 0;
    s_rec_div = 0;
    s_rec_base_mm = encoders_distance_mm();
    s_rec_base_deg = heading_cw();
    s_rec_ring = false;
    s_rec_on = true;
    board_critical_exit(irq);
}
void motion_record_start_ring(void)
{
    uint32_t irq = board_critical_enter();
    s_rec_n = 0;
    s_rec_div = 0;
    s_rec_head = 0;
    s_rec_base_mm = 0.0f;
    s_rec_base_deg = 0.0f;
    s_rec_ring = true;
    s_rec_on = true;
    board_critical_exit(irq);
}
void motion_record_stop(void)                 { s_rec_on = false; }
uint16_t motion_record_count(void)            { return s_rec_n; }
const motion_rec_t *motion_record_get(uint16_t i)
{
    if (i >= s_rec_n) {
        return &s_rec[0];
    }
    if (s_rec_ring && s_rec_n == MOTION_REC_MAX) {
        return &s_rec[(s_rec_head + i) % MOTION_REC_MAX]; /* oldest first */
    }
    return &s_rec[i];
}

void motion_set_wall_centering(bool enabled) { s_wall_centering = enabled; }
float motion_forward_error_mm(void)          { return s_fwd_err; }
float motion_rotation_error_deg(void)        { return s_rot_err; }
const char *motion_fault_reason(void)        { return s_fault_reason; }

float motion_heading_trim_deg(void)
{
    float t = s_heading_target_cw;
    return t - 90.0f * roundf(t / 90.0f);
}

/* Controller variant in use (TEST_MODE_CTRL_COMPARE switches it between tests). */
const char *motion_ctrl_variant_name(void)
{
#if CTRL_VARIANT == CTRL_RUNTIME
    static const char *const names[] = { "CTRL_TUNED", "CTRL_PID_NO_FF", "CTRL_P_FF",
                                         "CTRL_P_ONLY" };
    return (s_ctrl_variant < 4u) ? names[s_ctrl_variant] : "CTRL_?";
#else
    return CTRL_VARIANT_NAME;
#endif
}

bool motion_set_ctrl_variant(uint8_t variant)
{
#if CTRL_VARIANT == CTRL_RUNTIME
    if (variant > CTRL_P_ONLY || control_get_mode() == CONTROL_MODE_MOTION) {
        return false; /* takes effect at the next motion_enable() */
    }
    s_ctrl_variant = variant;
    return true;
#else
    (void)variant;
    return false;
#endif
}
