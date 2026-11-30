/*
 * control_loop.c - see control_loop.h.
 */
#include "control/control_loop.h"

#include "config.h"
#include "control/motion.h"
#include "hw/board.h"
#include "hw/encoders.h"
#include "hw/imu.h"
#include "hw/ir_sensors.h"
#include "hw/motors.h"

static volatile control_mode_t s_mode = CONTROL_MODE_OFF;
static volatile float s_raw_left;
static volatile float s_raw_right;
static volatile uint32_t s_ticks;
static volatile uint32_t s_ms_since_heartbeat;
static volatile bool s_fault;
static const char *volatile s_fault_reason = "";
static volatile uint32_t s_max_tick_cycles;
static uint32_t s_overruns;
static bool s_started;

/* main-loop side of the stall check */
static uint32_t s_last_seen_ticks;
static uint32_t s_last_seen_ms;

void control_init(void)
{
    s_mode = CONTROL_MODE_OFF;
    s_raw_left = 0.0f;
    s_raw_right = 0.0f;
    s_ticks = 0;
    s_ms_since_heartbeat = 0;
    s_fault = false;
    s_fault_reason = "";
    s_max_tick_cycles = 0;
    s_overruns = 0;
    s_started = false;
}

void control_start(void)
{
    s_last_seen_ticks = s_ticks;
    s_last_seen_ms = board_millis();
    s_ms_since_heartbeat = 0;
    s_started = true;
    board_start_control_tick();
}

void control_clear_fault(void)
{
    s_mode = CONTROL_MODE_OFF;
    s_fault = false;
    s_fault_reason = "";
}

void control_raise_fault(const char *reason)
{
    motors_stop();
    s_mode = CONTROL_MODE_OFF;
    if (!s_fault) {
        s_fault_reason = reason;
        s_fault = true;
    }
}

void control_tick(void)
{
    uint32_t t0 = board_cycles();
    s_ticks++;

    /* 1. sensors */
    encoders_update();
    imu_update();
    ir_sensors_update();

    /* 2. heartbeat watchdog (only matters when the motors may run) */
    if (s_ms_since_heartbeat < 0xFFFFFFFFu) {
        s_ms_since_heartbeat++;
    }
    if (s_mode != CONTROL_MODE_OFF && s_ms_since_heartbeat > HEARTBEAT_TIMEOUT_MS) {
        control_raise_fault("main loop heartbeat lost");
    }

    /* heading comes from the gyro: no IMU, no closed-loop motion */
    if (s_mode == CONTROL_MODE_MOTION && !imu_ok()) {
        control_raise_fault("IMU lost (I2C)");
    }

    /* 3 + 4. motor output */
    float left = 0.0f, right = 0.0f;
    if (!s_fault) {
        switch (s_mode) {
        case CONTROL_MODE_RAW:
            left = s_raw_left;
            right = s_raw_right;
            break;
        case CONTROL_MODE_MOTION:
            if (!motion_tick(&left, &right)) {
                control_raise_fault(motion_fault_reason());
                left = 0.0f;
                right = 0.0f;
            }
            break;
        default:
            break;
        }
    }
    if (s_fault || s_mode == CONTROL_MODE_OFF) {
        motors_stop();
    } else {
        motors_set(left, right);
    }

    uint32_t dt = board_cycles() - t0;
    if (dt > s_max_tick_cycles) {
        s_max_tick_cycles = dt;
    }
    if (dt > CONTROL_OVERRUN_US * board_cycles_per_us()) {
        if (++s_overruns >= CONTROL_OVERRUN_LIMIT) {
            control_raise_fault("control tick overrun");
        }
    } else {
        s_overruns = 0;
    }
}

void control_set_mode(control_mode_t mode)
{
    if (s_fault && mode != CONTROL_MODE_OFF) {
        return; /* latched until reset */
    }
    if (mode == CONTROL_MODE_MOTION && s_mode != CONTROL_MODE_MOTION) {
        motion_reset_controllers();
    }
    s_ms_since_heartbeat = 0;
    s_mode = mode;
}

control_mode_t control_get_mode(void) { return s_mode; }

void control_set_raw(float left_duty, float right_duty)
{
    s_raw_left = left_duty;
    s_raw_right = right_duty;
}

void control_heartbeat(void)
{
    s_ms_since_heartbeat = 0;
    if (!s_started) {
        return;
    }
    uint32_t now = board_millis();
    uint32_t ticks = s_ticks;
    if (ticks != s_last_seen_ticks) {
        s_last_seen_ticks = ticks;
        s_last_seen_ms = now;
    } else if ((now - s_last_seen_ms) > CONTROL_STALL_TIMEOUT_MS) {
        control_raise_fault("control tick stalled");
    }
}

bool control_faulted(void)              { return s_fault; }
const char *control_fault_reason(void)  { return s_fault_reason; }
uint32_t control_tick_count(void)       { return s_ticks; }
uint32_t control_max_tick_us(void)      { return s_max_tick_cycles / board_cycles_per_us(); }
