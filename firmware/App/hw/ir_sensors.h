/*
 * ir_sensors.h - three IR wall sensors (LEFT, FRONT, RIGHT).
 *
 * Each sensor is an SFH4545 emitter (PA1/PA2/PA3, high = on) and a TEFT4300
 * phototransistor into ADC1 IN4/IN5/IN6. One reading:
 *     ADC with emitter off (ambient) -> emitter on -> wait IR_LED_SETTLE_US -> ADC
 *     -> emitter off -> raw = on - off
 * The emitter is on for about 55 us per reading (limit IR_LED_MAX_ON_US = 100 us).
 *
 * ir_sensors_update() is called from the control tick and reads ONE sensor per call
 * (round-robin), so each sensor is refreshed every 3 ms and the interrupt stays short.
 *
 * Raw values rise steeply near walls. ir_sensor_mm() converts with a per-sensor
 * calibration table; the tables in ir_sensors.c are PLACEHOLDERS (TODO calibrate).
 */
#ifndef HW_IR_SENSORS_H
#define HW_IR_SENSORS_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    IR_LEFT = 0,
    IR_FRONT = 1,
    IR_RIGHT = 2,
    IR_COUNT = 3
} ir_id_t;

/* All emitters off. */
void ir_sensors_init(void);

/* Read the next sensor in the round-robin. Control tick only. */
void ir_sensors_update(void);

/* Latest ambient-cancelled reading (ADC counts, clamped at 0). */
int16_t ir_sensor_raw(ir_id_t id);

/* Latest ambient-only reading (emitter off), for diagnosing sunlight / lamps. */
int16_t ir_sensor_ambient(ir_id_t id);

/* Distance from the sensor to the wall (mm) from the calibration table. */
float ir_sensor_mm(ir_id_t id);

/* raw > threshold (IR_SIDE_WALL_THRESHOLD_RAW / IR_FRONT_WALL_THRESHOLD_RAW). */
bool ir_wall_present(ir_id_t id);

/* Incremented after each full L/F/R cycle; lets the main loop wait for fresh data. */
uint32_t ir_sensors_cycle_count(void);

/* Diagnostics (TEST_MODE_IR_DIAG only). focus = IR_LEFT/FRONT/RIGHT reads only that
 * sensor every tick (its emitter pulses every 1 ms); focus < 0 restores round-robin.
 * settle_us is the emitter-on time before the ADC sample, clamped so the emitter is
 * never on longer than IR_LED_MAX_ON_US. */
void ir_sensors_diag(int focus, uint32_t settle_us);

/* Latest emitter-on ADC reading (before ambient subtraction). */
int16_t ir_sensor_on(ir_id_t id);

#endif /* HW_IR_SENSORS_H */
