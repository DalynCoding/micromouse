/*
 * encoders.h - wheel encoders on TIM2 (left, 32-bit) and TIM3 (right, 16-bit).
 *
 * Both timers run in encoder mode TI1+TI2 (4x decoding = 12 counts per motor-shaft
 * revolution). encoders_update() is called once per control tick: it reads both
 * counters, accumulates signed 32-bit totals (16-bit wrap handled), and updates a
 * low-pass filtered speed.
 *
 * mm per count = MM_PER_COUNT from config.h (derived from the drive-train constants
 * and DISTANCE_CAL): 1337.7 counts per wheel turn, 0.0728 mm per count.
 *
 * Skid steer: encoders over-report rotation in turns. Use them for distance only.
 */
#ifndef HW_ENCODERS_H
#define HW_ENCODERS_H

#include <stdbool.h>
#include <stdint.h>

/* Start both encoder timers and zero the totals. */
void encoders_init(void);

/* Read counters; call exactly once per control tick (CONTROL_DT_S). */
void encoders_update(void);

/* Signed totals since init (counts), positive = forward after the invert flags. */
int32_t encoders_left_counts(void);
int32_t encoders_right_counts(void);

/* Distance since init (mm), and the average of both sides. */
float encoders_left_mm(void);
float encoders_right_mm(void);
float encoders_distance_mm(void);

/* Filtered wheel speeds (mm/s) and the average. */
float encoders_left_speed_mm_s(void);
float encoders_right_speed_mm_s(void);
float encoders_speed_mm_s(void);

/* Wheel revolutions since init (counts / COUNTS_PER_WHEEL_REV). */
float encoders_left_turns(void);
float encoders_right_turns(void);

#endif /* HW_ENCODERS_H */
