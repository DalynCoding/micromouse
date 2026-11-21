/*
 * board.h - board-level services: time, delays, critical sections, control tick timer.
 *
 * Small helpers that the rest of App/ needs from the HAL, so that control/ and app.c
 * never call HAL functions directly.
 */
#ifndef HW_BOARD_H
#define HW_BOARD_H

#include <stdint.h>

/* Drive every output that can draw power to its safe state: IR emitters PA1-PA3 low,
 * motor PWM duty 0 (TIM4 CCR1/CCR2) and motor direction pins low. CubeMX's GPIO init
 * already starts these pins low; this repeats it explicitly. Call it FIRST in
 * app_init(), before anything that can fail or block. */
void board_safe_outputs(void);

/* Enable the DWT cycle counter (used for microsecond delays). Call once at start-up. */
void board_init(void);

/* Program TIM5 for CONTROL_LOOP_HZ and start its update interrupt. Call last in
 * app_init(), after all drivers are initialised. The interrupt calls control_tick()
 * through HAL_TIM_PeriodElapsedCallback() in main.c. */
void board_start_control_tick(void);

/* Stop the TIM5 interrupt. Motors keep their last duty, so stop them first. */
void board_stop_control_tick(void);

/* Milliseconds since reset (HAL tick, 1 kHz SysTick). */
uint32_t board_millis(void);

/* Busy-wait. board_delay_ms() must only be used from the main loop. */
void board_delay_ms(uint32_t ms);
void board_delay_us(uint32_t us);

/* Disable / restore interrupts around short multi-word updates shared with the
 * control loop. Usage:  uint32_t s = board_critical_enter(); ...; board_critical_exit(s); */
uint32_t board_critical_enter(void);
void board_critical_exit(uint32_t state);

/* CPU cycle counter (DWT->CYCCNT) and cycles per microsecond, for timing code. */
uint32_t board_cycles(void);
uint32_t board_cycles_per_us(void);

/* Timer input clock for timers on APB1 (TIM2..TIM5), in Hz. */
uint32_t board_apb1_timer_clock_hz(void);

#endif /* HW_BOARD_H */
