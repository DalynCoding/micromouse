/*
 * led.h - status LED on PC13 (onboard, active low).
 *
 * led_on/led_off/led_toggle set the LED directly. led_set_pattern() + led_update()
 * give non-blocking blink patterns driven from the main loop.
 */
#ifndef HW_LED_H
#define HW_LED_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LED_PATTERN_OFF = 0,
    LED_PATTERN_ON,
    LED_PATTERN_SLOW,      /* 1 Hz: idle / done            */
    LED_PATTERN_FAST,      /* 5 Hz: countdown              */
    LED_PATTERN_ERROR      /* 10 Hz: fault, needs a reset  */
} led_pattern_t;

/* LED off. */
void led_init(void);

void led_on(void);
void led_off(void);
void led_toggle(void);
void led_set(bool on);

/* Select a blink pattern; call led_update() often from the main loop. */
void led_set_pattern(led_pattern_t pattern);
void led_update(uint32_t now_ms);

#endif /* HW_LED_H */
