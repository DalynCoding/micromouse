/*
 * button.h - Black Pill KEY button on PA0.
 *
 * PA0 is not used on the PCB and is not configured by CubeMX; button_init() sets it up
 * as an input with the pull resistor chosen by BUTTON_PULL in config.h. Which level
 * means "pressed" is not assumed: find it with TEST_MODE_BUTTON and record it in
 * BUTTON_PRESSED_LEVEL.
 */
#ifndef HW_BUTTON_H
#define HW_BUTTON_H

#include <stdint.h>

/* PA0 as input with BUTTON_PULL. */
void button_init(void);

/* Raw pin level, 0 or 1 (no debouncing). */
uint8_t button_level(void);

/* Diagnostic: switch PA0 to `pull` (BUTTON_PULL_NONE / _UP / _DOWN), let it settle,
 * read the level, then restore BUTTON_PULL. Main loop only (busy-waits ~1 ms). */
uint8_t button_probe_level(int pull);

#endif /* HW_BUTTON_H */
