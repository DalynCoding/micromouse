/*
 * led.c - see led.h.
 */
#include "hw/led.h"

#include "hw/pins.h"

static led_pattern_t s_pattern = LED_PATTERN_OFF;
static uint32_t s_last_toggle_ms;

void led_set(bool on)
{
    /* active low */
    HAL_GPIO_WritePin(PIN_LED_PORT, PIN_LED_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void led_on(void)     { led_set(true); }
void led_off(void)    { led_set(false); }
void led_toggle(void) { HAL_GPIO_TogglePin(PIN_LED_PORT, PIN_LED_PIN); }

void led_init(void)
{
    s_pattern = LED_PATTERN_OFF;
    led_off();
}

void led_set_pattern(led_pattern_t pattern)
{
    s_pattern = pattern;
    if (pattern == LED_PATTERN_OFF) {
        led_off();
    } else if (pattern == LED_PATTERN_ON) {
        led_on();
    }
}

void led_update(uint32_t now_ms)
{
    uint32_t half_period_ms;
    switch (s_pattern) {
    case LED_PATTERN_SLOW:  half_period_ms = 500u; break;
    case LED_PATTERN_FAST:  half_period_ms = 100u; break;
    case LED_PATTERN_ERROR: half_period_ms = 50u;  break;
    default: return;
    }
    if ((now_ms - s_last_toggle_ms) >= half_period_ms) {
        s_last_toggle_ms = now_ms;
        led_toggle();
    }
}
