/*
 * button.c - see button.h.
 */
#include "hw/button.h"

#include "config.h"
#include "hw/board.h"
#include "hw/pins.h"

static void configure(int pull)
{
    GPIO_InitTypeDef cfg = { 0 };
    cfg.Pin = PIN_BUTTON_PIN;
    cfg.Mode = GPIO_MODE_INPUT;
    cfg.Pull = (pull == BUTTON_PULL_UP)     ? GPIO_PULLUP
             : (pull == BUTTON_PULL_DOWN)   ? GPIO_PULLDOWN
                                            : GPIO_NOPULL;
    cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(PIN_BUTTON_PORT, &cfg);
}

void button_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    configure(BUTTON_PULL);
}

uint8_t button_level(void)
{
    return (HAL_GPIO_ReadPin(PIN_BUTTON_PORT, PIN_BUTTON_PIN) == GPIO_PIN_SET) ? 1u : 0u;
}

uint8_t button_probe_level(int pull)
{
    configure(pull);
    board_delay_us(1000u); /* ~40 kOhm internal pull + pin capacitance: µs, be generous */
    uint8_t level = button_level();
    configure(BUTTON_PULL);
    return level;
}
