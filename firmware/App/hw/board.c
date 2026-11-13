/*
 * board.c - see board.h.
 */
#include "hw/board.h"

#include "config.h"
#include "hw/pins.h"

void board_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t board_apb1_timer_clock_hz(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    /* Timer clocks run at 2 x PCLK1 when the APB1 prescaler is not 1. */
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) {
        return pclk1 * 2u;
    }
    return pclk1;
}

void board_start_control_tick(void)
{
    /* Force 1 MHz counter / CONTROL_LOOP_HZ update, whatever CubeMX was set to. */
    uint32_t timclk = board_apb1_timer_clock_hz();
    __HAL_TIM_DISABLE(&htim5);
    __HAL_TIM_SET_PRESCALER(&htim5, (timclk / 1000000u) - 1u);
    __HAL_TIM_SET_AUTORELOAD(&htim5, (1000000u / CONTROL_LOOP_HZ) - 1u);
    __HAL_TIM_SET_COUNTER(&htim5, 0);
    htim5.Instance->EGR = TIM_EGR_UG;            /* load prescaler now */
    __HAL_TIM_CLEAR_FLAG(&htim5, TIM_FLAG_UPDATE); /* no spurious first interrupt */
    HAL_TIM_Base_Start_IT(&htim5);
}

void board_stop_control_tick(void)
{
    HAL_TIM_Base_Stop_IT(&htim5);
}

uint32_t board_millis(void)
{
    return HAL_GetTick();
}

void board_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

void board_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000u);
    while ((DWT->CYCCNT - start) < cycles) {
    }
}

uint32_t board_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t board_cycles_per_us(void)
{
    return SystemCoreClock / 1000000u;
}

uint32_t board_critical_enter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void board_critical_exit(uint32_t state)
{
    __set_PRIMASK(state);
}
