/*
 * board.c - see board.h.
 */
#include "hw/board.h"

#include "config.h"
#include "hw/pins.h"

void board_safe_outputs(void)
{
    HAL_GPIO_WritePin(PIN_IR_EMIT_L_PORT, PIN_IR_EMIT_L_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_IR_EMIT_F_PORT, PIN_IR_EMIT_F_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_IR_EMIT_R_PORT, PIN_IR_EMIT_R_PIN, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_L_PWM_CHANNEL, 0);
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_R_PWM_CHANNEL, 0);
    HAL_GPIO_WritePin(PIN_MOTOR_L_PH_PORT, PIN_MOTOR_L_PH_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_MOTOR_R_PH_PORT, PIN_MOTOR_R_PH_PIN, GPIO_PIN_RESET);
}

void board_init(void)
{
    /* Interrupt priorities (lower number = more urgent). CubeMX should already set
     * these (docs/cubemx-setup.md), but they matter for safety, so force them:
     * control_tick() runs blocking I2C / ADC reads with HAL timeouts inside the TIM5
     * interrupt. Those timeouts count SysTick, so SysTick must be able to preempt
     * TIM5, otherwise a stuck I2C bus would hang the control loop with the motors
     * running. Setting a priority does not enable an interrupt. */
    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
    HAL_NVIC_SetPriority(TIM5_IRQn, 1, 0);
    HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);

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
