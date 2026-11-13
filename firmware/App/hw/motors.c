/*
 * motors.c - see motors.h.
 */
#include "hw/motors.h"

#include "config.h"
#include "hw/board.h"
#include "hw/pins.h"

static volatile float s_left;
static volatile float s_right;
static uint32_t s_period_counts; /* ARR + 1 */

static float clamp_duty(float d)
{
    if (d > MOTOR_MAX_DUTY)  return MOTOR_MAX_DUTY;
    if (d < -MOTOR_MAX_DUTY) return -MOTOR_MAX_DUTY;
    if (d != d)              return 0.0f; /* NaN */
    return d;
}

static void apply(uint32_t channel, GPIO_TypeDef *ph_port, uint16_t ph_pin,
                  float duty, int invert)
{
    if (invert) {
        duty = -duty;
    }
    /* PH low = OUT1 high / OUT2 low ("forward" before inversion), PH high = reverse */
    GPIO_PinState ph = (duty < 0.0f) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    float mag = (duty < 0.0f) ? -duty : duty;
    uint32_t ccr = (uint32_t)(mag * (float)s_period_counts + 0.5f);
    if (ccr > s_period_counts) {
        ccr = s_period_counts;
    }
    HAL_GPIO_WritePin(ph_port, ph_pin, ph);
    __HAL_TIM_SET_COMPARE(&htim4, channel, ccr);
}

void motors_init(void)
{
    /* Counter clock = timer clock (no prescaler), period for MOTOR_PWM_FREQ_HZ.
     * 100 MHz / 20 kHz = 5000 counts. */
    uint32_t timclk = board_apb1_timer_clock_hz();
    s_period_counts = timclk / MOTOR_PWM_FREQ_HZ;

    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_R_PWM_CHANNEL, 0);
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_L_PWM_CHANNEL, 0);
    __HAL_TIM_SET_PRESCALER(&htim4, 0);
    __HAL_TIM_SET_AUTORELOAD(&htim4, s_period_counts - 1u);
    htim4.Instance->EGR = TIM_EGR_UG;

    HAL_GPIO_WritePin(PIN_MOTOR_R_PH_PORT, PIN_MOTOR_R_PH_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PIN_MOTOR_L_PH_PORT, PIN_MOTOR_L_PH_PIN, GPIO_PIN_RESET);

    HAL_TIM_PWM_Start(&htim4, MOTOR_R_PWM_CHANNEL);
    HAL_TIM_PWM_Start(&htim4, MOTOR_L_PWM_CHANNEL);
    motors_stop();
}

void motors_set(float left_duty, float right_duty)
{
    float l = clamp_duty(left_duty);
    float r = clamp_duty(right_duty);
    s_left = l;
    s_right = r;
    apply(MOTOR_L_PWM_CHANNEL, PIN_MOTOR_L_PH_PORT, PIN_MOTOR_L_PH_PIN, l, MOTOR_LEFT_INVERT);
    apply(MOTOR_R_PWM_CHANNEL, PIN_MOTOR_R_PH_PORT, PIN_MOTOR_R_PH_PIN, r, MOTOR_RIGHT_INVERT);
}

void motors_stop(void)
{
    s_left = 0.0f;
    s_right = 0.0f;
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_L_PWM_CHANNEL, 0);
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_R_PWM_CHANNEL, 0);
}

float motors_get_left(void)  { return s_left; }
float motors_get_right(void) { return s_right; }
