/*
 * encoders.c - see encoders.h.
 */
#include "hw/encoders.h"

#include "config.h"
#include "hw/pins.h"

/* Speed low-pass: new = old + alpha * (raw - old). 0.1 at 1 kHz = ~16 Hz corner. */
#define SPEED_FILTER_ALPHA 0.1f

static uint16_t s_last_l;
static uint16_t s_last_r;
static volatile int32_t s_total_l;
static volatile int32_t s_total_r;
static volatile float s_speed_l;
static volatile float s_speed_r;

/* Force 4x quadrature decoding (count both edges of both channels) and a short input
 * filter, whatever CubeMX was set to. ENCODER_CPR assumes 4x; with
 * CubeMX's "TI1" mode the timer would count half as many and every distance would be
 * off by 2x. Must run before the timer channels are enabled. */
#define ENCODER_INPUT_FILTER 4u /* ICxF = 4: fDTS/2, N = 6 -> ~120 ns at 100 MHz */

static void force_x4_decoding(TIM_HandleTypeDef *htim)
{
    TIM_TypeDef *tim = htim->Instance;
    tim->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
    tim->SMCR = (tim->SMCR & ~TIM_SMCR_SMS) | TIM_ENCODERMODE_TI12;
    tim->CCMR1 = (tim->CCMR1 & ~(TIM_CCMR1_IC1F | TIM_CCMR1_IC2F)) |
                 (ENCODER_INPUT_FILTER << TIM_CCMR1_IC1F_Pos) |
                 (ENCODER_INPUT_FILTER << TIM_CCMR1_IC2F_Pos);
}

void encoders_init(void)
{
    force_x4_decoding(&ENCODER_L_TIM);
    force_x4_decoding(&ENCODER_R_TIM);
    HAL_TIM_Encoder_Start(&ENCODER_L_TIM, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&ENCODER_R_TIM, TIM_CHANNEL_ALL);
    s_last_l = (uint16_t)__HAL_TIM_GET_COUNTER(&ENCODER_L_TIM);
    s_last_r = (uint16_t)__HAL_TIM_GET_COUNTER(&ENCODER_R_TIM);
    s_total_l = 0;
    s_total_r = 0;
    s_speed_l = 0.0f;
    s_speed_r = 0.0f;
}

void encoders_update(void)
{
    /* Only the low 16 bits are used for both timers: the difference of two 16-bit
     * samples is correct across wrap-around as long as fewer than 32768 counts pass
     * per tick (true by several orders of magnitude). Works for TIM2 (ARR 0xFFFFFFFF)
     * and TIM3 (ARR 0xFFFF). */
    uint16_t now_l = (uint16_t)__HAL_TIM_GET_COUNTER(&ENCODER_L_TIM);
    uint16_t now_r = (uint16_t)__HAL_TIM_GET_COUNTER(&ENCODER_R_TIM);
    int32_t dl = (int16_t)(uint16_t)(now_l - s_last_l);
    int32_t dr = (int16_t)(uint16_t)(now_r - s_last_r);
    s_last_l = now_l;
    s_last_r = now_r;

    if (ENCODER_LEFT_INVERT)  dl = -dl;
    if (ENCODER_RIGHT_INVERT) dr = -dr;

    s_total_l += dl;
    s_total_r += dr;

    float raw_l = (float)dl * (MM_PER_COUNT * (float)CONTROL_LOOP_HZ);
    float raw_r = (float)dr * (MM_PER_COUNT * (float)CONTROL_LOOP_HZ);
    s_speed_l += SPEED_FILTER_ALPHA * (raw_l - s_speed_l);
    s_speed_r += SPEED_FILTER_ALPHA * (raw_r - s_speed_r);
}

int32_t encoders_left_counts(void)  { return s_total_l; }
int32_t encoders_right_counts(void) { return s_total_r; }

float encoders_left_mm(void)  { return (float)s_total_l * MM_PER_COUNT; }
float encoders_right_mm(void) { return (float)s_total_r * MM_PER_COUNT; }
float encoders_distance_mm(void)
{
    return 0.5f * (encoders_left_mm() + encoders_right_mm());
}

float encoders_left_speed_mm_s(void)  { return s_speed_l; }
float encoders_right_speed_mm_s(void) { return s_speed_r; }
float encoders_speed_mm_s(void)       { return 0.5f * (s_speed_l + s_speed_r); }

float encoders_left_turns(void)  { return (float)s_total_l / COUNTS_PER_WHEEL_REV; }
float encoders_right_turns(void) { return (float)s_total_r / COUNTS_PER_WHEEL_REV; }
