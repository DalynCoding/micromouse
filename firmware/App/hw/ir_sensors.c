/*
 * ir_sensors.c - see ir_sensors.h.
 */
#include "hw/ir_sensors.h"

#include "config.h"
#include "hw/board.h"
#include "hw/pins.h"

typedef struct {
    int16_t raw;
    float mm;
} ir_cal_point_t;

/*
 * Calibration tables: raw (on - off) ADC counts -> distance in mm, sorted by raw
 * DESCENDING. Measured 2026-11-27 with TEST_MODE_IR (settle 30 us, receiver loads
 * 1 kOhm, LED 22 Ohm), flat wall, distance from the sensor tips.
 *
 * Each table starts at the sensor's PEAK. Closer than the peak the reading falls
 * again (the LED spot leaves the receiver's view), so a raw value cannot tell "very
 * close" from "farther": readings at or above the first entry report its distance,
 * and the firmware treats the peak distance as the minimum it can measure.
 * Below-peak points, for reference only:
 *     LEFT  10 mm 1168, 15 mm 2280      FRONT 10 mm 1120, 15 mm 1920
 *     RIGHT 10 mm 3065
 * Open space (no wall) reads 0 on all three.
 */
static const ir_cal_point_t k_cal_left[] = {
    { 2480,  20.0f },
    { 1920,  30.0f },
    { 1330,  40.0f },
    {  910,  50.0f },
    {  655,  60.0f },
    {  397,  80.0f },
    {  260, 100.0f },
    {  169, 120.0f },
    {   79, 150.0f },
    {   34, 180.0f },
};

static const ir_cal_point_t k_cal_front[] = {
    { 2500,  20.0f },
    { 1990,  30.0f },
    { 1415,  40.0f },
    {  995,  50.0f },
    {  750,  60.0f },
    {  469,  80.0f },
    {  310, 100.0f },
    {  230, 120.0f },
    {  146, 150.0f },
    {   86, 180.0f },
};

static const ir_cal_point_t k_cal_right[] = {
    { 3346,  15.0f },
    { 3260,  20.0f },
    { 2540,  30.0f },
    { 1695,  40.0f },
    { 1150,  50.0f },
    {  880,  60.0f },
    {  533,  80.0f },
    {  361, 100.0f },
    {  274, 120.0f },
    {  174, 150.0f },
    {  117, 180.0f },
};

#define CAL_LEN(t) ((int)(sizeof(t) / sizeof((t)[0])))

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint32_t adc_channel;
} ir_hw_t;

static const ir_hw_t k_hw[IR_COUNT] = {
    [IR_LEFT]  = { PIN_IR_EMIT_L_PORT, PIN_IR_EMIT_L_PIN, ADC_CH_IR_L },
    [IR_FRONT] = { PIN_IR_EMIT_F_PORT, PIN_IR_EMIT_F_PIN, ADC_CH_IR_F },
    [IR_RIGHT] = { PIN_IR_EMIT_R_PORT, PIN_IR_EMIT_R_PIN, ADC_CH_IR_R },
};

static volatile int16_t s_raw[IR_COUNT];
static volatile int16_t s_ambient[IR_COUNT];
static volatile int16_t s_on[IR_COUNT];
static volatile int8_t s_focus = -1;
static volatile uint32_t s_settle_us = IR_LED_SETTLE_US;
static volatile uint32_t s_cycles;
static uint8_t s_next;

static void emitters_all_off(void)
{
    for (int i = 0; i < IR_COUNT; i++) {
        HAL_GPIO_WritePin(k_hw[i].port, k_hw[i].pin, GPIO_PIN_RESET);
    }
}

/* Single conversion of one channel. ADC is configured by CubeMX for single,
 * software-triggered conversions; the channel is selected here. */
static uint16_t adc_read(uint32_t channel)
{
    ADC_ChannelConfTypeDef cfg = { 0 };
    cfg.Channel = channel;
    cfg.Rank = 1;
    cfg.SamplingTime = ADC_IR_SAMPLETIME;
    if (HAL_ADC_ConfigChannel(&hadc1, &cfg) != HAL_OK) {
        return 0;
    }
    if (HAL_ADC_Start(&hadc1) != HAL_OK) {
        return 0;
    }
    if (HAL_ADC_PollForConversion(&hadc1, 1) != HAL_OK) {
        return 0;
    }
    return (uint16_t)HAL_ADC_GetValue(&hadc1);
}

void ir_sensors_init(void)
{
    emitters_all_off();
    for (int i = 0; i < IR_COUNT; i++) {
        s_raw[i] = 0;
        s_ambient[i] = 0;
    }
    s_next = 0;
    s_cycles = 0;
}

void ir_sensors_update(void)
{
    if (s_focus >= 0) {
        s_next = (uint8_t)s_focus;
    }
    const ir_hw_t *hw = &k_hw[s_next];

    uint16_t off = adc_read(hw->adc_channel);
    HAL_GPIO_WritePin(hw->port, hw->pin, GPIO_PIN_SET);
    board_delay_us(s_settle_us);
    uint16_t on = adc_read(hw->adc_channel);
    HAL_GPIO_WritePin(hw->port, hw->pin, GPIO_PIN_RESET);

    int32_t diff = (int32_t)on - (int32_t)off;
    s_raw[s_next] = (int16_t)(diff > 0 ? diff : 0);
    s_ambient[s_next] = (int16_t)off;
    s_on[s_next] = (int16_t)on;

    s_next++;
    if (s_next >= IR_COUNT) {
        s_next = 0;
        s_cycles++;
    }
}

int16_t ir_sensor_raw(ir_id_t id)     { return (id < IR_COUNT) ? s_raw[id] : 0; }
int16_t ir_sensor_ambient(ir_id_t id) { return (id < IR_COUNT) ? s_ambient[id] : 0; }
int16_t ir_sensor_on(ir_id_t id)      { return (id < IR_COUNT) ? s_on[id] : 0; }

void ir_sensors_diag(int focus, uint32_t settle_us)
{
    /* leave room for the ~4 us ADC conversion inside the on-time */
    const uint32_t max_settle = IR_LED_MAX_ON_US - 10u;
    s_settle_us = (settle_us > max_settle) ? max_settle : settle_us;
    s_focus = (focus >= 0 && focus < IR_COUNT) ? (int8_t)focus : (int8_t)-1;
}
uint32_t ir_sensors_cycle_count(void) { return s_cycles; }

static float interpolate(const ir_cal_point_t *t, int n, int16_t raw)
{
    if (raw >= t[0].raw) {
        return t[0].mm;
    }
    for (int i = 1; i < n; i++) {
        if (raw >= t[i].raw) {
            float span = (float)(t[i - 1].raw - t[i].raw);
            float frac = (float)(raw - t[i].raw) / span;
            return t[i].mm + frac * (t[i - 1].mm - t[i].mm);
        }
    }
    return t[n - 1].mm; /* beyond the table: report the maximum range */
}

float ir_raw_to_mm(ir_id_t id, int16_t raw)
{
    switch (id) {
    case IR_LEFT:  return interpolate(k_cal_left,  CAL_LEN(k_cal_left),  raw);
    case IR_FRONT: return interpolate(k_cal_front, CAL_LEN(k_cal_front), raw);
    case IR_RIGHT: return interpolate(k_cal_right, CAL_LEN(k_cal_right), raw);
    default:       return 0.0f;
    }
}

bool ir_raw_is_wall(ir_id_t id, int16_t raw)
{
    if (id >= IR_COUNT || raw <= 0) {
        return false;
    }
    float max_mm = (id == IR_FRONT) ? IR_FRONT_WALL_MAX_MM : IR_SIDE_WALL_MAX_MM;
    return ir_raw_to_mm(id, raw) < max_mm;
}

float ir_sensor_mm(ir_id_t id)
{
    return (id < IR_COUNT) ? ir_raw_to_mm(id, s_raw[id]) : 0.0f;
}

bool ir_wall_present(ir_id_t id)
{
    return (id < IR_COUNT) && ir_raw_is_wall(id, s_raw[id]);
}
