/*
 * imu.c - see imu.h.
 */
#include "hw/imu.h"

#include "config.h"
#include "hw/pins.h"

/* LSM6DSO registers */
#define REG_CTRL1_XL   0x10u
#define REG_CTRL2_G    0x11u
#define REG_CTRL3_C    0x12u
#define REG_WHO_AM_I   0x0Fu
#define REG_OUTZ_L_G   0x26u

#define WHO_AM_I_VALUE 0x6Cu

#define CTRL3_C_SW_RESET 0x01u
#define CTRL3_C_IF_INC   0x04u
#define CTRL3_C_BDU      0x40u

/* ODR_G = 1000b (1.66 kHz) in bits 7:4, FS_G = 10b (+/-1000 dps) in bits 3:2 */
#define CTRL2_G_VALUE    0x88u

#define I2C_ADDR_8BIT  ((uint16_t)(IMU_I2C_ADDR_7BIT << 1))

static bool s_ok;
static uint8_t s_who_am_i;
static volatile float s_rate_dps;
static volatile float s_heading_deg;
static volatile float s_bias_dps;
static volatile bool s_calibrating;
static volatile uint32_t s_errors;
static float s_cal_sum;
static uint32_t s_cal_count;

static bool write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, I2C_ADDR_8BIT, reg, I2C_MEMADD_SIZE_8BIT, &value, 1,
                             IMU_I2C_TIMEOUT_MS) == HAL_OK;
}

static bool read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1, I2C_ADDR_8BIT, reg, I2C_MEMADD_SIZE_8BIT, buf, len,
                            IMU_I2C_TIMEOUT_MS) == HAL_OK;
}

bool imu_init(void)
{
    s_ok = false;
    s_who_am_i = 0;
    s_rate_dps = 0.0f;
    s_heading_deg = 0.0f;
    s_bias_dps = 0.0f;
    s_calibrating = false;
    s_errors = 0;

    if (!read_regs(REG_WHO_AM_I, &s_who_am_i, 1) || s_who_am_i != WHO_AM_I_VALUE) {
        return false;
    }

    /* software reset, then wait (datasheet: ~50 us) */
    if (!write_reg(REG_CTRL3_C, CTRL3_C_SW_RESET)) {
        return false;
    }
    for (int i = 0; i < 10; i++) {
        uint8_t v = CTRL3_C_SW_RESET;
        HAL_Delay(1);
        if (read_regs(REG_CTRL3_C, &v, 1) && (v & CTRL3_C_SW_RESET) == 0) {
            break;
        }
    }

    if (!write_reg(REG_CTRL3_C, CTRL3_C_BDU | CTRL3_C_IF_INC)) return false;
    if (!write_reg(REG_CTRL1_XL, 0x00u))                       return false;
    if (!write_reg(REG_CTRL2_G, CTRL2_G_VALUE))                return false;

    uint8_t check = 0;
    if (!read_regs(REG_CTRL2_G, &check, 1) || check != CTRL2_G_VALUE) {
        return false;
    }
    HAL_Delay(100); /* gyro turn-on time (~70 ms) before the first samples are valid */
    s_ok = true;
    return true;
}

bool imu_ok(void)          { return s_ok; }
uint8_t imu_who_am_i(void) { return s_who_am_i; }

void imu_update(void)
{
    if (!s_ok) {
        return;
    }
    uint8_t b[2];
    if (!read_regs(REG_OUTZ_L_G, b, 2)) {
        s_errors++;
        return; /* keep the previous rate for this tick */
    }
    int16_t raw = (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
    float dps = (float)raw * (IMU_GYRO_SENS_MDPS_PER_LSB / 1000.0f);
    if (IMU_GYRO_Z_INVERT) {
        dps = -dps;
    }

    if (s_calibrating) {
        s_cal_sum += dps;
        s_cal_count++;
        if (s_cal_count >= IMU_CALIB_SAMPLES) {
            s_bias_dps = s_cal_sum / (float)s_cal_count;
            s_heading_deg = 0.0f;
            s_calibrating = false;
        }
        s_rate_dps = dps - s_bias_dps;
        return;
    }

    s_rate_dps = dps - s_bias_dps;
    s_heading_deg += s_rate_dps * CONTROL_DT_S;
}

void imu_start_calibration(void)
{
    s_cal_sum = 0.0f;
    s_cal_count = 0;
    s_calibrating = true; /* set last: the control tick starts accumulating now */
}

bool imu_calibrating(void)     { return s_calibrating; }
float imu_bias_dps(void)       { return s_bias_dps; }
float imu_rate_dps(void)       { return s_rate_dps; }
float imu_heading_deg(void)    { return s_heading_deg; }
void imu_set_heading(float d)  { s_heading_deg = d; }
uint32_t imu_error_count(void) { return s_errors; }
