/*
 * pins.h - pin and peripheral-handle map (private to App/hw/).
 *
 * Mirrors the pin map in CLAUDE.md, which matches the KiCad schematic. The drivers use
 * these defines instead of CubeMX user labels, so the firmware does not depend on how
 * the pins were labelled in CubeMX. Peripheral pin muxing (AF) is done by the
 * CubeMX-generated init code.
 */
#ifndef HW_PINS_H
#define HW_PINS_H

#include "main.h" /* CubeMX: pulls in stm32f4xx_hal.h */

/* CubeMX peripheral handles (defined in main.c or tim.c/adc.c/... by CubeMX). */
extern TIM_HandleTypeDef htim2;  /* left encoder, 32-bit, PA15 / PB3          */
extern TIM_HandleTypeDef htim3;  /* right encoder, 16-bit, PB4 / PB5          */
extern TIM_HandleTypeDef htim4;  /* motor PWM: CH1 = PB6 right, CH2 = PB7 left */
extern TIM_HandleTypeDef htim5;  /* 1 kHz control loop tick                    */
extern ADC_HandleTypeDef hadc1;  /* IR receivers IN4 / IN5 / IN6               */
extern I2C_HandleTypeDef hi2c1;  /* LSM6DSO, PB8 / PB9                         */
extern UART_HandleTypeDef huart1;/* HC-05, PA9 / PA10                          */

/* Motors (DRV8838 PH/EN) */
#define PIN_MOTOR_R_PH_PORT   GPIOB
#define PIN_MOTOR_R_PH_PIN    GPIO_PIN_12
#define PIN_MOTOR_L_PH_PORT   GPIOB
#define PIN_MOTOR_L_PH_PIN    GPIO_PIN_13
#define MOTOR_R_PWM_CHANNEL   TIM_CHANNEL_1  /* PB6, U1 EN */
#define MOTOR_L_PWM_CHANNEL   TIM_CHANNEL_2  /* PB7, U2 EN */

/* IR emitters (high = on) */
#define PIN_IR_EMIT_L_PORT    GPIOA
#define PIN_IR_EMIT_L_PIN     GPIO_PIN_1
#define PIN_IR_EMIT_F_PORT    GPIOA
#define PIN_IR_EMIT_F_PIN     GPIO_PIN_2
#define PIN_IR_EMIT_R_PORT    GPIOA
#define PIN_IR_EMIT_R_PIN     GPIO_PIN_3

/* IR receivers */
#define ADC_CH_IR_L           ADC_CHANNEL_4  /* PA4 */
#define ADC_CH_IR_F           ADC_CHANNEL_5  /* PA5 */
#define ADC_CH_IR_R           ADC_CHANNEL_6  /* PA6 */
#define ADC_IR_SAMPLETIME     ADC_SAMPLETIME_84CYCLES /* 4.7 kOhm source */

/* IMU */
#define PIN_IMU_INT1_PORT     GPIOB
#define PIN_IMU_INT1_PIN      GPIO_PIN_10

/* User button (Black Pill KEY) */
#define PIN_BUTTON_PORT       GPIOA
#define PIN_BUTTON_PIN        GPIO_PIN_0

/* Status LED (active low) */
#define PIN_IMU_I2C_PORT      GPIOB          /* I2C1 bus-clear (imu.c) */
#define PIN_IMU_SCL_PIN       GPIO_PIN_8
#define PIN_IMU_SDA_PIN       GPIO_PIN_9

#define PIN_LED_PORT          GPIOC
#define PIN_LED_PIN           GPIO_PIN_13

/* Encoder timers */
#define ENCODER_L_TIM         htim2
#define ENCODER_R_TIM         htim3

#endif /* HW_PINS_H */
