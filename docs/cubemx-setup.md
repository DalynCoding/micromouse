# CubeMX / CubeIDE setup

The CubeMX project (`firmware/firmware.ioc`) exists and sections 4–6 below are done
(`main.c` hooks, `App/` in `.cproject`, linker script). This file records the intended
settings in case the project is regenerated or recreated.
The firmware forces the critical timer values itself (TIM4 period, TIM5 rate), but the
pin muxing, clocks and NVIC settings must come from CubeMX.

All pins below were checked against the KiCad netlist (`hardware/MicromousePCB`) and
match the pin map in `CLAUDE.md`.

## Known CubeMX fixes (checked 2026-11-14 against `firmware.ioc`)

The generated project differs from the settings below in these places. Open
`firmware.ioc`, change them, then *Project → Generate Code* (user code is kept).

| # | Where | Now | Change to | Why |
|---|---|---|---|---|
| 1 | *System Core → NVIC* | USART1 global interrupt **off** | **Enabled** | **Required.** Telemetry/printf uses interrupt-driven TX; without `USART1_IRQHandler` nothing is ever sent over Bluetooth after the first buffer. |
| 2 | *System Core → NVIC* | SysTick priority 15, TIM5 0 | SysTick **0**, TIM5 **1**, USART1 **2** | `board_init()` forces these at run time, so this only keeps the `.ioc` honest. |
| 3 | *Timers → TIM2* and *TIM3* | Encoder Mode = TI1, filter 0 | Encoder Mode = **TI1 and TI2**, Input Filter **4** (both channels) | `encoders_init()` forces 4x decoding and the filter, so this keeps the `.ioc` honest. |
| 4 | PC13 (*GPIO*) | initial output level Low (LED **on** at boot) | **High** | LED is active low. `led_init()` turns it off, so this is cosmetic. |
| 5 | PB10 | GPIO_EXTI10 (rising edge, EXTI15_10 interrupt enabled at priority 0) | **GPIO_Input**, no pull | The IMU interrupt is not used. Harmless unless INT1 is configured, but it should not be an enabled priority-0 interrupt. |
| 6 | *Timers → TIM4* | auto-reload preload Disable | Enable | Minor: `motors_init()` sets ARR before PWM starts and it never changes. |

The clock tree (PLL /M 12, ×N 96, /P 2 → 100 MHz, APB1 50 MHz) is a valid alternative
to the /25 ×200 values below. Every pin matches the pin map.

## 1. New project

- *File → New → STM32 Project*, part **STM32F411CEUx**.
- Project name **`firmware`**, location **`~/Documents/Micromouse`** (unselect "Use
  default location"), so the project root is the existing `firmware/` folder and
  `App/` sits next to `Core/`. CubeMX does not touch unknown folders.
- *Project Manager → Code Generator*: tick **Keep User Code when re-generating**.
  "Generate peripheral initialization as a pair of .c/.h files" works either way.

## 2. Pinout & Configuration

| Category | Setting |
|---|---|
| **SYS** | Debug = **Serial Wire**. This is required: it frees PA15, PB3 and PB4 from JTAG for the encoders. Timebase source = **SysTick**. |
| **RCC** | HSE = **Crystal/Ceramic Resonator**. LSE = Disable (PC14/PC15 stay free). |
| **TIM2** (left encoder) | Combined Channels = **Encoder Mode**, Encoder Mode = **TI1 and TI2**, Prescaler 0, Counter Period **4294967295**, Input Filter 4 on both channels. **Move the pins**: CubeMX defaults to PA0/PA1. Click PA15 → `TIM2_CH1` and PB3 → `TIM2_CH2`. |
| **TIM3** (right encoder) | Encoder Mode, TI1 and TI2, Prescaler 0, Counter Period **65535**, Input Filter 4. **Move the pins**: the default PA6/PA7 clashes with IR receiver RIGHT on PA6. Use PB4 → `TIM3_CH1` and PB5 → `TIM3_CH2`. |
| **TIM4** (motor PWM) | Channel1 = **PWM Generation CH1** (PB6), Channel2 = **PWM Generation CH2** (PB7). Prescaler 0, Counter Period **4999** (20 kHz at a 100 MHz timer clock), auto-reload preload Enable, PWM mode 1, Pulse 0, polarity High. |
| **TIM5** (control tick) | Clock Source = Internal Clock, Prescaler **99**, Counter Period **999** (1 kHz). NVIC: **TIM5 global interrupt enabled**. |
| **ADC1** | Tick **IN4, IN5, IN6**. Clock prescaler PCLK2/4, 12-bit, right aligned, **Scan Conversion Mode Disabled**, **Continuous Conversion Disabled**, Discontinuous Disabled, Number of Conversion 1, External Trigger = Software, EOC = end of single channel conversion. Rank 1 can be any channel with sampling time **84 Cycles** (the firmware selects the channel and sampling time for each read). |
| **I2C1** | I2C, Speed Mode = **Fast Mode**, 400000 Hz. **Move the pins**: the default PB6/PB7 clashes with the motor PWM. Use PB8 → `I2C1_SCL` and PB9 → `I2C1_SDA`. Pololu carriers normally have their own I2C pull-ups; if WHO_AM_I fails, check for them. |
| **USART1** | Asynchronous, **9600** baud, 8 bits, no parity, 1 stop bit, TX + RX on PA9/PA10. NVIC: **USART1 global interrupt enabled** (telemetry uses interrupt-driven TX). |
| **GPIO outputs** | PA1, PA2, PA3 (IR emitters L/F/R): Output, **initial level Low**, push-pull, no pull. PB12, PB13 (motor PH R/L): Output, Low. PC13 (LED): Output, **initial level High** (LED is active low, so High = off). |
| **GPIO input** | PB10 (IMU INT1): GPIO_Input, no pull. Not used by the firmware yet. |

User labels are optional: the firmware uses its own pin defines in `App/hw/pins.h`.

### NVIC priorities (*System Core → NVIC*)

| Interrupt | Preemption priority |
|---|---|
| Time base: System tick timer | **0** (newer CubeMX defaults this to 15; change it) |
| TIM5 global interrupt | **1** |
| USART1 global interrupt | **2** |

The control tick (TIM5) does blocking I2C and ADC reads with HAL timeouts, and those
timeouts need SysTick to keep running *inside* the TIM5 interrupt. If SysTick has a
lower priority than TIM5, a stuck I2C bus would hang the interrupt forever.

## 3. Clock Configuration

HSE 25 MHz → PLL source HSE, **/M = 25, ×N = 200, /P = 2** → SYSCLK **100 MHz**
(or type 100 in the HCLK box and let CubeMX solve it).
AHB /1 = 100 MHz, **APB1 /2 = 50 MHz** (APB1 timer clocks 100 MHz), APB2 /1 = 100 MHz.
/Q = 4 is fine (USB is not used).

## 4. `main.c` hooks (only inside USER CODE blocks)

```c
/* USER CODE BEGIN Includes */
#include "app.h"
#include "control/control_loop.h"
/* USER CODE END Includes */
```

```c
  /* USER CODE BEGIN 2 */
  app_init();   /* starts PWM (TIM4), encoders (TIM2/TIM3) and the 1 kHz tick (TIM5) */
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    app_run();
  }
  /* USER CODE END 3 */
```

```c
/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM5) {
    control_tick();
  }
}
/* USER CODE END 4 */
```

If you ever switch the SYS timebase from SysTick to a timer, CubeMX generates its own
`HAL_TIM_PeriodElapsedCallback()` in `main.c`. In that case, put the `if (htim->Instance
== TIM5) control_tick();` lines inside its `USER CODE BEGIN Callback 1` block and
delete the copy in block 4.

The timers are started by the drivers (`motors_init`, `encoders_init`,
`control_start`), not in `main.c`, so the start-up order stays in one place
(`app_init`).

## 5. Add `App/` to the build

CubeIDE only compiles `Core/` and `Drivers/` by default.

1. Press F5 on the project so `App` shows up in the Project Explorer.
2. *Project → Properties → C/C++ General → Paths and Symbols*, Configuration =
   **[All configurations]**.
3. **Source Location** tab → *Add Folder…* → tick `App` → OK.
4. **Includes** tab → Language *GNU C* → *Add…* → Directory `../App` → OK.
5. *Apply and Close*, then *Project → Build Project*.

The firmware uses `sqrtf`/`roundf`/`fabsf`. CubeIDE links `-lm` by default, so nothing to
add there. `printf` floats are not used, so "Use float with printf" is not needed.

## 6. Linker script: keep code out of the maze storage sector

The maze is saved in flash sector 7 (0x08060000 – 0x0807FFFF). In
`STM32F411CEUX_FLASH.ld`, change

```
FLASH    (rx)    : ORIGIN = 0x8000000,   LENGTH = 512K
```
to
```
FLASH    (rx)    : ORIGIN = 0x8000000,   LENGTH = 384K
```

so the linker reports an error if the program ever grows into that sector.

## 7. Optional: hardware watchdog

The software heartbeat in `control_loop.c` stops the motors if the main loop or the
control tick stops. For extra safety you can enable **IWDG** in CubeMX later. It is not
used yet.
