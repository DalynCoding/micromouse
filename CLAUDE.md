# Micromouse – project reference

Autonomous maze-solving robot for a **classic micromouse maze** (16 × 16 cells, 180 mm
cell pitch, 168 mm corridors, goal = the 4 centre cells, start = corner cell (0,0) facing
north). This file is the source of truth for hardware facts and design decisions. If code
and this file disagree, ask before changing either.

## Repository layout

```
firmware/     STM32CubeIDE project (CubeMX-generated, .ioc is the peripheral config)
  Core/       generated HAL init code – edit ONLY inside /* USER CODE BEGIN/END */ blocks
  App/        all hand-written firmware (see "Firmware architecture")
tools/sim/    host build of the maze code for the mms micromouse simulator
tests/        host unit tests for maze / floodfill code (plain C, gcc)
hardware/     KiCad 10 project (schematic, PCB, lib/ with custom symbols, footprints, 3D)
cad/          STEP exports from Onshape (wheel housing, motor mount, PCB outline)
docs/         notes, calibration logs
```

## Hardware

- **MCU:** STM32F411CEU6 on a WeAct-style "Black Pill" clone (sits on male headers).
  25 MHz HSE crystal, run at **100 MHz**. Has an FPU – `float` math is fine.
  Programming: ST-Link V2 over SWD (SWDIO/SWCLK/GND), or USB-C DFU (BOOT0 + NRST).
  **No usable user button** (the clone has only BOOT0 and NRST). The mouse is started by
  pressing reset.
- **Drive:** 4-wheel skid steer. One Pololu micro metal gearmotor per side with a Pololu
  magnetic encoder (12 counts per motor-shaft revolution, both edges of both channels).
  Each motor shaft has a 15-tooth pinion (module 0.5) driving 57-tooth gears on both
  wheels on that side. Wheels on each side turn together.
  - Gearbox ratio: **TODO – confirm from the parts list.**
  - Tire diameter: **TODO – measure** (≈32 mm expected).
  - Wheel axles at y = ±18 mm from the turning centre. Tire centres at x ≈ ±50 mm (track ≈ 100 mm).
  - Because it skid-steers, **encoders over-report rotation during turns.** Use the gyro
    for heading and the encoders for distance.
- **Motor drivers:** 2 × Pololu DRV8838 carriers in PH/EN mode. EN = PWM (speed),
  PH = direction, SLP pulled up on the carrier (always awake). Logic at 3.3 V.
  Each motor has its own 6 V regulator (Pololu S9V11E2F6).
- **Power:** 2S LiPo (7.4 V nominal, 8.4 V full). 5 V from a Pololu S7V8F5 (IR LEDs,
  HC-05, Black Pill 5V pin through a Schottky). 3.3 V from the Black Pill's onboard LDO.
  **There is no battery-voltage measurement in hardware** – firmware cannot detect a low
  battery.
- **IR wall sensors:** 3 sets – LEFT (looks straight left), FRONT (looks straight ahead),
  RIGHT (looks straight right). Each set is an SFH4545 IR LED switched low-side by a
  PN2222A (≈100 mA through 33 Ω from 5 V) and a TEFT4300 phototransistor into an ADC pin
  (4.7 kΩ to GND, powered from 3.3 V). Side sensors sit ≈40 mm ahead of the turning centre;
  the front sensor is at the nose (≈70 mm ahead).
  - **IR LEDs must only ever be pulsed** (≤ ~100 µs on). Never leave an emitter on.
  - Read sequence per sensor: ADC with LED off (ambient) → LED on → wait ~50 µs → ADC →
    LED off → value = on − off.
  - 4.7 kΩ source impedance: use a long ADC sampling time (≥ 84 cycles).
  - Readings are nonlinear (rise steeply near walls): convert to mm with a calibration table.
- **IMU:** Pololu LSM6DSO carrier on I2C1, 7-bit address **0x6B** (SA0 pulled high).
  WHO_AM_I (0x0F) = 0x6C. Gyro Z (OUTZ_L_G 0x26 / OUTZ_H_G 0x27) is used for heading.
  Verify register settings against the LSM6DSO datasheet. Calibrate gyro bias at startup
  while the mouse is stationary.
- **Bluetooth:** HC-05 (classic SPP serial) on USART1, **9600 baud 8N1** by default.
  Used for debug output and telemetry. `printf` is redirected to USART1.
- **Status LED:** PC13 (onboard, **active low**).

## Pin map (from the final schematic – do not change without checking the PCB)

| Function | Pin | Peripheral |
|---|---|---|
| Right motor speed (U1 EN) | PB6 | TIM4_CH1 PWM |
| Left motor speed (U2 EN) | PB7 | TIM4_CH2 PWM |
| Right motor direction (U1 PH) | PB12 | GPIO out |
| Left motor direction (U2 PH) | PB13 | GPIO out |
| Left encoder A / B (J2) | PA15 / PB3 | TIM2 encoder mode (32-bit) |
| Right encoder A / B (J1) | PB4 / PB5 | TIM3 encoder mode |
| IR emitter LEFT / FRONT / RIGHT | PA1 / PA2 / PA3 | GPIO out (high = on) |
| IR receiver LEFT / FRONT / RIGHT | PA4 / PA5 / PA6 | ADC1_IN4 / IN5 / IN6 |
| IMU SCL / SDA | PB8 / PB9 | I2C1, 400 kHz |
| IMU INT1 | PB10 | GPIO input / EXTI |
| HC-05 (MCU TX → HC-05 RXD) | PA9 | USART1_TX |
| HC-05 (HC-05 TXD → MCU RX) | PA10 | USART1_RX |
| Status LED | PC13 | GPIO out, active low |
| Control loop tick | – | TIM5, 1 kHz update interrupt |

Reserved: PA11/PA12 (USB), PA13/PA14 (SWD), PC14/PC15 (32 kHz crystal), PB2 (BOOT1).
Spare: PA0, PA7, PA8, PB0, PB1, PB14, PB15.
Motor and encoder direction signs are unknown until tested – keep invert flags in `config.h`.

## Firmware architecture

```
App/
  config.h            every tunable constant and hardware fact (units in the name)
  app.c/.h            top-level state machine
  hw/                 drivers – the ONLY code that touches HAL or pins
    motors, encoders, ir_sensors, imu, telemetry, led, storage
  control/            motion
    pid, profile, motion, control_loop
  maze/               pure C – NO HAL, NO hardware includes (also built for the simulator)
    maze, floodfill, planner
```

- **Timing:** `control_tick()` runs every 1 ms from the TIM5 interrupt: read sensors,
  encoders and gyro → step motion profiles → forward PID + rotation PID (+ wall-centering
  PD on straights) → set motor PWM. The main loop runs the state machine and floodfill.
  They communicate through a few `volatile` shared variables and flags (for example
  "cell boundary reached", "move complete"). Keep the interrupt short; no `printf` in it.
- **Motor mixing:** `left = forward + rotation`, `right = forward − rotation`.
- **Odometry:** cell position and heading are integers (x, y, N/E/S/W). Encoder distance
  is tracked within the current move and corrected at landmarks (front wall stop
  distance; wall-edge transitions at cell posts, accounting for the 40 mm sensor offset).
- **Turns:** start with stop-and-pivot 90° turns using a gyro-tracked rotation profile.
  Wall centering is disabled during turns. Smooth turns come later.
- **Maze:** walls stored per cell as N/E/S/W bits plus "known" bits. Floodfill (BFS from
  the goal) treats unknown walls as **open** while searching and **closed** for the fast
  run. Prefer straight moves on ties.
- **Run sequence:** reset → 2 s countdown (LED blink) + gyro bias calibration → search to
  centre → search back to start → save maze to flash → fast runs.
- **Storage:** maze saved to the last flash sector (sector 7, 0x08060000). Erasing takes
  seconds – only do it while stopped.

## Conventions

- C11, STM32 HAL. No dynamic memory allocation. Fixed-size arrays only.
- Units: mm, mm/s, mm/s², degrees and deg/s. Put the unit in constant names
  (`CELL_SIZE_MM`, `MAX_SPEED_MM_S`).
- Never edit generated CubeMX code outside USER CODE blocks. Never hand-edit the `.ioc`;
  if a peripheral setting is wrong, say which CubeMX setting to change.
- Do not invent hardware values. Unknown values stay as clearly marked `TODO` constants.
- Safety defaults: motors off at boot, PWM duty clamped (start at ≤ 40 %), IR emitters off
  except during a reading, stop motors if the control loop stops running.
