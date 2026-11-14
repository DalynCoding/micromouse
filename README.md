# Micromouse

An autonomous maze-solving robot for the classic micromouse maze (16 × 16 cells, 180 mm
pitch). It maps the maze with a floodfill search from the start corner to the four
centre cells, saves the map to flash, then makes fast runs along the shortest proven path.

- **MCU:** STM32F411CEU6 "Black Pill" at 100 MHz (HAL, STM32CubeIDE)
- **Drive:** 4-wheel skid steer, two Pololu micro metal gearmotors with magnetic
  encoders, DRV8838 drivers
- **Sensors:** 3 pulsed IR wall sensors (left, front, right), LSM6DSO gyro for heading
- **Debug:** HC-05 Bluetooth serial (9600 baud), status LED on PC13

`CLAUDE.md` is the reference for hardware facts, the pin map and design decisions.

## Folder layout

```
firmware/        STM32CubeIDE project (CubeMX-generated; see docs/cubemx-setup.md)
  App/           all hand-written firmware
    config.h     every tunable constant and hardware fact (TODOs marked)
    app.c        run state machine;  hw_test.c  hardware test modes
    hw/          drivers - the only code that touches HAL / pins
    control/     pid, trapezoidal profile, motion (moves + turns), 1 kHz control loop
    maze/        pure C maze map, floodfill, planner (also used by tests and the sim)
tests/           host unit tests for maze/floodfill/planner and profile/pid (gcc, make)
tools/sim/       runs App/maze in the mms simulator (+ headless mock)
hardware/        KiCad project, custom symbols/footprints, vendor 3D models
cad/             STEP exports from Onshape
docs/            setup notes, calibration logs
```

## Status

- Done and tested on the host: maze map, floodfill, planner, the search / fast-run
  logic (unit tests + simulator), velocity profile and PID.
- Written, not yet run on hardware: all drivers, the control loop, motion, the app
  state machine and the hardware test modes.
- The CubeMX project is in `firmware/`, with the `main.c` hooks and `App/` in the
  build. It compiles with 0 errors / 0 warnings. A few CubeMX settings still differ
  from [docs/cubemx-setup.md](docs/cubemx-setup.md); see "Known CubeMX fixes" there
  (the USART1 interrupt one is required for any Bluetooth output).
- **Needs measuring:** gearbox ratio, tire diameter, start-position offset, motor /
  encoder / gyro direction signs, IR calibration tables and thresholds, PID gains.
  All of these are marked `TODO` in `firmware/App/config.h`. The maze program refuses to
  move until the hardware TODOs are filled in, but the hardware test modes work without
  them.

## Building

### Firmware

1. *File → Open Projects from File System…* → `firmware/` (the `.cproject` already
   compiles `App/`; setup details in [docs/cubemx-setup.md](docs/cubemx-setup.md)).
2. In STM32CubeIDE: *Project → Build Project* (or `Ctrl+B`). The output is
   `firmware/Debug/firmware.elf`.

Headless build, if you prefer the command line:

```bash
/opt/st/stm32cubeide_2.2.0/stm32cubeide --launcher.suppressErrors -nosplash \
  -application org.eclipse.cdt.managedbuilder.core.headlessbuild \
  -data /tmp/cubeide-ws -import firmware -build firmware/Debug
```

### Host unit tests

```bash
make -C tests            # builds with -Werror + ASan/UBSan and runs everything
```

### Simulator

```bash
make -C tools/sim        # then load it in mms, see tools/sim/README.md
make -C tools/sim check  # headless run against random mazes
```

## Flashing

### ST-Link V2 (SWD)

Wire SWDIO, SWCLK, GND (and 3.3 V for sensing only if the robot is not powered).

- **CubeIDE:** *Run → Debug As → STM32 C/C++ Application* (first time: pick ST-LINK GDB
  server). After that, the green Run button flashes and resets.
- **Command line** (STM32CubeProgrammer):
  ```bash
  STM32_Programmer_CLI -c port=SWD -w firmware/Debug/firmware.elf -v -rst
  ```
  or with the open-source stlink tools (`sudo apt install stlink-tools`):
  ```bash
  arm-none-eabi-objcopy -O binary firmware/Debug/firmware.elf firmware.bin
  st-flash --reset write firmware.bin 0x08000000
  ```

### USB-C DFU (no ST-Link)

1. Connect USB-C. Hold **BOOT0**, tap **NRST**, release **BOOT0**. `lsusb` should show
   `0483:df11 STMicroelectronics STM Device in DFU Mode`. On some Black Pill clones this
   takes a couple of tries.
2. Flash:
   ```bash
   sudo apt install dfu-util
   arm-none-eabi-objcopy -O binary firmware/Debug/firmware.elf firmware.bin
   dfu-util -a 0 -s 0x08000000:leave -D firmware.bin
   ```
   (or `STM32_Programmer_CLI -c port=usb1 -w firmware/Debug/firmware.elf -v -rst`)
3. If it does not start, press NRST.

## Bluetooth output (HC-05) on Ubuntu

The HC-05 shows up as `HC-05`. The default PIN is `1234` (some modules use `0000`).

```bash
bluetoothctl
  power on
  agent on
  scan on                  # wait for "HC-05" and note its address, e.g. 98:D3:31:F5:12:34
  scan off
  pair 98:D3:31:F5:12:34   # enter the PIN
  trust 98:D3:31:F5:12:34
  exit

sudo rfcomm bind 0 98:D3:31:F5:12:34 1     # creates /dev/rfcomm0 (SPP channel 1)
picocom -b 9600 /dev/rfcomm0               # or: screen /dev/rfcomm0 9600
# exit picocom: Ctrl-A Ctrl-X
sudo rfcomm release 0                      # when finished
```

If `/dev/rfcomm0` needs root, add yourself to the `dialout` group
(`sudo usermod -aG dialout $USER`, then log out and back in). The HC-05 LED blinks fast
when unpaired and slowly (double blink) when connected.

## First hardware tests (in this order)

Set `TEST_MODE` in `firmware/App/config.h`, build, flash, press reset and watch the
Bluetooth output. Every test streams results at 10 Hz or less.

| # | `TEST_MODE` | What to do | Pass when |
|---|---|---|---|
| 1 | `TEST_MODE_LED` | Just power it. | LED blinks at 1 Hz; `alive 1`, `alive 2`, … every second; `max_tick` well below 1000 µs; first line says `imu ok (WHO_AM_I 0x6C)`. |
| 2 | `TEST_MODE_ENCODERS` | Motors are off. Roll the robot forward by hand. | Both counts go **up**. Otherwise flip `ENCODER_LEFT/RIGHT_INVERT`. One wheel turn ≈ 12 × gear ratio × 57/15 counts. |
| 3 | `TEST_MODE_MOTORS` | **Wheels off the ground.** Runs left fwd/rev, then right fwd/rev at 15 % duty, repeating. | During "LEFT fwd" the left wheels spin forward (else flip `MOTOR_LEFT_INVERT`) and the left count rises. Same for the right. |
| 4 | `TEST_MODE_IR` | Hold a maze wall at different distances from each sensor. | Raw values rise as the wall gets closer, ambient stays low. Record readings to fill in thresholds and calibration tables. |
| 5 | `TEST_MODE_GYRO` | Keep still for 1.5 s, then turn the robot 90° left by hand. | Bias is printed; heading reads about **+90** (else flip `IMU_GYRO_Z_INVERT`); drift is small when still. |
| 6 | `TEST_MODE_MOTION_TURN` / `_FORWARD` | Needs all hardware TODOs filled in. Robot on the floor. | Four right pivots end near 0° error; one cell forward travels 180 mm. Then tune the PID gains. |

Then set `TEST_MODE_NONE` for the full run: reset → 2 s countdown with fast LED blink
(keep the robot still: gyro calibration) → search → return → save → fast runs.
A fast-blinking LED (10 Hz) after that means an error; the reason is printed over
Bluetooth.
