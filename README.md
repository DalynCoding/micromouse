# Micromouse

An autonomous maze-solving robot for a 10 × 10 competition maze (10 in corridors,
≈0.35 in walls, ≈262.9 mm cell pitch). It maps the maze with a floodfill search from the start corner to the four
centre cells, saves the map to flash, then makes fast runs along the shortest proven path.

- **MCU:** STM32F411CEU6 "Black Pill" at 100 MHz (HAL, STM32CubeIDE)
- **Drive:** 4-wheel skid steer, two Pololu micro metal gearmotors with magnetic
  encoders, DRV8838 drivers
- **Sensors:** 3 pulsed IR wall sensors (left, front, right), LSM6DSO gyro for heading
- **Debug:** HC-05 Bluetooth serial (9600 baud), status LED on PC13

`CLAUDE.md` is the reference for hardware facts, the pin map and design decisions.

## Demo video

[![Micromouse demo video](https://img.youtube.com/vi/SvjheBqgeXk/hqdefault.jpg)](https://youtube.com/shorts/SvjheBqgeXk?si=-4ymN-cklw7yJPUr)

▶ **[Watch the micromouse solving the maze (YouTube)](https://youtube.com/shorts/SvjheBqgeXk?si=-4ymN-cklw7yJPUr)**

## Results

Controller tuning and test results (ENGR 3540): [docs/results/RESULTS.md](docs/results/RESULTS.md):
- tuning history and method
- control structure
- a controller comparison (tuned PID + feed-forward vs. PID without feed-forward, P + FF and P only)
- wall centring
- maze run times

The bench procedure is in [docs/results/RUNBOOK.md](docs/results/RUNBOOK.md). The figures
come from `tools/plots/make_plots.py`.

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
tools/bench/     flash_test.sh - build + flash one controller-comparison test
tools/plots/     make_plots.py - metrics and figures from the bench logs
hardware/        KiCad project, custom symbols/footprints, vendor 3D models
cad/             STEP exports from Onshape
docs/            setup notes, calibration logs
  results/       RESULTS.md, RUNBOOK.md, logs/, metrics, figures
```

## Status

- Done and tested on the host: maze map, floodfill, planner, the search / fast-run
  logic (unit tests + simulator), velocity profile and PID.
- Robot assembled; power rails verified on the bench (see *Board bring-up* in
  `CLAUDE.md`). The Black Pill and the right DRV8838 were replaced on 2026-11-25.
- Hardware tests passed: LED/Bluetooth, KEY button, both encoders, both motors (all
  direction signs set), gyro (sign confirmed, CCW = positive).
- IR sensors fixed (barriers, heat shrink, 1 kΩ receiver loads) and calibrated on
  2026-11-27: per-sensor distance tables, wall thresholds, centred-in-cell readings.
- Distance calibrated and closed-loop motion tuned on 2026-11-27: 1-cell forward move
  within 3 mm, 90° pivots within 1° (see the log in `CLAUDE.md`).
- Wall centring and the maze program run on hardware (2026-11-27/28): search to the
  goal and back at 300 mm/s with the shortest path proven, then fast runs at 340 mm/s
  with smooth 240 mm/s turns (20.3 s for 22 cells in the practice maze; see the log in
  `CLAUDE.md`).
- The CubeMX project is in `firmware/`, with the `main.c` hooks and `App/` in the
  build. Its settings match [docs/cubemx-setup.md](docs/cubemx-setup.md) and it
  compiles with 0 errors / 0 warnings.
- **Measured:** drivetrain (29.86:1 gearbox, 15 → 56 tooth gears, 31 mm tires: 1338
  counts per wheel turn, 0.0728 mm per count, ~430 mm/s no-load top speed).
- **Still to do:** position landmarks (wall ends) inside fast runs; the motion-induced
  gyro drift (absorbed by the wall trim for now).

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

Start with the power check in *Board bring-up* in `CLAUDE.md` (current-limited bench
supply, rail voltages, idle current). Then set `TEST_MODE` in
`firmware/App/config.h`, build, flash, press reset and watch the Bluetooth output.
Every mode first drives the IR emitters (PA1–PA3) low and the motors off. Tests
stream results at 10 Hz or less. Keep using the bench supply until step 10.

| # | `TEST_MODE` | What to do | Pass when |
|---|---|---|---|
| 1 | *(power check)* | Bench supply 7.4 V, 0.3–0.5 A limit, through the battery plug. | Rails 6.0 / 6.0 / 5.0 / ≈4.7 (Black Pill 5V) / 3.3 V; ≈0.01 A without firmware. |
| 2 | `TEST_MODE_LED` | Just power it. | LED blinks at 1 Hz; `alive 1`, `alive 2`, … every second; `max_tick` well below 1000 µs; first line says `imu ok (WHO_AM_I 0x6C)`. Supply current ≈0.03–0.06 A. |
| 3 | `TEST_MODE_BUTTON` | Wait for the idle-level report, then press and release KEY a few times. | Every press and release prints one `PA0 -> …` line and the LED follows the button. Write the level that means "pressed" into `BUTTON_PRESSED_LEVEL`. |
| 4 | `TEST_MODE_ENCODERS` | Motors are off. **Turn one wheel exactly one revolution forward by hand.** | It should read about **1338 counts** and **1.00 turns**, and forward should be **positive**. Otherwise flip `ENCODER_LEFT/RIGHT_INVERT`. Check both sides. |
| 5 | `TEST_MODE_MOTORS`, one side | **Wheels off the ground.** Set `MOTOR_TEST_SIDE` to the side whose driver is fitted (U1 = `RIGHT`, U2 = `LEFT`). Runs fwd then rev at `MOTOR_TEST_DUTY` (20 %), 2 s each, repeating. | The wheels spin forward during `fwd`, counts and mm/s stream, and each phase ends with `encoder sign OK`. On `MISMATCH`, flip the flag it names. Note the `ff estimate` for `FWD_FF_PER_MM_S`. |
| 6 | `TEST_MODE_IR` | Hold a maze wall at different distances from each sensor. | Raw values rise as the wall gets closer, ambient stays low. Record readings to fill in thresholds and calibration tables. |
| 7 | `TEST_MODE_GYRO` | Keep still for 1.5 s, then turn the robot 90° left by hand. | Bias is printed; heading reads about **+90** (else flip `IMU_GYRO_Z_INVERT`); drift is small when still. |
| 8 | *(hardware)* | Reinstall or replace the second DRV8838, **checking its orientation** (CLAUDE.md), then repeat the power check. | Rails correct, no rail near 0.8 V. |
| 9 | `TEST_MODE_MOTORS`, `BOTH` | Wheels off the ground. | Both sides pass as in step 5, and no `WARNING: … encoder moved` (that means swapped cables). |
| 10 | `TEST_MODE_DIST_CAL` | Robot on a flat floor, mark the start. Set `FWD_FF_PER_MM_S` and raise `MOTOR_MAX_DUTY` first if the test prints warnings. Press KEY, then keep still during the countdown; it drives `DIST_CAL_CELLS` (5 = 1314 mm) at 100 mm/s using encoder distance and gyro heading only. | Prints the distance it thinks it travelled. **Measure the real distance; `DISTANCE_CAL` = real ÷ reported** (multiply the current value if it is not 1.0). Repeat until they agree within a few mm. |
| 11 | *(power)* | Switch to the LiPo: **check that red lands on the square pad (BT1 pin 1) first.** The board has no reverse-polarity protection. | Same behaviour as on the bench supply. Driving on the floor needs the LiPo: the bench supply's current limit stops the motors. |

After that: `TEST_MODE_MOTION_FORWARD` (1 cell) and `TEST_MODE_MOTION_TURN` (4 × 90°
right) on the floor to tune the PID gains. Both wait for a KEY press and print a 10 ms
recording of setpoint, position and duty after the move. Then wall centring,
then set `TEST_MODE_NONE` for the full run: reset → press and release KEY → 2 s countdown
with fast LED blink (keep the robot still: gyro calibration) → search → return → save →
fast runs. `APP_RUN_UNTIL` stops after the first search (`APP_UNTIL_GOAL`), after the
search back + save (`APP_UNTIL_START`) or runs everything (`APP_UNTIL_DONE`); the maze
map is printed when it stops (also after an error).
A fast-blinking LED (10 Hz) after that means an error; the reason is printed over
Bluetooth.
