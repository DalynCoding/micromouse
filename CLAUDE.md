# Micromouse – project reference

Autonomous maze-solving robot for the **competition maze: 10 × 10 cells, 10 in (254 mm)
open corridors between walls, walls ≈0.35 in (8.89 mm) thick → cell pitch ≈262.9 mm**
(NOT the classic 16 × 16 / 180 mm maze). Goal = the 4 centre cells (4,4)–(5,5), start =
corner cell (0,0) facing north. Centred in a cell, every wall face is 127 mm from the
turning centre. This file is the source of truth for hardware facts and design decisions. If code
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
  **User button: KEY on PA0** (besides BOOT0 and NRST). PA0 is unused on the PCB, so KEY
  can serve as a start or mode button. **Measured (2026-11-21): KEY shorts PA0 to GND,
  no pull resistor on the board → internal pull-up, pressed = 0** (`BUTTON_PULL_UP`,
  `BUTTON_PRESSED_LEVEL 0` in `config.h`). KEY is the start button: the maze program
  and the motion test modes wait for a press-and-release after reset (flashing resets
  the MCU, so nothing drives off the bench).
- **Drive:** 4-wheel skid steer. One Pololu micro metal gearmotor per side with a Pololu
  magnetic encoder on the motor shaft (12 counts per motor-shaft revolution with 4x
  decoding: both edges of both channels). Each gearbox output shaft has a 15-tooth
  pinion (module 0.5) driving **56-tooth** gears on both wheels on that side. Wheels on
  each side turn together. **Measured drivetrain:**
  - Gearmotor: Pololu **30:1 HPCB 6 V** micro metal gearmotor, exact ratio **29.86:1**.
  - Tire diameter: **31 mm**.
  - Derived: 12 × 29.86 × 56/15 ≈ **1338 counts per wheel turn**, π × 31 / 1338 ≈
    **0.0728 mm per count**, ≈ **3611 counts per 262.9 mm cell**. `config.h` derives these
    at compile time; `DISTANCE_CAL` trims them after `TEST_MODE_DIST_CAL`.
  - Top speed: Pololu rates the gearbox output at about 1000 RPM at 6 V → 1000 × 15/56 ≈
    268 wheel RPM → about **430 mm/s no-load**. Real speeds must stay well below that.
  - Wheel axles at y = ±18 mm from the turning centre. Tire centres at x ≈ ±50 mm (track ≈ 100 mm).
  - Because it skid-steers, **encoders over-report rotation during turns.** Use the gyro
    for heading and the encoders for distance.
- **Motor drivers:** 2 × Pololu DRV8838 carriers in PH/EN mode. EN = PWM (speed),
  PH = direction, SLP pulled up on the carrier (always awake). Logic at 3.3 V.
  Each motor has its own 6 V regulator (Pololu S9V11E2F6). U1 = right motor, U2 = left.
  - **Orientation:** the carrier's underside labels read, by row: GND / VIN VCC /
    O2 EN / O1 PH / VM SLP. They must match the PCB silkscreen: **VCC on the VCC pad, and
    SLP and VM at the board's SLP/VM end.** A carrier mounted rotated 180° puts the
    board's 3.3 V on an OUT pin; it conducts through the chip to a pin sitting on GND
    and clamps the 3.3 V rail to ≈0.8 V.
- **Power:** 2S LiPo (7.4 V nominal, 8.4 V full). 5 V from a Pololu S7V8F5 (IR LEDs,
  HC-05, Black Pill 5V pin through a Schottky). 3.3 V from the Black Pill's onboard LDO.
  **There is no battery-voltage measurement in hardware** – firmware cannot detect a low
  battery.
  - **Battery connector BT1:** pin 1 (the **square pad**) is **+**. **Red must land on
    the square pad.** JST-PH 2-pin plugs have no standard polarity, so check every
    battery and pigtail. The board has **no reverse-polarity protection**: a reversed
    pack destroyed all three Pololu regulators and burned a +8 V trace during bring-up
    (repaired with new regulators and a wire jumper).
- **IR wall sensors:** 3 sets – LEFT (looks straight left), FRONT (looks straight ahead),
  RIGHT (looks straight right). Each set is an SFH4545 IR LED switched low-side by a
  2N2222-type NPN (fitted parts are generic "2N2222 / A331" TO-92; a loose part measured
  on the bench is **E-B-C**, left to right with the flat face toward you, which matches
  the footprint: pad 1 square = E = GND) with **22 Ω from 5 V (≈150 mA pulses)**, and a TEFT4300 phototransistor
  into an ADC pin (**1 kΩ** to GND (R3/R6/R9), powered from 3.3 V). The KiCad files
  still say 33 Ω (R2/R5/R8, ≈100 mA) and 4.7 kΩ: the board was changed to 22 Ω on
  2026-11-21 and to 1 kΩ receiver loads on 2026-11-27. Each LED/receiver pair has black
  heat shrink and a barrier between them (stops direct LED → receiver leakage).
  **Geometry (KiCad, turning centre = PCB (210, 170), the centre of the 75 mm-radius
  outline):** FRONT pads 70 mm ahead (board nose at 75 mm; tip ≈78 mm); LEFT/RIGHT pads
  ≈37–48 mm ahead (≈41 mm average) and ≈52 mm out from the centreline (tips ≈58 mm).
  - **IR LEDs must only ever be pulsed** (≤ ~100 µs on). Never leave an emitter on: at
    22 Ω a stuck emitter puts ≈150 mA through the LED (above its 100 mA DC rating) and
    ≈0.5 W into the resistor. Do not halt the MCU with the debugger while IR sampling
    runs (it could stop mid-pulse). Confirm the 150 mA pulse against the SFH4545
    datasheet's pulse-current rating.
  - Read sequence per sensor: ADC with LED off (ambient) → LED on → wait ~30 µs
    (`IR_LED_SETTLE_US`; the 1 kΩ load settles by ~20 µs) → ADC → LED off → value = on − off.
  - Keep a long ADC sampling time (≥ 84 cycles).
  - Readings are nonlinear: convert to mm with the per-sensor calibration tables in
    `ir_sensors.c`. Each sensor's reading **peaks at 15–20 mm and falls again closer
    in** (the LED spot leaves the receiver's view), so distances below the peak are
    ambiguous and read as the peak distance. Centred in a cell: sides 69 mm, front 49 mm
    – both past the peak.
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
| User button KEY (Black Pill) | PA0 | GPIO in (pull set in firmware) |
| Control loop tick | – | TIM5, 1 kHz update interrupt |

Reserved: PA11/PA12 (USB), PA13/PA14 (SWD), PC14/PC15 (32 kHz crystal), PB2 (BOOT1).
Spare: PA7, PA8, PB0, PB1, PB14, PB15 (PA0 is the Black Pill KEY button).
Motor and encoder direction signs are unknown until tested – keep invert flags in `config.h`.

## Board bring-up

1. **First power-up from a current-limited bench supply**, never a LiPo: 7.4 V with a
   **0.3–0.5 A** limit, fed **through the battery plug** (so the plug and pigtail
   polarity are tested too).
2. **Polarity check before using a LiPo:** with a multimeter, confirm that the pack's
   red lead lands on BT1 pin 1 (square pad) through the plug.
3. **Expected rail voltages:** 6.0 V and 6.0 V (motor regulators), 5.0 V (S7V8F5),
   ≈4.7 V on the Black Pill 5V pin (after the Schottky), 3.3 V.
4. **Expected idle current:** ≈0.01 A with no firmware running; ≈0.03–0.06 A with
   firmware and the HC-05.
5. **A rail stuck near 0.8 V means a part is backwards** (see the DRV8838 orientation
   note). Cut the power at once and inspect before trying again.
6. Then the firmware test modes in the order in the README.

Bring-up log: 2026-11-20 – rails 6.0 / 6.0 / 5.0 / 3.3 V correct from a 7.4 V bench
supply, Black Pill power LED on, idle 0.01 A. One DRV8838 carrier is removed (it was
mounted rotated 180°) until it is reinstalled or replaced, so only one motor driver
is fitted.
2026-11-21 – both DRV8838 carriers fitted. Firmware runs (LED, button and encoder tests
pass; KEY pressed = 0; right encoder inverted). PC13 toggles but the onboard LED does
not visibly blink – check the Black Pill LED with a meter on C13.
2026-11-21 – **U1 (right motor driver) is dead**, damaged by the earlier 180° mounting.
SLP read 0 V (carrier pull-up open; SLP–VCC open circuit, SLP–GND open). A 10 kΩ
SLP→VCC resistor brought SLP to 3.3 V, and the MCU drives PB6 (20 % PWM) and PB12
correctly (checked via SWD), but OUT1–OUT2 stays at 0 V. Replacement carrier ordered;
remove the 10 kΩ bodge when fitting it (the new carrier has its own pull-up).
2026-11-21 – left motor test passes after `MOTOR_LEFT_INVERT = 1` (≈67 mm/s at 20 % duty,
wheels up → `FWD_FF_PER_MM_S` ≈ 0.003). IR test: ambient reads, but on−off stays ≈0 on
all three sensors. Checked OK: PA1–PA3 outputs, ADC 84-cycle sampling, DWT delay (via
SWD); +5 V at the 22 Ω emitter resistors; SFH4545 orientation (diode test ≈1.1 V); TEFT4300
receivers respond to a TV remote. Transistors are generic "2N2222 / A331" TO-92 (the
footprint expects PN2222A E-B-C; pinout not yet confirmed). `TEST_MODE_IR_DIAG` added
(one emitter at a time, 80 µs every 1 ms, prints off/on ADC) – not yet run.
2026-11-21 – **Black Pill damaged: partial short on its 5V line.** First noticed when a
LiPo was plugged in (hot-plugged, no switch): the Black Pill got hot. On the bench supply
the board drew 0.17 A (0.14 A without the HC-05; expected ≈0.01–0.05 A), 3.3 V sagged to
3.05 V, the area by the USB-C connector got very hot, and holding NRST did not change it
(hardware, not firmware). Removing U1 did not change it. A brown scorch mark sits on the
Black Pill next to its 5V pin by the USB-C. Power off: 5V–GND ≈30 Ω, 3V3–GND ≈167 Ω
(probably the same leak seen backwards through the LDO). Flash erased via SWD.
Likely causes, not confirmed: LiPo hot-plug transient (C1 100 µF on +8V softens it),
latent damage from the 2026-11-20 3.3 V clamp event (the LDO by the USB-C drove into a
near-short), or heat-gun exposure while shrinking IR tubing. U1 is not on the 5V net,
so it could not feed this spot directly. Plan: replace the Black Pill (fit female header
sockets), and **check that the S7V8F5 output is 5.0 V before fitting the new one**.
Lessons: power off before plugging anything (HC-05, battery); add a power switch;
measure supply current at every test step; next PCB revision: reverse-polarity
protection and a power switch.
2026-11-25 – new Black Pill and new DRV8838 (U1) fitted; 10 kΩ bodge removed. Rails OK
(S7V8F5 out 5.2 V, Black Pill 5V pin 4.9 V), supply current 0.05 A with everything
plugged in. **Both motors pass** (`TEST_MODE_MOTORS`, BOTH, wheels up): all four phases
`encoder sign OK`, no cross-talk between sides; LEFT ≈58–61 mm/s, RIGHT ≈49 mm/s at
20 % duty (ff estimates 0.0035 / 0.0041). `MOTOR_RIGHT_INVERT = 0` confirmed visually.
IR transistor pinout: a loose "2N2222" was measured on the bench – diode test shows NPN
with the base in the middle, outer legs OL both ways; gain test (5 V, 1 kΩ to the right
leg, 63 kΩ to the base, meter from the left leg to GND) read 5 mA, which is only
possible forward-active → **E-B-C**, matching the footprint (Q3/Q5/Q7 on F.Cu, pad 1
square = E = GND, flat edge of the silkscreen on the pad 1-2-3 viewing side). Still to
confirm: that part came from the same bag, and the installed parts pass the in-circuit
checks. (Later the same day: ruled out – see below.)
`TEST_MODE_IR_DIAG` locked to RIGHT (`IR_DIAG_ONLY` in hw_test.c): PA3 really goes
high during pulses (pin level read via SWD, ≈10 % of samples, matching the register).
In circuit on the RIGHT stage: base ≈70 mV average (drive arrives and the base junction
conducts), but ≈0 V across the 22 Ω resistor and no glow on a phone camera, so no
collector current. Power off, diode mode between the RIGHT transistor's outer pads
reads 0.5–0.7 V one way, which a healthy, correctly seated NPN cannot give. Suspects:
the installed RIGHT transistor is damaged, or an emitter/collector joint is bad.
**Root cause found: the IR LEDs (SFH4545) were soldered in backwards** – on a re-check
the diode test showed reverse orientation (the 2026-11-21 "≈1.1 V, OK" note was
mistaken). With the RIGHT LED flipped (short leg / flat edge into the **square pad =
cathode**, toward the transistor collector), the RIGHT sensor works in
`TEST_MODE_IR_DIAG`. The transistors were never the problem (orientation ruled out).
LEFT and FRONT LEDs to be flipped the same way. (A continuity reading of R7 as open
did not stop the sensor working – most likely the meter range or probe contact;
re-measure R1/R4/R7 on a high range if in doubt.)
2026-11-25/26 – all three IR sensors respond (LEDs flipped, re-aimed and hot-glued).
`IR_LED_SETTLE_US` raised 50 → 80 µs. **The receivers saturate:** raw ≈3900 (the
TEFT4300 into 4.7 kΩ tops out near 3.15 V) from 10 mm to ~100 mm, so there is no
distance resolution where it matters. A settle-time sweep (`TEST_MODE_IR_SWEEP`, 10–80 µs)
showed 20 and 50 mm saturated even at 10 µs; shorter settle only helps at ≥100 mm, so
timing cannot fix it. With the robot held in the air the "no wall" reading is still
≈500–2400 and grows with settle time → light leaks directly from each LED into its
receiver (crosstalk), not table reflections. Fix needed in hardware: block the leak
(black heat shrink over the full body of each LED and receiver, clear hot glue must not
bridge them, a barrier between them) and cut the gain (receiver loads R3/R6/R9 4.7 kΩ →
≈1 kΩ, and/or LED resistors 22 Ω → 47–68 Ω), then recalibrate.
2026-11-26 – **IMU I2C bus lock-up seen:** ~39 s into a test the bus glitched (BERR,
BUSY latched); every 1 ms tick then waited HAL's 25 ms busy timeout, the tick rate fell
to 38/s, the main loop starved (no Bluetooth output, LED frozen). Firmware hardened:
`imu_update()` skips the transfer when BUSY is set and marks the IMU lost after
`IMU_MAX_CONSECUTIVE_ERRORS`; `imu_service()` (main loop) clears the bus (9 SCL clocks +
STOP, I2C re-init) and reconfigures the gyro every `IMU_RECOVERY_INTERVAL_MS`; MOTION mode
faults if the IMU is lost; `CONTROL_OVERRUN_LIMIT` ticks over `CONTROL_OVERRUN_US` latch a
"control tick overrun" fault; faults and IMU loss/recovery print over Bluetooth in test
modes. If it recurs, check the IMU carrier's wiring and joints.
2026-11-26 – **gyro passes** (`TEST_MODE_GYRO`): 90° CCW by hand reads +90, so
`IMU_GYRO_Z_INVERT = 0` is confirmed; still readings steady. Next session: IR hardware
fix (crosstalk + receiver gain), then IR calibration, `TEST_MODE_DIST_CAL`,
`MOUSE_BACK_TO_CENTER_MM`, motion tuning.
2026-11-27 – **IR fixed and calibrated.** RIGHT first: barrier + black heat shrink +
receiver load 4.7 kΩ → 1 kΩ; no-wall reading fell from ≈780–1500 to 1–7, nothing pins at
the top, and readings settle by 20–30 µs (`IR_LED_SETTLE_US` 80 → 30). Same change made on
LEFT and FRONT; 22 Ω LED resistors kept (47 Ω not needed). Calibration (`TEST_MODE_IR`,
flat wall, distance from the sensor tips, raw on − off):

| mm | 10 | 15 | 20 | 30 | 40 | 50 | 60 | 80 | 100 | 120 | 150 | 180 | open |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| LEFT | 1168 | 2280 | 2480 | 1920 | 1330 | 910 | 655 | 397 | 260 | 169 | 79 | 34 | 0 |
| FRONT | 1120 | 1920 | 2500 | 1990 | 1415 | 995 | 750 | 469 | 310 | 230 | 146 | 86 | 0 |
| RIGHT | 3065 | 3346 | 3260 | 2540 | 1695 | 1150 | 880 | 533 | 361 | 274 | 174 | 117 | 0 |

Per-sensor tables now in `ir_sensors.c` (starting at each peak). Centred in a real
10 in cell: L 536 (69 mm), F 1032 (49 mm), R 717 (69 mm) → `SIDE_WALL_NOMINAL_MM = 69`,
`FRONT_WALL_CENTERED_MM = 49`. Wall present: side < 120 mm, front < 170 mm. Maze geometry
set to the competition maze (10 × 10, 262.9 mm pitch); walls are read
`WALL_SENSE_PAST_BOUNDARY_MM` (40 mm) after entering a cell so the front sensor is
≈140 mm from the far wall. The ST-Link connection is intermittent (SWD leads loose):
fix the leads before motion tuning.
2026-11-27 – **distance calibrated, forward and turn motion tuned** (floor, LiPo – the
bench supply's current limit stops the motors under load, so all driving tests run on
the battery). `DISTANCE_CAL = 1.018` (5-cell `TEST_MODE_DIST_CAL`, real 1340 mm vs
reported 1337 mm with a previous 1.016 trim; an earlier run was cut short by the fixed
10 s move timeout, now 2 × planned time + 5 s). `MOUSE_BACK_TO_CENTER_MM = 75` confirmed.
Measured on the floor: forward duty ≈ 0.09 static + 0.0018 per mm/s (one value 0.0038
ran 27 mm ahead), pivot static friction ≈0.12–0.2 duty, pivots slide the mouse a few mm.
Gains now: forward Kp 0.008 / Ki 0.04 / Kd 0.0001, rotation Kp 0.015 / Ki 0.08 /
Kd 0.0002, rotation ff 0.12 static + 0.0021 per deg/s, turns 180 deg/s at 1000 deg/s²
(360 deg/s needs more than `MOTOR_MAX_DUTY` 0.6). The forward loop is capped at
±0.08 duty and its integral held during pivots, and re-based after each turn.
`TEST_MODE_MOTION_FORWARD` (1 cell at 100 mm/s): tracks within 3 mm, stops ≈2 mm long.
`TEST_MODE_MOTION_TURN` (4 × 90° right): overshoot ≈3° per turn, settles within 1°, ends
at 359.7° (turn targets are absolute, so errors do not add up). Both tests wait for KEY
and print a 10 ms recording (`motion_record_*`). **Right motor wires were loose at the
motor itself** – pivots popped the connection open mid-turn (no counts, no drive);
re-soldered, motor test passes (≈57 mm/s both ways). Next: wall centring
(`WALL_CENTER_KP_DEG_PER_MM`), then raise speeds (real no-load top speed ≈250–330 mm/s,
below `SEARCH_SPEED_MM_S`).
2026-11-27 (evening) – **wall centring on, first maze runs: two clean searches to the goal.**
Centring (`WALL_CENTER_KP_DEG_PER_MM 0.3`, `TEST_MODE_WALL_CENTER`) pulls a 21–26 mm
offset in within ~0.5 s at 100 mm/s. The styrofoam practice maze has gaps at every cell
joint; side readings swing 30–50 mm there, so a reading is only used when it is near
nominal and steady (`WALL_CENTER_MAX_OFFSET_MM`, `_EDGE_MM`, `_HOLDOFF_MM`), the last
offset is held through gaps (`WALL_CENTER_GAP_HOLD_MM`) and a slow heading trim
(`WALL_HEADING_TRIM_PER_S`) lines the gyro up with the walls. Maze program: starts on KEY,
`APP_STOP_AT_GOAL 1`, search 150 mm/s; prints a per-cell trace (`cell x,y H walls LFR …`),
the maze map, and after an error the last 8 s of motion (ring recorder). Search
re-reads the walls after every turn; a forward move that stops at a front wall ends on
the front sensor (`motion_end_at_front_wall`); `MOTION_FRONT_GUARD_MM` faults before
hitting a wall. Run 1 (no front-wall stop) lost its position after pushing into walls;
run 2 tripped the guard at (0,2) – the front wall came ~30 mm early (practice maze not
to the nominal pitch); runs 3–4 searched (0,0) → (4,4) identically, maps consistent
with the real maze. Gyro bias ≈ −3.9 dps, steady between runs. Seen in the traces: front
readings at the sense point range 99–170 mm (nominal ~140) because the practice cells
vary, so a front wall near 170 mm can be missed on the move (re-sense after the turn
fixed the one at (5,2)); corridor width varies (L+R 119–157 mm). Next: consider
`WALL_SENSE_PAST_BOUNDARY_MM` 40 → ~60 (front ~120 mm at the sense point), then the full
sequence (`APP_STOP_AT_GOAL 0`).
2026-11-28 – **speed doubled; search to the goal and back at 300 mm/s; fast runs at
340 mm/s not yet completed.** Walls are now read 60 mm into a cell (front wall ~120 mm,
read 85–154 mm in the practice maze, well inside the 170 mm limit). `MOTOR_MAX_DUTY`
0.6 → 0.9; search 300 mm/s at 1500 mm/s², turns 300 deg/s at 2000 deg/s². Recorded
tests: at 300 mm/s the old feed-forward lagged 11 mm and overshot the stop by 7.7 mm;
refit to 0.08 + 0.0022 × v plus acceleration feed-forward (`FWD_ACCEL_FF_PER_MM_S2`
0.00008, `ROT_ACCEL_FF_PER_DEG_S2` 0.00006) → within 0.6 mm, stops ~2 mm short. 4 × 90°
at 300 deg/s: overshoot ≤ 0.7°, 0.44 s per pivot, peak duty 0.89 (≈ the limit). 340 mm/s
(fast runs, 800 mm/s²): cruise duty 0.80, tracks within 1.3 mm. Search to the goal and
back: identical route to the 150 mm/s runs, "shortest path proven". Fast-run straights
now end on the front sensor too (checked `FAST_FRONT_CHECK_PAST_BOUNDARY_MM` 20 mm into
the last cell: braking from 340 mm/s takes ~72 mm). Steering now has priority in the
motor mixing (forward is cut so forward + rotation stays under `MOTOR_MAX_DUTY`).
Failures: fast run 1 – the left side lost drive (rotation output at the limit, heading
still ran off 40° into a wall); **a wheel was found unscrewed**. Next full run – the
search back failed at (5,0): from row 1 on, the mouse ran 25–35 mm toward its left wall
in both directions with centring pinned at its 5° cap; the heading trim had moved the
gyro target 10° and the mismatch was ~15° (gyro drift, or the loose wheel making the
mouse crab). The trim now also runs while the offset is capped, and the trace prints
the trim per cell (`trim x.x`). The wheel came loose again – thread-locker on all
wheel nuts. If the trim still drifts by more than a few degrees, check gyro drift with
`TEST_MODE_GYRO` on a warm board (still for 2 min).
2026-11-28 (later) – **smooth turns in the fast runs; full sequence completes.** Bugs fixed:
re-enabling motion (after the flash save) snapped the heading target to plain
multiples of 90° and dropped a 15.6° wall trim, so fast run 1 turned into a wall – the
snap now keeps the trim; the gyro bias is re-measured (heading kept) before each fast
run – it stays within ~20 mdps, so the drift is **not** a bias change. Moves that stop at
a front wall now re-aim on every front reading < 150 mm (`FRONT_TRACK_MAX_MM`, no more
creep after the stop; alignment ignores < 3 mm); a first version never braked when the
wall was closer than the braking distance (end re-pushed out each reading) – fixed.
**Gyro:** `TEST_MODE_GYRO_SCALE` (12 × 90° each way) came up ~4° short both ways →
`IMU_GYRO_SCALE_CAL 0.9963`. The wall trim still grows ~0.13° per cell driven (+ a bit
per turn) while the stationary bias does not change → a motion-induced gyro drift
(vibration or motor noise); the trim absorbs it while walls are visible. Untested idea:
measure the gyro with the motors running wheels-up. **Smooth turns** (`FAST_SMOOTH_TURNS
1`): segment runs (`motion_run_segments`) chain straights and 90° turns in the control
tick at speed; straights 340 mm/s braking to `SMOOTH_TURN_SPEED_MM_S` 240, turn 120 deg/s
at 1000 deg/s², starting 129 mm before the corner-cell centre (computed at start-up) +
`SMOOTH_TURN_ENTRY_TRIM_MM` 14 (the 240 mm/s test exited 14 mm on the inside). 240 mm/s
is about the limit: outer wheels run ~1.4× the centre speed in a half-cell turn (duty hit
0.9 at the turn start). `TEST_MODE_SMOOTH_TURN` (L corridor): heading within 2.4°, stop
within 1.5 mm. Times (practice maze): search to goal 72.1 s, back 29.7 s, **fast run with
smooth turns 20.3 s** (22 cells). No position correction inside a segment run yet – next:
wall-end (post) landmarks before turns, an S-bend test, per-turn trace in fast runs.
2026-11-29 – **report tooling.** `CTRL_VARIANT` (`config.h`): test-only controller variants
for the before/after comparison – `CTRL_TUNED` (default; controller machine code verified
identical to before), `CTRL_PID_NO_FF`, `CTRL_P_FF`, `CTRL_P_ONLY` (looser tracking-fault
limits in variant builds; the maze program refuses to run unless tuned). Every test prints
`controller: …`. `tools/bench/flash_test.sh <variant> <test>` builds + flashes one test
and restores `config.h`; `docs/results/RUNBOOK.md` is the bench procedure;
`tools/plots/make_plots.py` turns `docs/results/logs/*.txt` into metrics and figures
(F1–F6); `docs/results/RESULTS.md` holds the tuning history and control structure.
2026-11-29 – **controller comparison measured** (one `TEST_MODE_CTRL_COMPARE` session:
`CTRL_RUNTIME` build, one KEY press per test, ST-Link connected only to flash). Forward,
2 cells at 300 mm/s – max / RMS error, stop error: tuned 3.2 / 1.7 / −1.6 mm; PID no FF
66.4 / 58.6 / +7.0 mm (integral windup); P + FF 2.1 / 1.7 / −0.5 mm; P only
89.7 / 78.1 / −12.1 mm (static friction predicts ≈11 mm). Turns, 4 × 90° at 300 deg/s –
overshoot / final error: tuned 0.4° / +0.35°; PID no FF 3.9° / +3.8°; P + FF 2.1° / +2.1°
(stuck: P can't beat pivot friction below ~8° of error); P only 0 / −7.8°. Wall centring
from −18.5 mm: inside ±3 mm after 165 mm, −0.8 mm at the end. Logs, metrics and figures in
`docs/results/`.

## Firmware architecture

```
App/
  config.h            every tunable constant and hardware fact (units in the name)
  app.c/.h            top-level state machine
  hw/                 drivers – the ONLY code that touches HAL or pins
    board, motors, encoders, ir_sensors, imu, telemetry, led, button, storage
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
- **Run sequence:** reset → press and release KEY → 2 s countdown (LED blink) + gyro bias
  calibration → search to centre → search back to start → save maze to flash → fast runs.
  `APP_RUN_UNTIL` (`APP_UNTIL_GOAL` / `_START` / `_DONE`) stops after the first search,
  after the search back + save, or runs everything; it prints the maze map when it stops.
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
