# Results – feedback control of the micromouse

ENGR 3540 report and poster material. Dalyn Wachala.

> **Status:** sections 3–5 are complete: they come from the dated bring-up log in
> `CLAUDE.md` and from recordings made during tuning. The controller-comparison numbers
> in sections 1–2 are filled in from `metrics.md` after the bench runs in
> `RUNBOOK.md`. Until then, their text says what each figure is designed to show, and
> marks where the measured value goes.

---

## 1. Measured metrics (controller comparison)

<!-- After the runs: python3 tools/plots/make_plots.py, then copy the tables from
     docs/results/metrics.md here (they are regenerated on every run). -->

*Pending bench runs. The tables come from `docs/results/metrics.md`.*

**Test conditions:**
- Practice maze and floor, 2S LiPo.
- Forward test: 2 cells (525.8 mm) at 300 mm/s with 1500 mm/s².
- Turn test: 4 × 90° right pivots at 300 deg/s with 2000 deg/s².
- 3 repeats per variant.
- Every variant uses the same gains. A variant only switches terms off.

| Variant | Forward and rotation control |
|---|---|
| Tuned | PID + static + velocity + acceleration feed-forward |
| PID, no FF | the same PID gains, every feed-forward term = 0 |
| P + FF | feed-forward on, Ki = Kd = 0 |
| P only | Kp only |

---

## 2. What each figure shows

**F1 – Tuned forward move.** The measured position lies on top of the setpoint for the
whole move. The error panel shows how small the tracking error is: within about ±1 mm
while cruising, and a few mm during the speed-up and the stop. With feed-forward supplying
almost all of the motor drive, the PID only has to correct the leftover error.
*Measured: max error ___ mm, RMS ___ mm, stop error ___ mm (from `metrics.md`).*

**F2 – Forward comparison.**
- **No feed-forward** ("PID, no FF"): the controller can only produce drive *after* an
  error builds up. At 300 mm/s the motors need about 0.74 duty, so P alone runs tens of
  mm behind. The integral reduces the lag, but it is capped at 0.2 duty, so it can't
  remove it.
- **Feed-forward without the integral** ("P + FF"): it tracks well while moving, but
  stops short. When the setpoint stops, the feed-forward drops out, and P alone can't
  overcome the ~0.09 duty of static friction until the error is about 11 mm
  (0.09 / 0.008 mm⁻¹).
- **P only** shows both problems.

*Measured RMS / stop error per variant: ___ (from `metrics.md`).*

**F3 – Turn comparison.**
- **Without rotation feed-forward**, the 300 deg/s pivot falls well behind the heading
  setpoint. The turn needs ~0.75 duty, P supplies 0.015 per degree, and the integral
  saturates.
- **Without the integral**, the turn ends a few degrees short. Pivot static friction is
  ~0.12–0.2 duty, which needs 8–13° of error at Kp = 0.015.
- **The tuned controller** follows the setpoint and settles within about 1°.

*Measured overshoot / final error per variant: ___.*

**F4 – Wall centring.** The mouse starts ~20 mm off-centre in a corridor. The outer
wall-centring loop turns that offset into a heading offset (0.3° per mm, capped at 5°),
and the inner gyro loop tracks the new heading. The offset shrinks as the mouse drives.
Gaps between the practice maze's styrofoam walls show up as breaks in the trace: those
readings are rejected, and the last steering angle is held through the gap.
*Measured: distance to reach ±3 mm ___ mm.*

**F5 – IR sensor calibration.** The calibration curves for the three wall sensors, as
reading (LED on − LED off) against distance. Each sensor's reading peaks at 15–20 mm and
falls off closer in, so each sensor is used only beyond its peak. When the mouse is
centred, the sides sit at 69 mm and the front at 49 mm, both on the steep, well-resolved
part of the curves. The curves are non-linear, so each sensor has its own lookup table.

**F6 – Maze and run times.** The maze as the mouse mapped it, with the shortest route it
proved and then raced. Times: search to the goal, search back, and the fast runs with
smooth turns. Earlier result on the practice maze (2026-11-28): search to goal 72.1 s,
back 29.7 s, fast run 20.3 s for 22 cells. *New run: ___.*

---

## 3. Tuning history (from the bring-up log)

All values are measured on the floor on the LiPo. Duty is a fraction of full PWM.

| Date | Parameter | Old → new | Reason | Measured result |
|---|---|---|---|---|
| 11-21 | Forward FF | 0 → 0.003 /(mm/s) | first estimate, wheels up: 20 % duty → 67 mm/s | starting value only |
| 11-27 | `DISTANCE_CAL` | 1.0 → 1.018 | 5-cell run: 1340 mm real vs 1337 mm reported | distance within a few mm |
| 11-27 | Forward FF | 0.0038 → 0.09 static + 0.0018 /(mm/s) | the single 0.0038 slope ran the mouse 27 mm **ahead** | 0.27 duty holds 100 mm/s; static friction ≈ 0.09 |
| 11-27 | `FWD_KP` | 0.004 → 0.008 /mm | sluggish correction | 1 cell at 100 mm/s tracks within 3 mm |
| 11-27 | `FWD_KI` | 0 → 0.02 → 0.04 | P alone stopped short against static friction; 0.02 left 2.2 mm after 1 s | stops ≈ 2 mm from target |
| 11-27 | `ROT_KP` | 0.006 → 0.015 /deg | turns stuck 5–15° off target | – |
| 11-27 | `ROT_KI` | 0 → 0.08 | break the 0.12–0.2 duty pivot static friction | turn 1 settles at 90.0° |
| 11-27 | Rotation FF | 0 → 0.0016 → 0.0021 /(deg/s) + 0.12 static | 0.0016 lagged up to 9.6° | 4 × 90°: ~3° overshoot, settles within 1° |
| 11-27 | Forward hold during pivots | full PID → P only, capped ±0.08, integral held | the forward loop fought the pivot and stalled it | turns complete |
| 11-27 | `WALL_CENTER_KP` | 0 → 0.3 deg/mm (cap 5°) | wall centring on | 21–26 mm offset pulled in within ~0.5 s at 100 mm/s |
| 11-27 | Wall-reading rejection | none → band + edge filter + 30 mm hold-off | joints in the styrofoam maze threw the heading 7° off | joints ignored |
| 11-27 | Heading trim | none → 0.15 → 0.25 /s | gyro not square to the walls left a ~7 mm offset | offset shrinks; the gyro lines up with the walls |
| 11-28 | `MOTOR_MAX_DUTY` | 0.6 → 0.9 | room for 300 mm/s (~0.74 duty) | – |
| 11-28 | Search speed | 150 → 300 mm/s; 500 → 1500 mm/s² | twice as fast | – |
| 11-28 | Forward FF | 0.09 + 0.0018 v → 0.08 + 0.0022 v | at 300 mm/s the PID had to supply ~0.1 duty | fits both 100 and 300 mm/s |
| 11-28 | Forward accel FF | 0 → 0.00008 /(mm/s²) | 300 mm/s run: **lag 11 mm, overshoot 7.7 mm** at the stop | **lag 0.6 mm**, stop ~2 mm short |
| 11-28 | Turn speed | 180 → 300 deg/s | speed | – |
| 11-28 | Rotation accel FF | 0 → 0.00006 /(deg/s²) | turns overshot ~3° | **overshoot ≤ 0.7°**, 0.44 s per 90° |
| 11-28 | Motor mixing | plain sum → steering priority | at 340 mm/s the duty clamp ate the heading correction; it ran 40° off into a wall | heading held |
| 11-28 | `IMU_GYRO_SCALE_CAL` | 1 → 0.9963 | 12 × 90° came up ~4° short | – |
| 11-28 | Smooth-turn speed / entry | 200 → 240 mm/s; trim 0 → 14 mm | faster fast runs; it exited 14 mm inside | heading within 2.4°, stop within 1.5 mm |

---

## 4. Tuning method

1. **Measure the plant first.** On the floor, find the duty that holds each speed. Two
   numbers come out of that: the static-friction duty (the mouse doesn't move below
   ~0.09) and the slope (duty per mm/s). Together they are the **velocity feed-forward**,
   which supplies the drive the motors need, so the PID only corrects errors. The same is
   done for rotation (duty per deg/s, ~0.12 pivot static friction).
2. **Record every tuning move.** The firmware stores setpoint, measured position or
   heading, and controller output every 10 ms, and prints it over Bluetooth after the
   move. Every change was judged on these recordings, not by eye.
3. **Kp:** raise it until the mouse corrects errors promptly without oscillating
   (forward 0.004 → 0.008 /mm, rotation 0.006 → 0.015 /deg).
4. **Ki:** add it only to remove the steady error left by static friction: the last mm of
   a stop, the last degrees of a pivot. It is kept small and clamped (±0.2 duty) so it
   can't wind up.
5. **Kd:** keep it small (0.0001 /(mm/s), 0.0002 /(deg/s)). It only damps.
6. **When speed goes up, re-measure the feed-forward and add acceleration feed-forward.**
   At 300 mm/s the recordings showed lag while speeding up and overshoot at the stop: the
   drive needed to accelerate and to brake. An acceleration term
   (duty ∝ setpoint acceleration) removed most of it (11 mm → 0.6 mm).
7. **Close the outer loop last.** Wall centring was tuned only after the inner forward
   and heading loops tracked well.

---

## 5. Control structure (for the block diagram)

**A 1 kHz control loop** (`control_tick()`, TIM5 interrupt) runs, every 1 ms:

1. **Sensors.** Encoders (distance), gyro Z (heading, bias-calibrated, scale-corrected),
   one IR sensor (3 ms cycle for all three).
2. **Profiles.** Trapezoidal motion profiles generate a forward setpoint (position,
   speed, acceleration) and a heading setpoint (angle, rate, angular acceleration).
3. **Forward loop.** PID on *encoder position error*, plus feed-forward:
   static + k_v · v_set + k_a · a_set.
4. **Rotation loop.** PID on *gyro heading error*, plus the same three feed-forward terms
   for rotation.
5. **Outer wall-centring loop** (on straights only). Side IR distances → off-centre
   error → a heading offset (0.3°/mm, capped at 5°) added to the heading setpoint. A slow
   trim also moves the heading target itself, so the gyro stays square to the walls.
6. **Motor mixing with steering priority.** left = forward + rotation,
   right = forward − rotation. The forward part is cut first if a side would exceed the
   0.9 duty limit, so the heading correction is never lost.
7. **Safety.** Tracking-error, front-wall-distance and timeout faults stop the motors.

```mermaid
flowchart LR
    P[Motion profiles<br/>pos, v, a / heading, rate, ang. accel] --> FF1[Forward FF<br/>static + kv·v + ka·a]
    P --> E1((+/−))
    ENC[Encoders] --> E1
    E1 --> PID1[Forward PID] --> S1((Σ))
    FF1 --> S1
    IR[Side IR sensors] --> WC[Wall centring<br/>0.3°/mm, cap 5°] --> E2((+/−))
    P --> E2
    GYRO[Gyro Z] --> E2
    E2 --> PID2[Rotation PID] --> S2((Σ))
    P --> FF2[Rotation FF] --> S2
    S1 --> MIX[Mixing with<br/>steering priority]
    S2 --> MIX
    MIX --> M[Left / right<br/>DRV8838 + motors]
```

The main loop, outside the 1 kHz interrupt, runs the maze logic: floodfill search,
wall mapping, path planning, and fast runs made of chained straights and smooth turns.
