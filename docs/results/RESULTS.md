# Results – feedback control of the micromouse

ENGR 3540 report and poster material. Dalyn Wachala.

> **Data:** controller comparison recorded 2026-11-29 on the practice-maze floor (2S LiPo).
> One run per variant, recorded in a single `TEST_MODE_CTRL_COMPARE` session: each turn
> run has 4 turns, so the turn numbers are means over 4. Raw logs are in `logs/`, and the
> tables are regenerated in `metrics.md`. The maze run is from 2026-11-28
> (`logs/maze_tuned_2026-11-28.txt`, transcribed). Sections 3–5 come from the dated log
> in `CLAUDE.md`.

---

## 1. Measured metrics (controller comparison)

**Test conditions:**
- Forward: 2 cells (525.8 mm) at 300 mm/s with 1500 mm/s².
- Turns: 4 × 90° right pivots at 300 deg/s with 2000 deg/s².
- Every variant uses the same gains; a variant only switches terms off.

| Variant | Forward and rotation control |
|---|---|
| Tuned | PID + static + velocity + acceleration feed-forward |
| PID, no FF | the same PID gains, every feed-forward term = 0 |
| P + FF | feed-forward on, Ki = Kd = 0 |
| P only | Kp only |

### Forward move – 2 cells at 300 mm/s

| Variant | Max tracking error (mm) | RMS tracking error (mm) | Stop error (mm, + = past) | Peak forward duty |
|---|---|---|---|---|
| **Tuned (PID + FF)** | **3.2** | **1.7** | **−1.6** | 0.87 |
| PID, no FF | 66.4 | 58.6 | +7.0 | 0.74 |
| P + FF | 2.1 | 1.7 | −0.5 | 0.82 |
| P only | 89.7 | 78.1 | −12.1 | 0.72 |

### Pivot turns – 90° at 300 deg/s (mean of 4 turns, min – max)

| Variant | Overshoot (deg) | Final error (deg, + = past) | Peak rotation duty |
|---|---|---|---|
| **Tuned (PID + FF)** | **0.4** (0.1 – 0.8) | **+0.35** (0.0 – 0.8) | 0.83 |
| PID, no FF | 3.9 (3.6 – 4.1) | +3.8 (3.6 – 4.0) | 0.66 |
| P + FF | 2.1 (2.0 – 2.2) | +2.1 (2.0 – 2.2) | 0.82 |
| P only | 0 | −7.8 (−8.2 – −7.3) | 0.66 |

### Wall centring (tuned, 300 mm/s)

| Start offset | Distance to reach ±3 mm | Final offset |
|---|---|---|
| −18.5 mm | 165 mm (0.6 cell) | −0.8 mm |

### Full maze run (tuned, practice maze, 2026-11-28)

| Phase | Time |
|---|---|
| Search to goal (mapping) | 72.1 s |
| Search back to start | 29.7 s |
| Fast run, smooth turns, 22 cells | **20.3 s** |

---

## 2. What each figure shows

**F1 – Tuned forward move.**
- The measured position lies on top of the setpoint for the whole 526 mm move at
  300 mm/s. The error never exceeds 3.2 mm, and the RMS is 1.7 mm.
- Most of the error is at the speed-up and the stop, where the motor's own time constant
  shows.
- The mouse stops 1.6 mm short, and the integral slowly pulls in the rest against static
  friction.
- Feed-forward supplies almost all of the drive (peak 0.87 duty). The PID only cleans up
  what is left.

**F2 – Forward comparison: what feed-forward does.**
- **Feed-forward removes the lag.**
  - Without it, the controller can only make drive *after* an error builds up.
    Holding 300 mm/s takes ≈ 0.74 duty, so P alone (Kp = 0.008 /mm) has to run about
    90 mm behind (measured 89.7 mm).
  - Adding the integral ("PID, no FF") cuts that only to 66 mm, because the integral is
    capped at 0.2 duty.
  - With feed-forward, the maximum error falls to 2–3 mm, about **30× smaller**.
- **The integral without feed-forward causes overshoot.** In "PID, no FF" the integral
  winds up during the long lag, then carries the mouse **7 mm past** the target: classic
  integral windup.
- **P only also shows static friction.** It stops **12.1 mm short**. That matches the
  prediction: P needs an error of 0.09 duty / 0.008 per mm ≈ 11 mm before its output can
  overcome static friction.
- **On this straight, P + FF matched the tuned controller.** Its stop error was −0.5 mm:
  with feed-forward, the mouse's momentum carries it to the target, so the integral term
  barely matters for a forward move at this speed.

**F3 – Turn comparison: what the integral term does.**
- **Feed-forward makes the turn start on time.** With it, the heading follows the
  setpoint from the first moment. Without it, the turn starts about 0.1 s late and
  trails the setpoint.
- **The integral fixes the end of the turn.**
  - Pivoting skid-steer tires takes ≈ 0.12 duty just to overcome friction.
  - With P alone, a heading error smaller than 0.12 / 0.015 ≈ 8° can't move the mouse.
    So P only stops **7.8° short** (prediction ≈ 8°), and P + FF stays stuck **2.1° past**
    the target after a small overshoot.
  - The integral keeps building drive until the error is gone: the tuned controller ends
    **0.35° from target with 0.4° overshoot**.
- **Windup again.** "PID, no FF" overshoots ~3.9° after the integral winds up during
  the lag.

**F4 – Wall centring (outer loop).**
- The mouse started 18.5 mm off-centre in a corridor at 300 mm/s.
- The outer loop turns the side-sensor offset into a heading offset (0.3° per mm, capped
  at 5°), and the inner gyro loop tracks it.
- The offset entered ±3 mm after **165 mm (0.6 cell)** and ended at **0.8 mm**.
- **Gaps in the trace** are joints between the styrofoam walls: the side sensors briefly
  look into the gap. The firmware rejects those readings and holds the last steering angle,
  so the mouse doesn't react. The plot masks them the same way.

**F5 – IR sensor calibration.**
- The three wall sensors' calibration curves: reading (LED on − LED off) against
  distance.
- Each sensor peaks at 15–20 mm and falls off closer in, so it is used only beyond its
  peak.
- When the mouse is centred, the sides read at 69 mm and the front at 49 mm. Both are on
  the steep, well-resolved part of the curves.
- The curves are strongly non-linear and differ between sensors, so each sensor has its
  own lookup table.

**F6 – Maze and run times.**
- The 10 × 10 maze as the mouse mapped it, and the 22-cell shortest route it proved and
  then raced.
- Searching takes 72.1 s to the goal and 29.7 s back. The mouse stops in every cell to
  read walls and pivots at 300 deg/s.
- The fast run takes **20.3 s**: 340 mm/s straights joined by smooth 240 mm/s turns,
  averaging ~285 mm/s.

### Summary for the poster
- **Feed-forward:** cuts tracking error from **66–90 mm to 2–3 mm** at 300 mm/s.
- **Integral:** removes the static-friction error at the end of a turn:
  **2.1–7.8° → 0.35°**.
- **Tuned controller:** **3.2 mm max** forward error and **0.4°** turn overshoot.
- **Static-friction model:** predicts P-only's steady-state errors (11 mm and 8°
  predicted; 12.1 mm and 7.8° measured).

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
