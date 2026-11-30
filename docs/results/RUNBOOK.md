# Bench runbook – controller comparison and results runs

Goal: logs for the ENGR 3540 report and poster. You run the tests; the plots and tables are
generated afterwards by `tools/plots/make_plots.py`.

**Total time: about 45 minutes.** That is 28 runs and 10 flashes; each flash takes about 10 s.

| Block | Runs | Time |
|---|---|---|
| A. Setup | – | 5 min |
| B. Forward test, 4 variants × 3 | 12 | 12 min |
| C. Turn test, 4 variants × 3 | 12 | 13 min |
| D. Wall centring, tuned × 3 | 3 | 5 min |
| E. Full maze run, tuned × 1 | 1 | 7 min |
| F. Make the plots | – | 2 min |

## Quick method (used 2026-11-29): one flash, about 10 minutes

This runs every comparison test from **one build**, so the ST-Link only has to be
connected once:

1. Start the log:
   ```
   picocom -b 9600 /dev/rfcomm0 --logfile docs/results/logs/raw/compare_session.txt
   ```
2. With the ST-Link connected, flash the comparison build:
   ```
   tools/bench/flash_test.sh runtime compare
   ```
   Then unplug the ST-Link.
3. The mouse prints `=== step 1/9 …`. For each step: put the mouse on the mark (step 9:
   about 20 mm off-centre in the corridor), press and release KEY, and wait about 15 s
   after it stops while it sends its data.

   | Steps | Test |
   |---|---|
   | 1–4 | forward, in the order tuned, PID no FF, P + FF, P only |
   | 5–8 | turns, in the same order |
   | 9 | wall centring, tuned |

   A fault from an untuned variant is cleared before the next step.
4. Split the session into one log per step, `fwd_<tag>_1.txt` and so on. The `=== step`
   lines mark the boundaries; a few lines of Python do it.

The rest of this runbook is the longer per-variant procedure, with 3 repeats each.

The four controller variants (`CTRL_VARIANT` in `firmware/App/config.h`):

| Variant | Script name | What it is | File tag |
|---|---|---|---|
| `CTRL_TUNED` | `tuned` | PID + static, velocity and acceleration feed-forward (normal) | `tuned` |
| `CTRL_PID_NO_FF` | `pid_noff` | the same PID gains, every feed-forward term set to 0 | `pid_noff` |
| `CTRL_P_FF` | `p_ff` | feed-forward on, Ki = Kd = 0 | `p_ff` |
| `CTRL_P_ONLY` | `p_only` | Kp only, the textbook starting point | `p_only` |

---

## A. Setup (once)

1. **Battery:** charge the LiPo. Check that red lands on the square pad. Power the mouse
   **off** before plugging the battery in.
2. **Wheels:** check that all four wheel nuts are tight. Nothing should wobble.
3. **Floor:** clear at least **1 m** of flat floor ahead of a **tape start mark**. Put a
   second piece of tape **along the mouse's side** as a heading reference. Every
   forward and turn run starts from exactly this mark and heading.
4. **Corridor** (for block D): a straight corridor **3 cells long** with walls on
   **both** sides.
5. **Bluetooth.** Power the mouse on. In a normal terminal (`sudo` needs a password):
   ```
   sudo rfcomm bind 0 00:14:03:05:09:C6 1
   ls /dev/rfcomm0          # must exist
   ```
6. **Logger.** Install it once:
   ```
   sudo apt install picocom
   mkdir -p docs/results/logs
   ```
   **Only one program may read `/dev/rfcomm0` at a time.** Two readers split the bytes
   between them and both logs come out garbled.
7. **Flashing:** connect the ST-Link (SWDIO, SWCLK, GND), with the battery powering the
   mouse. Run every command from the repository root (`~/Documents/Micromouse`).

### Recording one run (the same for every run below)

```
picocom -b 9600 /dev/rfcomm0 --logfile docs/results/logs/<name>.txt
```
1. Start picocom first and wait for `Terminal ready`.
2. Press the Black Pill's **NRST** (reset) button. The log must start with
   `micromouse start` and `controller: CTRL_…`.
3. Place the mouse on the start mark, then press and **release KEY**. Hands off: the gyro
   calibrates for about 2 s, then the mouse moves.
4. Wait until the printout ends with `rec end`. That takes 10–15 s after the mouse stops.
5. Quit picocom: **Ctrl-A, then Ctrl-X**.

For repeats 2 and 3, start a new picocom with the next file name, then do steps 2–5
again. A repeat needs **no reflash**.

**No picocom?** This needs nothing extra (stop it with Ctrl-C):
```
stty -F /dev/rfcomm0 9600 raw -echo && cat /dev/rfcomm0 | tee docs/results/logs/<name>.txt
```

**If a run goes wrong** (it heads for something, you had to grab it, or the log is
cut off):
- Stop the mouse by hand (pick it up or press NRST).
- Rename that log by adding `_stopped`, for example `fwd_p_only_2_stopped.txt`. The plot
  script lists these runs but leaves them out of the averages.
- Write one line in `docs/results/logs/notes.txt`.
- Then repeat the run under the normal name.

---

## B. Forward test – 2 cells (526 mm) at 300 mm/s, 4 variants × 3

For each variant in this order (`tuned`, `pid_noff`, `p_ff`, `p_only`):

```
tools/bench/flash_test.sh <variant> forward
```
Then record 3 runs named `fwd_<tag>_1.txt`, `fwd_<tag>_2.txt` and `fwd_<tag>_3.txt`.

| Files | What a normal result looks like |
|---|---|
| `fwd_tuned_1..3` | `forward run ok`, `moved` ≈ 524–528 mm. Smooth start and stop. |
| `fwd_pid_noff_1..3` | It lags well behind the setpoint (tens of mm), then catches up after the setpoint stops. It may overshoot a little. |
| `fwd_p_ff_1..3` | Smooth, but it stops short of the target: without the integral, P alone can't beat static friction. |
| `fwd_p_only_1..3` | Large lag (up to ~90 mm), and a stop several mm short. It may look sluggish. |

**Stop by hand** if it veers toward an obstacle. The untuned variants can drift off
straight.

**Between runs:** put the mouse back on the mark, aligned with the side tape.

---

## C. Turn test – 4 × 90° right pivots at 300 deg/s, 4 variants × 3

```
tools/bench/flash_test.sh <variant> turn
```
Record 3 runs named `turn_<tag>_1.txt`, `turn_<tag>_2.txt` and `turn_<tag>_3.txt`. Start
each run on the mark, aligned with the side tape.

| Files | What a normal result looks like |
|---|---|
| `turn_tuned_1..3` | `4 right turns ok`, crisp 90° turns. It ends facing the start direction. |
| `turn_pid_noff_1..3` | Slow, lagging turns. It catches up, perhaps with some overshoot. |
| `turn_p_ff_1..3` | Fast turns that stop a few degrees short. |
| `turn_p_only_1..3` | Sluggish, and visibly short of 90° on each turn. |

A run may end with a `FAULT` line, for example a rotation tracking error. Keep that log:
it is a result.

---

## D. Wall centring – tuned only, 3 runs

```
tools/bench/flash_test.sh tuned wall
```
1. Put the mouse centred lengthwise in the **first** cell of the 3-cell corridor, facing
   down it.
2. Offset it about **20 mm toward one wall** (side readings near 50 / 90 mm). Use the
   same side every time.
3. Record `wall_tuned_1.txt`, `wall_tuned_2.txt` and `wall_tuned_3.txt`.

Normal result: it drives 2 cells at 300 mm/s and visibly pulls into the middle within the
first half cell. The log ends with an `end: L … R …` line and the `rec` block.

---

## E. Full maze run – tuned, 1 run

```
tools/bench/flash_test.sh tuned maze
```
1. Start `picocom … --logfile docs/results/logs/maze_tuned_1.txt`, then press NRST.
2. Put the mouse in the start cell: bottom-left corner, facing north, back against the
   wall. Press and release **KEY**.
3. Leave it alone for the whole sequence (about 5 min): search to the goal, search back,
   save, then 3 fast runs with smooth turns, each followed by a search back. It ends with
   `done`.
4. Keep the laptop within a few metres, because Bluetooth drops characters at range.
   Quit picocom after `done`.

If it fails part-way, leave it powered until the crash dump has printed (about 20 s).
Keep the log, and add a line to `notes.txt`.

---

## F. Make the plots and tables

```
python3 tools/plots/make_plots.py
```
This writes:
- `docs/results/metrics.csv` and `docs/results/metrics.md`
- `docs/results/figures/poster/*.png`
- `docs/results/figures/report/*.png` and `*.svg`

Missing logs only skip their figures. Check the console summary: it lists every log it
read, plus its test and variant.

---

## After the runs

- **Do not edit `config.h` by hand for these tests.** `flash_test.sh` always restores
  `CTRL_TUNED` / `TEST_MODE_NONE`. Run `git diff firmware/App/config.h` to confirm it is
  clean.
- **The board keeps the last test build** until you flash again. Before the next maze
  session, run `tools/bench/flash_test.sh tuned maze`.
- **Commit** the logs, `notes.txt`, the metrics and the figures.
