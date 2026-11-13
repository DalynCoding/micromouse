# mms simulator adapter

Builds the firmware's maze code (`firmware/App/maze/`: maze, floodfill, planner) on Linux
and runs it in [mms](https://github.com/mackorone/mms), the micromouse simulator. It
uses the same search and fast-run logic as the robot (`App/app.c`). Only motion and
sensing are swapped for mms commands.

What you see in mms:
- walls appear as the mouse discovers them
- every cell shows its current floodfill distance
- goal cells are green, visited cells dark blue, the fast-run path yellow
- the log window shows progress (search length, fast-run length, whether the
  shortest path is proven)

The sequence is: search to the goal → search back to the start → 2 × (fast run to the
goal along the proven path, search back to the start).

## Build

```bash
make -C tools/sim          # -> tools/sim/build/mms_mouse
```

## Load it in mms

1. Install mms. Download a release from the GitHub releases page, or build it from
   source with Qt (see the mms README).
2. Get maze files, for example from
   [micromouseonline/mazefiles](https://github.com/micromouseonline/mazefiles)
   (`classic/` has the 16 × 16 competition mazes).
3. In mms, under **Maze**, click the folder icon and open a maze file.
4. Under **Mouse**, click **+** (new configuration) and fill in:

   | Field | Value |
   |---|---|
   | Name | `micromouse` |
   | Directory | `/home/<you>/Documents/Micromouse/tools/sim` |
   | Build Command | `make` |
   | Run Command | `./build/mms_mouse` |

5. Click **Build**, then **Run**. Use the speed slider to watch it more slowly.
   **Reset** restarts the run (the program handles mms's reset request).

Mazes up to 32 × 32 work (the sim build sets `MAZE_MAX_SIZE=32`; the robot uses 16).

## Headless check (no GUI)

`mock_mms.py` speaks the same protocol as mms on random mazes. It fails on a crash
into a wall, a wall drawn where there is none, a run that never finishes, or a fast
run shorter than the true shortest path (which would mean the mouse went through a
wall).

```bash
make -C tools/sim check                                   # 10 random 16x16 mazes
python3 tools/sim/mock_mms.py --seeds 50 tools/sim/build/mms_mouse
python3 tools/sim/mock_mms.py --maze path/to/maze.txt tools/sim/build/mms_mouse
```
