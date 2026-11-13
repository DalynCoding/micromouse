#!/usr/bin/env python3
"""
mock_mms.py - headless stand-in for the mms simulator, for testing the mouse program.

Speaks the same stdin/stdout protocol as mms (mazeWidth, wallFront, moveForward,
turnLeft, setWall, ...), keeps track of the mouse and fails on a crash, a protocol
error or a run that never reaches the goal.

    python3 mock_mms.py ./build/mms_mouse                 # random 16x16 mazes
    python3 mock_mms.py --seeds 20 ./build/mms_mouse
    python3 mock_mms.py --maze some_maze.txt ./build/mms_mouse

--maze takes the mms text format (+---+ / | characters, north at the top).
"""
import argparse
import random
import subprocess
import sys
from collections import deque

N, E, S, W = 0, 1, 2, 3
DX = {N: 0, E: 1, S: 0, W: -1}
DY = {N: 1, E: 0, S: -1, W: 0}
DIR_CHARS = "nesw"


class Maze:
    def __init__(self, w, h):
        self.w, self.h = w, h
        self.walls = set()  # (x, y, d) for both sides of each wall

    def set_wall(self, x, y, d, present=True):
        nx, ny = x + DX[d], y + DY[d]
        for key in ((x, y, d), (nx, ny, (d + 2) % 4)):
            if present:
                self.walls.add(key)
            else:
                self.walls.discard(key)

    def has_wall(self, x, y, d):
        nx, ny = x + DX[d], y + DY[d]
        if not (0 <= nx < self.w and 0 <= ny < self.h):
            return True
        return (x, y, d) in self.walls

    def goals(self):
        xs = [self.w // 2 - 1, self.w // 2] if self.w % 2 == 0 else [self.w // 2]
        ys = [self.h // 2 - 1, self.h // 2] if self.h % 2 == 0 else [self.h // 2]
        return {(x, y) for x in xs for y in ys}

    def shortest(self, start, targets):
        dist = {start: 0}
        q = deque([start])
        while q:
            x, y = q.popleft()
            if (x, y) in targets:
                return dist[(x, y)]
            for d in (N, E, S, W):
                if not self.has_wall(x, y, d):
                    n = (x + DX[d], y + DY[d])
                    if n not in dist:
                        dist[n] = dist[(x, y)] + 1
                        q.append(n)
        return None


def random_maze(size, seed):
    rng = random.Random(seed)
    m = Maze(size, size)
    for x in range(size):
        for y in range(size):
            for d in (N, E, S, W):
                m.set_wall(x, y, d, True)
    seen = {(0, 0)}
    stack = [(0, 0)]
    while stack:
        x, y = stack[-1]
        opts = [d for d in (N, E, S, W)
                if 0 <= x + DX[d] < size and 0 <= y + DY[d] < size
                and (x + DX[d], y + DY[d]) not in seen]
        if not opts:
            stack.pop()
            continue
        d = rng.choice(opts)
        m.set_wall(x, y, d, False)
        n = (x + DX[d], y + DY[d])
        seen.add(n)
        stack.append(n)
    g = size // 2 - 1
    m.set_wall(g, g, N, False)
    m.set_wall(g, g, E, False)
    m.set_wall(g + 1, g + 1, S, False)
    m.set_wall(g + 1, g + 1, W, False)
    for _ in range(size * 2):  # some loops, so there is more than one path
        m.set_wall(rng.randrange(1, size), rng.randrange(1, size), W, False)
    m.set_wall(0, 0, E, True)   # classic start cell
    m.set_wall(0, 0, N, False)
    return m


def load_maze(path):
    rows = [r.rstrip("\n") for r in open(path) if r.strip()]
    h = (len(rows) - 1) // 2
    w = (len(rows[0]) - 1) // 4
    m = Maze(w, h)
    for y in range(h):
        top = 2 * (h - 1 - y)
        for x in range(w):
            def ch(r, c):
                return rows[r][c] if c < len(rows[r]) else " "
            if ch(top, 4 * x + 2) == "-":
                m.set_wall(x, y, N)
            if ch(top + 2, 4 * x + 2) == "-":
                m.set_wall(x, y, S)
            if ch(top + 1, 4 * x) == "|":
                m.set_wall(x, y, W)
            if ch(top + 1, 4 * x + 4) == "|":
                m.set_wall(x, y, E)
    return m


def run(binary, maze, max_moves=20000):
    proc = subprocess.Popen([binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True, bufsize=1)
    x, y, h = 0, 0, N
    moves = 0
    goals = maze.goals()
    leg = 0              # cells in the current leg
    legs = []            # (kind, cells); legs alternate start->goal, goal->start
    expecting = "goal"

    def reply(text):
        proc.stdin.write(text + "\n")
        proc.stdin.flush()

    try:
        for line in proc.stdout:
            parts = line.split()
            if not parts:
                continue
            cmd, args = parts[0], parts[1:]
            if cmd == "mazeWidth":
                reply(str(maze.w))
            elif cmd == "mazeHeight":
                reply(str(maze.h))
            elif cmd in ("wallFront", "wallRight", "wallLeft"):
                d = {"wallFront": h, "wallRight": (h + 1) % 4, "wallLeft": (h + 3) % 4}[cmd]
                reply("true" if maze.has_wall(x, y, d) else "false")
            elif cmd == "moveForward":
                n = int(args[0]) if args else 1
                for _ in range(n):
                    if maze.has_wall(x, y, h):
                        reply("crash")
                        raise RuntimeError(f"crash at ({x},{y}) heading {DIR_CHARS[h]}")
                    x, y = x + DX[h], y + DY[h]
                    moves += 1
                    leg += 1
                reply("ack")
                if moves > max_moves:
                    raise RuntimeError("too many moves")
                if expecting == "goal" and (x, y) in goals:
                    legs.append(("to goal", leg))
                    leg, expecting = 0, "start"
                elif expecting == "start" and (x, y) == (0, 0):
                    legs.append(("to start", leg))
                    leg, expecting = 0, "goal"
            elif cmd == "turnRight":
                h = (h + 1) % 4
                reply("ack")
            elif cmd == "turnLeft":
                h = (h + 3) % 4
                reply("ack")
            elif cmd in ("wasReset",):
                reply("false")
            elif cmd in ("ackReset",):
                reply("ack")
            elif cmd in ("setWall", "clearWall", "setColor", "clearColor", "clearAllColor",
                         "setText", "clearText", "clearAllText"):
                if cmd == "setWall":
                    wx, wy, wd = int(args[0]), int(args[1]), DIR_CHARS.index(args[2])
                    if not maze.has_wall(wx, wy, wd):
                        raise RuntimeError(f"mouse drew a wall that does not exist: {args}")
            else:
                raise RuntimeError(f"unknown command {line.strip()!r}")
    finally:
        try:
            proc.stdin.close()
        except BrokenPipeError:
            pass
        rc = proc.wait(timeout=10)
        log = proc.stderr.read()
    if rc != 0:
        raise RuntimeError(f"mouse exited with {rc}\n{log}")
    return moves, legs, log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("binary")
    ap.add_argument("--maze", help="maze file in mms text format")
    ap.add_argument("--seeds", type=int, default=5, help="number of random mazes")
    ap.add_argument("--size", type=int, default=16)
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()

    mazes = [(a.maze, load_maze(a.maze))] if a.maze else \
            [(f"random seed {s}", random_maze(a.size, s)) for s in range(1, a.seeds + 1)]
    failed = 0
    for name, maze in mazes:
        best = maze.shortest((0, 0), maze.goals())
        try:
            moves, legs, log = run(a.binary, maze)
        except RuntimeError as e:
            print(f"FAIL {name}: {e}")
            failed += 1
            continue
        to_goal = [c for k, c in legs if k == "to goal"]
        ok = len(to_goal) >= 2 and "done" in log
        fast = to_goal[1:]  # first leg is the search
        if fast and min(fast) < best:
            ok = False
        status = "ok  " if ok else "FAIL"
        print(f"{status} {name}: shortest {best}, search {to_goal[0] if to_goal else '-'}, "
              f"fast runs {fast}, total moves {moves}")
        if a.verbose or not ok:
            print(log)
        failed += 0 if ok else 1
    print(f"{len(mazes) - failed}/{len(mazes)} passed")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
