#!/usr/bin/env python3
"""Micromouse results: parse the bench logs, compute metrics, draw the figures.

    python3 tools/plots/make_plots.py [--logs DIR] [--out DIR] [--claude CLAUDE.md]

Reads every *.txt in docs/results/logs/ (see docs/results/RUNBOOK.md for how they are
recorded), and writes:
    docs/results/metrics.csv, docs/results/metrics.md
    docs/results/figures/poster/F*.png          (12 in wide, large type, 300 dpi)
    docs/results/figures/report/F*.png + .svg   (6.5 in wide, 300 dpi)

Python 3 + numpy + matplotlib only. A figure whose logs are missing is skipped with a
message; nothing else fails.
"""
import argparse
import csv
import heapq
import math
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Patch  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]

# --------------------------------------------------------------------------------------
# Variants: one colour + line style per variant, the same in every figure.
# Colours: validated categorical palette slots 1-4 (CVD-safe); line styles are the
# secondary encoding for print / colour-blind readers.
# --------------------------------------------------------------------------------------
VARIANTS = ["CTRL_TUNED", "CTRL_PID_NO_FF", "CTRL_P_FF", "CTRL_P_ONLY"]
VARIANT_LABEL = {
    "CTRL_TUNED": "Tuned (PID + FF)",
    "CTRL_PID_NO_FF": "PID, no FF",
    "CTRL_P_FF": "P + FF",
    "CTRL_P_ONLY": "P only",
}
VARIANT_SHORT = {"CTRL_TUNED": "Tuned", "CTRL_PID_NO_FF": "PID\nno FF",
                 "CTRL_P_FF": "P +\nFF", "CTRL_P_ONLY": "P\nonly"}
VARIANT_COLOR = {
    "CTRL_TUNED": "#257de0",
    "CTRL_PID_NO_FF": "#f47230",
    "CTRL_P_FF": "#00b894",
    "CTRL_P_ONLY": "#f2a600",
}
VARIANT_LS = {"CTRL_TUNED": "-", "CTRL_PID_NO_FF": "--", "CTRL_P_FF": "-.",
              "CTRL_P_ONLY": ":"}
FILE_TAG = {"tuned": "CTRL_TUNED", "pid_noff": "CTRL_PID_NO_FF", "p_ff": "CTRL_P_FF",
            "p_only": "CTRL_P_ONLY"}
SETPOINT_COLOR = "#8a8a8a"
INK = "#222222"
INK2 = "#666666"
GRID = "#e6e6e6"
BAND = "#eeeeee"

STYLES = {
    "poster": dict(width=12.0, font=20, title=24, small=17, lw=3.5, msize=9,
                   formats=("png",)),
    "report": dict(width=6.5, font=10, title=11.5, small=9, lw=1.6, msize=5,
                   formats=("png", "svg")),
}


def apply_style(st):
    plt.rcParams.update({
        "font.size": st["font"],
        "axes.titlesize": st["title"],
        "axes.labelsize": st["font"],
        "xtick.labelsize": st["small"],
        "ytick.labelsize": st["small"],
        "legend.fontsize": st["small"],
        "axes.edgecolor": INK2,
        "axes.labelcolor": INK,
        "text.color": INK,
        "xtick.color": INK2,
        "ytick.color": INK2,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 0.8,
        "axes.axisbelow": True,
        "legend.frameon": False,
        "svg.fonttype": "none",
        "figure.dpi": 100,
        "savefig.dpi": 300,
    })


def save(fig, outdir, kind, name, st):
    d = outdir / "figures" / kind
    d.mkdir(parents=True, exist_ok=True)
    for ext in st["formats"]:
        fig.savefig(d / f"{name}.{ext}", bbox_inches="tight", facecolor="white")
    plt.close(fig)


# --------------------------------------------------------------------------------------
# Log parsing
# --------------------------------------------------------------------------------------
FLOAT = re.compile(r"^-?\d+(\.\d+)?$")


def parse_log(path):
    raw = path.read_text(errors="replace")
    lines = [ln.replace("\r", "") for ln in raw.split("\n")]
    log = {"file": path.name, "path": path, "variant": None, "test": None,
           "faults": [], "recs": [], "lines": lines,
           "stopped": "_stopped" in path.stem}
    for ln in lines:
        m = (re.search(r"controller: (CTRL_[A-Z_]+)", ln)
             or re.search(r"starting \((CTRL_[A-Z_]+)\)", ln))
        if m:
            log["variant"] = m.group(1)
        if log["test"] is None:
            if "forward test:" in ln:
                log["test"] = "forward"
            elif "turn test:" in ln:
                log["test"] = "turn"
            elif "wall centre test:" in ln:
                log["test"] = "wall"
            elif "maze program" in ln or "search to goal" in ln:
                log["test"] = "maze"
        if re.search(r"FAULT|ERROR|FAILED|failed in segment", ln):
            log["faults"].append(ln.strip())
    # fall back on the file name (fwd_p_only_2.txt)
    stem = path.stem.lower()
    if log["test"] is None:
        for pre, t in (("fwd", "forward"), ("turn", "turn"), ("wall", "wall"),
                       ("maze", "maze")):
            if stem.startswith(pre):
                log["test"] = t
    if log["variant"] is None:
        for tag in sorted(FILE_TAG, key=len, reverse=True):
            if f"_{tag}_" in f"_{stem}_":
                log["variant"] = FILE_TAG[tag]
                break
    if log["variant"] is None:
        log["variant"] = "CTRL_TUNED"
        log["variant_assumed"] = True
    log["recs"] = parse_recs(lines)
    return log


def parse_recs(lines):
    """Every 'rec N samples every M ms' ... 'rec end' block as dict of numpy columns.
    Rows with the wrong field count or unparsable numbers (Bluetooth drops) are skipped;
    a block cut off before 'rec end' keeps the rows it has."""
    recs = []
    i = 0
    while i < len(lines):
        m = re.match(r"\s*rec (\d+) samples every (\d+) ms", lines[i])
        if not m:
            i += 1
            continue
        period = int(m.group(2))
        i += 1
        while i < len(lines) and not lines[i].strip().startswith("t_ms"):
            if re.match(r"\s*rec ", lines[i]):
                break
            i += 1
        if i >= len(lines) or not lines[i].strip().startswith("t_ms"):
            continue
        header = lines[i].strip().split(",")
        rows = []
        i += 1
        while i < len(lines):
            s = lines[i].strip()
            if s.startswith("rec end") or re.match(r"rec \d+ samples", s):
                break
            parts = s.split(",")
            if len(parts) == len(header) and all(FLOAT.match(p) for p in parts):
                rows.append([float(p) for p in parts])
            i += 1
        if rows:
            arr = np.array(rows)
            cols = {h: arr[:, k] for k, h in enumerate(header)}
            # drop rows whose time went backwards (a corrupted line that still parsed)
            t = cols["t_ms"]
            keep = np.concatenate(([True], np.diff(t) > 0))
            cols = {h: v[keep] for h, v in cols.items()}
            cols["_period_ms"] = period
            recs.append(cols)
    return recs


# --------------------------------------------------------------------------------------
# Metrics
# --------------------------------------------------------------------------------------
def settle_time(t, err, tol, t_from):
    """Seconds from t_from until |err| stays within tol; nan if it never does."""
    after = t >= t_from
    if not after.any():
        return math.nan
    tt, ee = t[after], np.abs(err[after])
    outside = np.nonzero(ee > tol)[0]
    if len(outside) == 0:
        return 0.0
    last = outside[-1]
    if last == len(ee) - 1:
        return math.nan
    return float(tt[last + 1] - t_from)


def forward_metrics(rec):
    t = rec["t_ms"] / 1000.0
    sp, pos = rec["set_mm"], rec["pos_mm"]
    err = sp - pos
    target = sp[-1]
    moving = rec["vset"] > 0 if "vset" in rec else np.r_[np.diff(sp) > 0, False]
    t_arrive = t[np.argmax(sp >= target - 0.05)]
    duty = np.abs(rec.get("fwd_duty_x1000", np.zeros_like(t))) / 1000.0
    return {
        "max_err_mm": float(np.max(np.abs(err[moving]))) if moving.any() else math.nan,
        "rms_err_mm": float(np.sqrt(np.mean(err[moving] ** 2))) if moving.any() else math.nan,
        "stop_err_mm": float(pos[-1] - target),
        "overshoot_mm": float(max(0.0, np.max(pos - target))),
        "settle_1mm_s": settle_time(t, pos - target, 1.0, t_arrive),
        "peak_duty": float(np.max(duty)),
    }


def split_turns(rec):
    """Per 90 deg turn: indices (start, arrive, end) on the recorded heading setpoint."""
    rs = rec["rset_deg"]
    sign = 1.0 if rs[np.argmax(np.abs(rs))] >= 0 else -1.0
    turns = []
    k = 1
    while True:
        tgt = sign * 90.0 * k
        at = np.nonzero(np.abs(rs - tgt) < 0.15)[0]
        if len(at) == 0:
            break
        arrive = at[0]
        end = arrive
        while end + 1 < len(rs) and abs(rs[end + 1] - tgt) < 0.15:
            end += 1
        prev = sign * 90.0 * (k - 1)
        before = np.nonzero(np.abs(rs[:arrive] - prev) < 0.15)[0]
        start = before[-1] if len(before) else 0
        turns.append((start, arrive, end, tgt, sign))
        k += 1
    return turns


def turn_metrics(rec):
    t = rec["t_ms"] / 1000.0
    rp = rec["rpos_deg"]
    duty = np.abs(rec.get("rot_duty_x1000", np.zeros_like(t))) / 1000.0
    out = []
    for start, arrive, end, tgt, sign in split_turns(rec):
        w = slice(arrive, end + 1)
        e = sign * (rp[w] - tgt)          # + = past the target
        out.append({
            "overshoot_deg": float(max(0.0, np.max(e))),
            "final_err_deg": float(sign * (rp[end] - tgt)),
            "settle_1deg_s": settle_time(t[w], e, 1.0, t[arrive]),
            "peak_rot_duty": float(np.max(duty[start:end + 1])),
        })
    return out


def wall_series(rec):
    """Off-centre offset (R - L) / 2 along the run. Samples where a sensor looks into a
    wall joint or gap are masked, as the firmware rejects them: there the corridor width
    L + R departs from its median by more than WALL_JOINT_MM."""
    L, R = rec["L_mm"], rec["R_mm"]
    valid = (L > 0) & (R > 0)
    width = np.where(valid, L + R, np.nan)
    if np.any(valid):
        valid &= np.abs(width - np.nanmedian(width)) <= WALL_JOINT_MM
    off = np.where(valid, (R - L) / 2.0, np.nan)
    return rec["pos_mm"], off


WALL_JOINT_MM = 10.0


def wall_metrics(rec):
    pos, off = wall_series(rec)
    ok = ~np.isnan(off)
    if not ok.any():
        return {}
    p, o = pos[ok], off[ok]
    inside = np.nonzero(np.abs(o) <= 3.0)[0]
    return {
        "start_offset_mm": float(o[0]),
        "dist_to_3mm_mm": float(p[inside[0]] - p[0]) if len(inside) else math.nan,
        "final_offset_mm": float(np.mean(o[-5:])),
    }


def mean_min_max(vals):
    v = np.array([x for x in vals if x is not None and not math.isnan(x)])
    if len(v) == 0:
        return (math.nan, math.nan, math.nan, 0)
    return (float(v.mean()), float(v.min()), float(v.max()), len(v))


# --------------------------------------------------------------------------------------
# Maze log
# --------------------------------------------------------------------------------------
def parse_maze(log, n=10):
    lines = log["lines"]
    res = {"times": {}, "fast_times": [], "cells": {}, "map": None, "fast_path_info": None}
    for ln in lines:
        m = re.search(r"search to goal time: ([\d.]+) s", ln)
        if m:
            res["times"]["Search to goal"] = float(m.group(1))
        m = re.search(r"search to start time: ([\d.]+) s", ln)
        if m:
            res["times"].setdefault("Search back", float(m.group(1)))
        m = re.search(r"fast run time: ([\d.]+) s", ln)
        if m:
            res["fast_times"].append(float(m.group(1)))
        m = re.search(r"path: (\d+) moves, (\d+) cells", ln)
        if m and res["fast_path_info"] is None:
            res["fast_path_info"] = (int(m.group(1)), int(m.group(2)))
    # cells entered in each search phase, from the trace
    phase, prev = None, None
    for ln in lines:
        if "search to goal" in ln and "time" not in ln:
            phase, prev = "Search to goal", None
        elif "search to start" in ln and "time" not in ln:
            phase = "Search back" if "Search back" not in res["cells"] or phase != "Search back" else phase
            prev = None
        elif ln.startswith("fast run") and "time" not in ln and "reached" not in ln:
            phase = None
        m = re.match(r"cell (\d+),(\d+) ", ln)
        if m and phase:
            xy = (int(m.group(1)), int(m.group(2)))
            if xy != prev:
                res["cells"][phase] = res["cells"].get(phase, 0) + (1 if prev else 0)
            prev = xy
    res["map"] = last_map(lines, n)
    return res


def last_map(lines, n):
    """The last complete printed maze map (2n+1 lines of 4n+1 characters)."""
    width = 4 * n + 1
    best = None
    i = 0
    while i < len(lines):
        if lines[i].startswith("+") and len(lines[i].rstrip()) == width:
            block = [lines[i].rstrip()]
            j = i + 1
            while j < len(lines) and len(block) < 2 * n + 1:
                s = lines[j].rstrip("\n")
                if (len(block) % 2 == 1 and s.startswith(("|", ":", " "))) or \
                   (len(block) % 2 == 0 and s.startswith("+")):
                    block.append(s.ljust(width)[:width])
                    j += 1
                else:
                    break
            if len(block) == 2 * n + 1 and all(len(b) == width for b in block):
                best = block
                i = j
                continue
        i += 1
    return decode_map(best, n) if best else None


def decode_map(block, n):
    """walls[(x, y, d)] = True wall / False open / None unknown; d in 'NESW'."""
    walls, marks = {}, {}

    def h(row_line, x):
        seg = block[row_line][4 * x + 1:4 * x + 4]
        return True if seg == "---" else (False if seg == "   " else None)

    def v(row_line, col):
        c = block[row_line][4 * col]
        return True if c == "|" else (False if c == " " else None)

    for y in range(n):
        top = 2 * (n - 1 - y)
        mid = top + 1
        for x in range(n):
            walls[(x, y, "N")] = h(top, x)
            walls[(x, y, "S")] = h(top + 2, x)
            walls[(x, y, "W")] = v(mid, x)
            walls[(x, y, "E")] = v(mid, x + 1)
            c = block[mid][4 * x + 2]
            if c in "SG^>v<":
                marks[(x, y)] = c
    goals = [xy for xy, c in marks.items() if c == "G"]
    return {"n": n, "walls": walls, "marks": marks, "goals": goals}


DIRS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}


def shortest_route(mz):
    """Shortest route (0,0) -> goal over known-open walls (unknown = closed, as the fast
    run does), fewest turns among equals. Reconstruction - the firmware's own tie-break
    may pick a different route of the same length."""
    n, walls = mz["n"], mz["walls"]
    goals = set(mz["goals"]) or {(4, 4), (4, 5), (5, 4), (5, 5)}
    start = ((0, 0), "N")
    best = {start: 0.0}
    prev = {}
    pq = [(0.0, (0, 0), "N")]
    while pq:
        c, xy, hd = heapq.heappop(pq)
        if c > best.get((xy, hd), 1e9):
            continue
        if xy in goals:
            path = [xy]
            st = (xy, hd)
            while st in prev:
                st = prev[st]
                path.append(st[0])
            return path[::-1]
        for d, (dx, dy) in DIRS.items():
            if walls.get((xy[0], xy[1], d)) is not False:
                continue
            nxy = (xy[0] + dx, xy[1] + dy)
            if not (0 <= nxy[0] < n and 0 <= nxy[1] < n):
                continue
            nc = c + 1.0 + (0.001 if d != hd else 0.0)
            if nc < best.get((nxy, d), 1e9):
                best[(nxy, d)] = nc
                prev[(nxy, d)] = (xy, hd)
                heapq.heappush(pq, (nc, nxy, d))
    return None


# --------------------------------------------------------------------------------------
# IR calibration table from CLAUDE.md
# --------------------------------------------------------------------------------------
IR_FALLBACK = {
    "mm": [10, 15, 20, 30, 40, 50, 60, 80, 100, 120, 150, 180],
    "LEFT": [1168, 2280, 2480, 1920, 1330, 910, 655, 397, 260, 169, 79, 34],
    "FRONT": [1120, 1920, 2500, 1990, 1415, 995, 750, 469, 310, 230, 146, 86],
    "RIGHT": [3065, 3346, 3260, 2540, 1695, 1150, 880, 533, 361, 274, 174, 117],
}


def ir_table(claude_md):
    try:
        text = claude_md.read_text()
    except OSError:
        return IR_FALLBACK, "built-in copy"
    rows = {}
    for ln in text.splitlines():
        cells = [c.strip() for c in ln.strip().strip("|").split("|")]
        if len(cells) > 5 and cells[0] in ("mm", "LEFT", "FRONT", "RIGHT"):
            vals = [c for c in cells[1:] if FLOAT.match(c)]
            rows[cells[0]] = [float(v) for v in vals]
    if all(k in rows for k in ("mm", "LEFT", "FRONT", "RIGHT")):
        k = min(len(rows[x]) for x in rows)
        return {x: rows[x][:k] for x in rows}, "CLAUDE.md"
    return IR_FALLBACK, "built-in copy"


# --------------------------------------------------------------------------------------
# Figures
# --------------------------------------------------------------------------------------
def first_rec(log):
    return log["recs"][0] if log["recs"] else None


def runs_by_variant(logs):
    out = {v: [] for v in VARIANTS}
    for lg in logs:
        if lg["variant"] in out:
            out[lg["variant"]].append(lg)
    return out


def fig_f1(fwd, outdir, kind, st):
    runs = runs_by_variant(fwd)["CTRL_TUNED"]
    if not runs:
        return False
    rec = first_rec(runs[0])
    t = rec["t_ms"] / 1000.0
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(st["width"], st["width"] * 0.72),
                                 sharex=True, gridspec_kw={"height_ratios": [2.2, 1]})
    a1.plot(t, rec["set_mm"], color=SETPOINT_COLOR, lw=st["lw"] * 1.8, alpha=0.6,
            label="Setpoint")
    a1.plot(t, rec["pos_mm"], color=VARIANT_COLOR["CTRL_TUNED"], lw=st["lw"],
            label="Measured (encoders)")
    a1.set_ylabel("Position (mm)")
    a1.set_title("Tuned forward move: 2 cells at 300 mm/s")
    a1.legend(loc="lower right")
    a2.axhspan(-1, 1, color=BAND, zorder=0)
    a2.plot(t, rec["set_mm"] - rec["pos_mm"], color=VARIANT_COLOR["CTRL_TUNED"], lw=st["lw"])
    a2.axhline(0, color=INK2, lw=0.8)
    a2.set_ylabel("Error (mm)")
    a2.set_xlabel("Time (s)")
    save(fig, outdir, kind, "F1_forward_tuned", st)
    return True


def bars(ax, variants, series, st, ylabel):
    """Grouped bars: series = [(label, {variant: (mean, lo, hi)}, hatch)]."""
    nser = len(series)
    width = 0.8 / nser
    x = np.arange(len(variants))
    for k, (label, data, hatch) in enumerate(series):
        for i, v in enumerate(variants):
            mean, lo, hi = data.get(v, (math.nan,) * 3)
            if math.isnan(mean):
                continue
            xi = x[i] - 0.4 + width * (k + 0.5)
            ax.bar(xi, mean, width * 0.92, color=VARIANT_COLOR[v], hatch=hatch,
                   edgecolor="white", linewidth=0.0 if not hatch else 0.8)
            if not (math.isnan(lo) or lo == hi):
                ax.errorbar(xi, mean, yerr=[[mean - lo], [hi - mean]], color=INK,
                            lw=st["lw"] * 0.5, capsize=st["msize"] * 0.6)
    ax.axhline(0, color=INK2, lw=0.8)
    ax.set_xticks(x)
    ax.set_xticklabels([VARIANT_SHORT[v] for v in variants])
    ax.set_ylabel(ylabel)
    ax.grid(axis="x", visible=False)
    handles = [Patch(facecolor="#9a9a9a", edgecolor="white", hatch=h, label=lb)
               for lb, _, h in series]
    return handles


def variant_legend(fig, variants, st, setpoint=False):
    """One row of variant keys above the panels (keeps the plot area clear)."""
    hs = []
    if setpoint:
        hs.append(plt.Line2D([], [], color=SETPOINT_COLOR, lw=st["lw"] * 1.8, alpha=0.6,
                             label="Setpoint"))
    hs += [plt.Line2D([], [], color=VARIANT_COLOR[v], ls=VARIANT_LS[v], lw=st["lw"],
                      label=VARIANT_LABEL[v]) for v in variants]
    fig.legend(handles=hs, loc="lower center", bbox_to_anchor=(0.5, 1.0),
               ncol=len(hs), handlelength=2.6, columnspacing=1.4)


def summary(metric_rows, test, metric):
    return {r["variant"]: (r["mean"], r["min"], r["max"]) for r in metric_rows
            if r["test"] == test and r["metric"] == metric}


def fig_f2(fwd, rows, outdir, kind, st):
    byv = runs_by_variant(fwd)
    variants = [v for v in VARIANTS if byv[v]]
    if len(variants) < 2:
        return False
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(st["width"], st["width"] * 0.45),
                                 gridspec_kw={"width_ratios": [1.5, 1]})
    for v in variants:
        for k, lg in enumerate(byv[v]):
            rec = first_rec(lg)
            if rec is None:
                continue
            t = rec["t_ms"] / 1000.0
            a1.plot(t, rec["set_mm"] - rec["pos_mm"], color=VARIANT_COLOR[v],
                    ls=VARIANT_LS[v], lw=st["lw"] if k == 0 else st["lw"] * 0.6,
                    alpha=1.0 if k == 0 else 0.35,
                    label=VARIANT_LABEL[v] if k == 0 else None)
    a1.axhline(0, color=INK2, lw=0.8)
    a1.set_xlabel("Time (s)")
    a1.set_ylabel("Tracking error (mm)")
    a1.set_title("Forward tracking error, 300 mm/s")
    h = bars(a2, variants, [("RMS error", summary(rows, "forward", "rms_err_mm"), None),
                            ("Stop error", summary(rows, "forward", "stop_err_mm"), "//")],
             st, "Error (mm)")
    a2.set_title("RMS and stop error")
    a2.legend(handles=h, loc="upper left")
    fig.tight_layout()
    variant_legend(fig, variants, st)
    save(fig, outdir, kind, "F2_forward_comparison", st)
    return True


def fig_f3(turns, rows, outdir, kind, st):
    byv = runs_by_variant(turns)
    variants = [v for v in VARIANTS if byv[v]]
    if not variants:
        return False
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(st["width"], st["width"] * 0.45),
                                 gridspec_kw={"width_ratios": [1.5, 1]})
    drawn_sp = False
    for v in variants:
        rec = first_rec(byv[v][0])
        if rec is None:
            continue
        tl = split_turns(rec)
        if not tl:
            continue
        start, arrive, end, tgt, sign = tl[0]
        stop = min(end + 1, len(rec["t_ms"]))
        t = (rec["t_ms"][start:stop] - rec["t_ms"][start]) / 1000.0
        if not drawn_sp:
            a1.plot(t, sign * rec["rset_deg"][start:stop], color=SETPOINT_COLOR,
                    lw=st["lw"] * 1.8, alpha=0.6, label="Setpoint")
            drawn_sp = True
        a1.plot(t, sign * rec["rpos_deg"][start:stop], color=VARIANT_COLOR[v],
                ls=VARIANT_LS[v], lw=st["lw"], label=VARIANT_LABEL[v])
    a1.set_xlabel("Time from turn start (s)")
    a1.set_ylabel("Heading (deg)")
    a1.set_title("One 90° pivot at 300 deg/s")
    h = bars(a2, variants, [("Overshoot", summary(rows, "turn", "overshoot_deg"), None),
                            ("Final error", summary(rows, "turn", "final_err_deg"), "//")],
             st, "Angle (deg)")
    a2.set_title("Overshoot and final error")
    a2.legend(handles=h, loc="lower left")
    fig.tight_layout()
    variant_legend(fig, variants, st, setpoint=True)
    save(fig, outdir, kind, "F3_turn_comparison", st)
    return True


def fig_f4(walls, outdir, kind, st):
    runs = runs_by_variant(walls)["CTRL_TUNED"]
    if not runs:
        return False
    fig, ax = plt.subplots(figsize=(st["width"], st["width"] * 0.5))
    ax.axhspan(-3, 3, color=BAND, zorder=0, label="±3 mm")
    styles = ["-", "--", "-."]
    for k, lg in enumerate(runs):
        rec = first_rec(lg)
        if rec is None:
            continue
        pos, off = wall_series(rec)
        ax.plot(pos, off, color=VARIANT_COLOR["CTRL_TUNED"], ls=styles[k % 3],
                lw=st["lw"], alpha=1.0 if k == 0 else 0.6, label=f"Run {k + 1}")
    ax.axhline(0, color=INK2, lw=0.8)
    ax.set_xlabel("Distance driven (mm)")
    ax.set_ylabel("Off-centre (mm)")
    ax.set_title("Wall centring from a ~20 mm offset (300 mm/s)")
    ax.legend(loc="lower right")
    ax.text(0.01, 0.97, "gaps: wall joints, readings rejected", transform=ax.transAxes,
            ha="left", va="top", fontsize=st["small"], color=INK2)
    save(fig, outdir, kind, "F4_wall_centring", st)
    return True


def fig_f5(ir, outdir, kind, st):
    fig, ax = plt.subplots(figsize=(st["width"], st["width"] * 0.5))
    colors = {"LEFT": "#257de0", "FRONT": "#f47230", "RIGHT": "#00b894"}
    marks = {"LEFT": "o", "FRONT": "s", "RIGHT": "^"}
    mm = np.array(ir["mm"])
    for s in ("LEFT", "FRONT", "RIGHT"):
        ax.plot(mm, ir[s], color=colors[s], marker=marks[s], ms=st["msize"],
                lw=st["lw"], label=s.capitalize())
    for x, txt in ((49, "front centred 49 mm"), (69, "sides centred 69 mm")):
        ax.axvline(x, color=INK2, lw=0.9, ls="--")
        ax.text(x + 2, ax.get_ylim()[1] * 0.92, txt, color=INK2, fontsize=st["small"],
                rotation=90, va="top")
    ax.set_xlabel("Distance from sensor to wall (mm)")
    ax.set_ylabel("IR reading, LED on − off (ADC counts)")
    ax.set_title("IR wall-sensor calibration")
    ax.legend(loc="upper right")
    save(fig, outdir, kind, "F5_ir_calibration", st)
    return True


def draw_maze(ax, mz, route, st):
    n = mz["n"]
    lw = st["lw"] * 1.2
    for (x, y, d), w in mz["walls"].items():
        if d not in ("N", "W") and not (d == "E" and x == n - 1) and not (d == "S" and y == 0):
            continue
        if d == "N":
            seg = ((x, x + 1), (y + 1, y + 1))
        elif d == "S":
            seg = ((x, x + 1), (y, y))
        elif d == "W":
            seg = ((x, x), (y, y + 1))
        else:
            seg = ((x + 1, x + 1), (y, y + 1))
        if w is True:
            ax.plot(*seg, color=INK, lw=lw, solid_capstyle="projecting")
        elif w is None:
            ax.plot(*seg, color="#cfcfcf", lw=lw * 0.35, ls=(0, (1, 2)))
    for gx, gy in mz["goals"]:
        ax.add_patch(plt.Rectangle((gx + 0.06, gy + 0.06), 0.88, 0.88,
                                   color="#e9f2fd", zorder=0))
    ax.text(0.5, 0.2, "S", ha="center", va="center", fontsize=st["small"], color=INK2)
    if mz["goals"]:
        gx = np.mean([g[0] for g in mz["goals"]]) + 0.5
        gy = np.mean([g[1] for g in mz["goals"]]) + 0.5
        ax.text(gx, gy, "Goal", ha="center", va="center", fontsize=st["small"], color=INK2)
    if route:
        xs = [p[0] + 0.5 for p in route]
        ys = [p[1] + 0.5 for p in route]
        ax.plot(xs, ys, color=VARIANT_COLOR["CTRL_TUNED"], lw=st["lw"] * 1.3,
                solid_capstyle="round", solid_joinstyle="round",
                label=f"Fast-run route ({len(route) - 1} cells)")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.02), ncol=1)
    ax.set_xlim(-0.1, n + 0.1)
    ax.set_ylim(-0.1, n + 0.1)
    ax.set_aspect("equal")
    ax.axis("off")


def fig_f6(maze, outdir, kind, st):
    if maze is None or maze["map"] is None:
        return False
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(st["width"], st["width"] * 0.52),
                                 gridspec_kw={"width_ratios": [1.05, 1]})
    route = shortest_route(maze["map"])
    draw_maze(a1, maze["map"], route, st)
    a1.set_title("Maze as mapped by the mouse")
    labels, vals = [], []
    for k, v in maze["times"].items():
        labels.append(k)
        vals.append(v)
    for i, v in enumerate(maze["fast_times"]):
        labels.append(f"Fast run {i + 1}")
        vals.append(v)
    if vals:
        y = np.arange(len(vals))[::-1]
        colors = [INK2 if not lb.startswith("Fast") else VARIANT_COLOR["CTRL_TUNED"]
                  for lb in labels]
        a2.barh(y, vals, color=colors, height=0.6)
        for yi, v in zip(y, vals):
            a2.text(v, yi, f" {v:.1f} s", va="center", fontsize=st["small"], color=INK)
        a2.set_yticks(y)
        a2.set_yticklabels(labels)
        a2.set_xlabel("Time (s)")
        a2.set_xlim(0, max(vals) * 1.22)
        a2.grid(axis="y", visible=False)
        a2.set_title("Run times")
    else:
        a2.axis("off")
    fig.tight_layout()
    save(fig, outdir, kind, "F6_maze_and_times", st)
    return True


# --------------------------------------------------------------------------------------
# Tables
# --------------------------------------------------------------------------------------
METRIC_INFO = {
    "forward": [("max_err_mm", "Max tracking error (mm)"),
                ("rms_err_mm", "RMS tracking error (mm)"),
                ("stop_err_mm", "Stop error (mm, + = past)"),
                ("overshoot_mm", "Overshoot (mm)"),
                ("settle_1mm_s", "Settling to ±1 mm (s)"),
                ("peak_duty", "Peak forward duty")],
    "turn": [("overshoot_deg", "Overshoot (deg)"),
             ("final_err_deg", "Final error (deg, + = past)"),
             ("settle_1deg_s", "Settling to ±1° (s)"),
             ("peak_rot_duty", "Peak rotation duty")],
    "wall": [("start_offset_mm", "Start offset (mm)"),
             ("dist_to_3mm_mm", "Distance to ±3 mm (mm)"),
             ("final_offset_mm", "Final offset (mm)")],
}


def fmt(x, d=2):
    return "–" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{d}f}"


def write_tables(rows, maze, logs, skipped, outdir):
    outdir.mkdir(parents=True, exist_ok=True)
    with open(outdir / "metrics.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["test", "variant", "metric", "mean", "min", "max", "n"])
        for r in rows:
            w.writerow([r["test"], r["variant"], r["metric"], fmt(r["mean"], 4),
                        fmt(r["min"], 4), fmt(r["max"], 4), r["n"]])
        if maze:
            for k, v in maze["times"].items():
                w.writerow(["maze", "CTRL_TUNED", k, f"{v:.2f}", "", "", 1])
            for i, v in enumerate(maze["fast_times"]):
                w.writerow(["maze", "CTRL_TUNED", f"Fast run {i + 1}", f"{v:.2f}", "", "", 1])
    md = ["# Metrics", "",
          "Generated by `tools/plots/make_plots.py` from `docs/results/logs/`. "
          "Each cell: mean (min – max) over the repeats; n = number of runs "
          "(turns: number of 90° turns). – in a settling column = did not settle within the "
          "recording.", ""]
    for test, title in (("forward", "Forward move – 2 cells at 300 mm/s"),
                        ("turn", "Pivot turns – 90° at 300 deg/s"),
                        ("wall", "Wall centring – tuned")):
        trows = [r for r in rows if r["test"] == test]
        if not trows:
            continue
        md += [f"## {title}", ""]
        mets = METRIC_INFO[test]
        md.append("| Variant | n | " + " | ".join(lbl for _, lbl in mets) + " |")
        md.append("|---|---|" + "---|" * len(mets))
        for v in VARIANTS:
            vr = {r["metric"]: r for r in trows if r["variant"] == v}
            if not vr:
                continue
            n = max(r["n"] for r in vr.values())
            cells = []
            for m, _ in mets:
                r = vr.get(m)
                if r is None or r["n"] == 0:
                    cells.append("–")
                elif r["n"] == 1 or r["min"] == r["max"]:
                    cells.append(fmt(r["mean"]))
                else:
                    cells.append(f"{fmt(r['mean'])} ({fmt(r['min'])} – {fmt(r['max'])})")
            md.append(f"| {VARIANT_LABEL[v]} | {n} | " + " | ".join(cells) + " |")
        md.append("")
    if maze and (maze["times"] or maze["fast_times"]):
        md += ["## Full maze run – tuned", "", "| Phase | Time (s) | Cells |", "|---|---|---|"]
        for k, v in maze["times"].items():
            md.append(f"| {k} | {v:.1f} | {maze['cells'].get(k, '–')} |")
        cells_fast = maze["fast_path_info"][1] if maze["fast_path_info"] else "–"
        for i, v in enumerate(maze["fast_times"]):
            md.append(f"| Fast run {i + 1} (smooth turns) | {v:.1f} | {cells_fast} |")
        md.append("")
    md += ["## Logs read", "", "| File | Test | Variant | Faults / notes |", "|---|---|---|---|"]
    for lg in logs:
        note = "; ".join(lg["faults"][:2])
        if lg.get("variant_assumed"):
            note = ("variant not in log, assumed tuned; " + note).strip("; ")
        if lg["stopped"]:
            note = ("hand-stopped – excluded from averages; " + note).strip("; ")
        md.append(f"| {lg['file']} | {lg['test'] or '?'} | {lg['variant']} | {note} |")
    if skipped:
        md += ["", "Figures skipped: " + ", ".join(skipped)]
    (outdir / "metrics.md").write_text("\n".join(md) + "\n")


# --------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--logs", type=Path, default=ROOT / "docs/results/logs")
    ap.add_argument("--out", type=Path, default=ROOT / "docs/results")
    ap.add_argument("--claude", type=Path, default=ROOT / "CLAUDE.md")
    args = ap.parse_args()

    files = sorted(args.logs.glob("*.txt")) if args.logs.is_dir() else []
    files = [f for f in files if f.name != "notes.txt"]
    logs = [parse_log(f) for f in files]
    print(f"read {len(logs)} log(s) from {args.logs}")
    for lg in logs:
        flag = " (hand-stopped, excluded)" if lg["stopped"] else ""
        print(f"  {lg['file']:<28} {str(lg['test']):<8} {lg['variant']:<15} "
              f"recs={len(lg['recs'])}{flag}")

    use = [lg for lg in logs if not lg["stopped"]]
    fwd = [lg for lg in use if lg["test"] == "forward" and lg["recs"]]
    turns = [lg for lg in use if lg["test"] == "turn" and lg["recs"]]
    walls = [lg for lg in use if lg["test"] == "wall" and lg["recs"]]
    mazes = [lg for lg in use if lg["test"] == "maze"]

    rows = []
    for v in VARIANTS:
        fm = [forward_metrics(first_rec(lg)) for lg in fwd if lg["variant"] == v]
        for m, _ in METRIC_INFO["forward"]:
            if fm:
                mean, lo, hi, n = mean_min_max([d[m] for d in fm])
                rows.append(dict(test="forward", variant=v, metric=m, mean=mean,
                                 min=lo, max=hi, n=n))
        tm = [t for lg in turns if lg["variant"] == v for t in turn_metrics(first_rec(lg))]
        for m, _ in METRIC_INFO["turn"]:
            if tm:
                mean, lo, hi, n = mean_min_max([d[m] for d in tm])
                rows.append(dict(test="turn", variant=v, metric=m, mean=mean,
                                 min=lo, max=hi, n=n))
        wm = [wall_metrics(first_rec(lg)) for lg in walls if lg["variant"] == v]
        wm = [d for d in wm if d]
        for m, _ in METRIC_INFO["wall"]:
            if wm:
                mean, lo, hi, n = mean_min_max([d[m] for d in wm])
                rows.append(dict(test="wall", variant=v, metric=m, mean=mean,
                                 min=lo, max=hi, n=n))

    maze = parse_maze(mazes[-1]) if mazes else None
    ir, ir_src = ir_table(args.claude)

    skipped = []
    figures = [
        ("F1 tuned forward move", lambda o, k, s: fig_f1(fwd, o, k, s), "no tuned forward log"),
        ("F2 forward comparison", lambda o, k, s: fig_f2(fwd, rows, o, k, s),
         "needs forward logs of at least 2 variants"),
        ("F3 turn comparison", lambda o, k, s: fig_f3(turns, rows, o, k, s), "no turn logs"),
        ("F4 wall centring", lambda o, k, s: fig_f4(walls, o, k, s), "no tuned wall log"),
        ("F5 IR calibration", lambda o, k, s: fig_f5(ir, o, k, s), ""),
        ("F6 maze map + times", lambda o, k, s: fig_f6(maze, o, k, s),
         "no maze log with a printed map"),
    ]
    for name, fn, why in figures:
        ok = True
        for kind, st in STYLES.items():
            apply_style(st)
            ok = fn(args.out, kind, st) and ok
        if ok:
            print(f"  wrote {name}")
        else:
            print(f"  SKIPPED {name}: {why}")
            skipped.append(name)
    print(f"  IR table from {ir_src}")
    write_tables(rows, maze, logs, skipped, args.out)
    print(f"wrote {args.out / 'metrics.csv'} and {args.out / 'metrics.md'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
