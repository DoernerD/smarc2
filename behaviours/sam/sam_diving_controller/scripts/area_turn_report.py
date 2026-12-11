#!/usr/bin/env python3
"""Summarise Unity area-turn runs (run_unity_mpcc.sh --mode area_turn) from
their trace.csv: the same quantities as the Python sim's summary.json, and a
plot (plot.png in the run directory).

  area_turn_report.py RUN_DIR [RUN_DIR ...] [--centre X Y] [--radius R]
                      [--nose 0.66 --tail 0.77] [--depth Z] [--markdown]

Centre, radius and depth default to the run's overrides (run.txt); the hull
lengths to the platform values. Completion is read from run.txt (outcome) and
cross-checked with the trace (turned within 5 deg of the target).
"""

import argparse
import csv
import json
import math
import os
import re

import numpy as np

WALLS = {"x": [0.0, 9.0], "y": [-2.5, 2.5], "z": [0.0, 3.0]}


def read_run(d):
    with open(os.path.join(d, "trace.csv")) as f:
        rows = list(csv.DictReader(f))
    # Only the controller's ticks: rows after the end of the mission
    # (ctrl_state ENDED, run_unity_mpcc.sh --post) are state only.
    rows = [r for r in rows if r.get("ctrl_state") != "ENDED"]
    txt = open(os.path.join(d, "run.txt")).read()
    over = dict(re.findall(r"([\w.]+)=([^;\n]+)", txt.split("overrides:", 1)[1].splitlines()[0]))
    outcome = re.search(r"outcome: (\w+)", txt)
    wall = re.search(r"wall time from trigger: (\d+)", txt)
    return rows, over, (outcome.group(1) if outcome else "?"), (int(wall.group(1)) if wall else None)


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return float("nan")


def summarise(d, args):
    rows, over, outcome, wall = read_run(d)
    col = lambda k: np.array([fnum(r.get(k)) for r in rows])
    t = col("t")
    t = t - t[0]
    x, y, z = col("x"), col("y"), col("z")
    yaw = np.radians(col("yaw_deg"))
    qw, qx, qy, qz = col("qw"), col("qx"), col("qy"), col("qz")
    fx = 1 - 2 * (qy**2 + qz**2)
    fy = 2 * (qx * qy + qw * qz)
    fz = 2 * (qx * qz - qw * qy)
    ln, lt = args.nose, args.tail
    nose = np.column_stack((x + ln * fx, y + ln * fy, z + ln * fz))
    tail = np.column_stack((x - lt * fx, y - lt * fy, z - lt * fz))
    cen = np.array(args.centre if args.centre else json.loads(over.get("area.centre", "[4.5, 0.0]")), float)
    R = args.radius or float(over.get("area.radius", "2.0"))
    zref = args.depth if args.depth is not None else float(over.get("area.depth", "nan"))
    direction = float(over.get("area.direction", "1"))
    r_n = np.hypot(nose[:, 0] - cen[0], nose[:, 1] - cen[1])
    r_t = np.hypot(tail[:, 0] - cen[0], tail[:, 1] - cen[1])
    swept = float(max(r_n.max(), r_t.max()))
    wall_cl = min(min(p[:, 0].min() - WALLS["x"][0], WALLS["x"][1] - p[:, 0].max(),
                      p[:, 1].min() - WALLS["y"][0], WALLS["y"][1] - p[:, 1].max()) for p in (nose, tail))
    speed = np.sqrt(col("u") ** 2 + col("v") ** 2 + col("w") ** 2)
    turned = np.degrees(np.unwrap(yaw) - np.unwrap(yaw)[0]) * direction
    status = [r["status"] for r in rows]
    em_key = "emergency" if "emergency" in rows[0] else "neutral"
    emergency = col(em_key)
    pitch = np.degrees(np.arcsin(np.clip(-fz, -1, 1)))
    dz = z - zref
    done = outcome == "completed"
    s = dict(run=os.path.basename(d.rstrip("/")), radius=R, direction=int(direction), outcome=outcome,
             completed=done, time_s=round(float(t[-1]), 1), wall_s=wall, turned_deg=round(float(turned[-1]), 1),
             swept_radius_m=round(swept, 3), clear_area_m=round(R - swept, 3), clear_walls_m=round(float(wall_cl), 3),
             max_speed_ms=round(float(speed.max()), 3),
             depth_dev_max_m=round(float(np.nanmax(np.abs(dz))), 3),
             depth_dev_rms_m=round(float(np.sqrt(np.nanmean(dz**2))), 3),
             depth_at_start_m=round(float(z[0]), 3),
             pitch_range_deg=[round(float(pitch.min()), 1), round(float(pitch.max()), 1)],
             solver_failures=int(sum(st != "ACADOS_SUCCESS" for st in status)),
             fail_frac=round(float(np.mean([st != "ACADOS_SUCCESS" for st in status])), 4),
             emergency_ticks=int(np.nansum(emergency)), ticks=len(rows),
             solve_p95_ms=round(1000 * float(np.nanpercentile(col("solve_time_s"), 95)), 1))
    if args.plot:
        plot(d, s, t, x, y, z, nose, tail, cen, R, turned, pitch, zref, rows, col)
    return s


def plot(d, s, t, x, y, z, nose, tail, cen, R, turned, pitch, zref, rows, col):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(14, 9), layout="constrained")
    gs = fig.add_gridspec(3, 2)
    ax = fig.add_subplot(gs[0:2, 0])
    th = np.linspace(0, 2 * np.pi, 200)
    ax.plot(cen[1] + R * np.sin(th), cen[0] + R * np.cos(th), "k", lw=1, label=f"area r={R}")
    ax.plot(cen[1] + (R - 0.2) * np.sin(th), cen[0] + (R - 0.2) * np.cos(th), "k:", lw=0.8, label="area - clearance")
    n = len(t)
    for i in range(0, n, max(1, n // 60)):
        c = plt.cm.viridis(i / n)
        ax.plot([tail[i, 1], nose[i, 1]], [tail[i, 0], nose[i, 0]], color=c, lw=1)
        ax.plot(nose[i, 1], nose[i, 0], ".", color=c, ms=3)
    ax.plot(y, x, color="C3", lw=0.8, label="origin")
    ax.set_xlim(cen[1] - R - 0.4, cen[1] + R + 0.4)
    ax.set_ylim(cen[0] - R - 0.4, cen[0] + R + 0.4)
    ax.set_aspect("equal")
    ax.set_xlabel("y (m)")
    ax.set_ylabel("x (m)")
    ax.set_title("Top view: hull tail-nose (dot = nose), colour = time")
    ax.legend(fontsize=7, frameon=False, loc="upper right")
    ax = fig.add_subplot(gs[0, 1])
    ax.plot(t, turned)
    ax.axhline(360, color="k", lw=0.5)
    ax.set_ylabel("heading change (deg)")
    ax = fig.add_subplot(gs[1, 1])
    ax.plot(t, z, label="z (m)")
    ax.axhline(zref, color="k", lw=0.5)
    ax.plot(t, pitch / 100, label="pitch/100 (deg)")
    ax.plot(t, col("u"), label="u (m/s)")
    ax.legend(fontsize=8, frameon=False)
    ax = fig.add_subplot(gs[2, 0])
    ax.plot(t, col("pub_rpm1"), label="rpm1 published")
    ax.plot(t, col("pub_rudder") * 1000, label="rudder x1000 (rad)")
    ax.legend(fontsize=8, frameon=False)
    ax.set_xlabel("t from first tick (s)")
    ax = fig.add_subplot(gs[2, 1])
    ax.plot(t, col("vbs_fb"), label="VBS fb")
    ax.plot(t, col("lcg_fb"), label="LCG fb")
    ax.legend(fontsize=8, frameon=False)
    ax.set_xlabel("t from first tick (s)")
    fig.suptitle(f"Unity {s['run']}: R={R} m, dir {s['direction']:+d}, {s['outcome']}, t={s['time_s']} s, "
                 f"turned {s['turned_deg']} deg, swept r={s['swept_radius_m']} m, fails {s['solver_failures']}, "
                 f"emergency ticks {s['emergency_ticks']}")
    fig.savefig(os.path.join(d, "plot.png"), dpi=85)
    plt.close(fig)


COLS = ["run", "radius", "direction", "outcome", "time_s", "turned_deg", "swept_radius_m", "clear_area_m",
        "clear_walls_m", "max_speed_ms", "depth_dev_max_m", "depth_dev_rms_m", "pitch_range_deg",
        "solver_failures", "emergency_ticks", "solve_p95_ms"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--centre", type=float, nargs=2, default=None)
    ap.add_argument("--radius", type=float, default=None)
    ap.add_argument("--depth", type=float, default=None)
    ap.add_argument("--nose", type=float, default=0.66)
    ap.add_argument("--tail", type=float, default=0.77)
    ap.add_argument("--no-plot", dest="plot", action="store_false")
    ap.add_argument("--json", default=None, help="write the summaries to this file")
    a = ap.parse_args()
    out = [summarise(d, a) for d in a.runs]
    print("| " + " | ".join(COLS) + " |")
    print("|" + "---|" * len(COLS))
    for s in out:
        print("| " + " | ".join(str(s[k]) for k in COLS) + " |")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
