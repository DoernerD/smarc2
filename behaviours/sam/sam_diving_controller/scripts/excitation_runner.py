#!/usr/bin/env python3
"""
excitation_runner.py: open-loop excitation manoeuvres for parameter
identification, each from a reset, each recorded as a rosbag and a flat CSV.

  python3 excitation_runner.py config/excitation_sim.yaml --dry-run
  python3 excitation_runner.py config/excitation_sim.yaml [--out DIR] [--only REGEX] [--resume]

The manoeuvres are generated from the groups in the file (amplitudes, levels,
hold times, start poses); the same script serves the real vehicle with another
file (`reset: manual`: the runner waits for Enter before each manoeuvre).

Output: DIR (default ~/dev/traces/sysid/<platform>_<YYYYmmdd_HHMMSS>/)
  manifest.csv                 one line per manoeuvre: name, group, validation, outcome, times
  <name>/data.csv              t, segment, guard, commands, feedback, state (vehicle_io.CSV_COLUMNS)
  <name>/meta.json             the manoeuvre definition, reset result, outcome
  <name>/bag/                  rosbag2 of the topics in the file
Commands in data.csv are in the model convention (VBS/LCG %, stern/rudder rad,
rpm), as are the feedbacks (platform signs applied); the bag has the raw topics.

Wall guard: every odometry sample checks the hull ends against the platform
walls minus guard.margin and the depth limits; on a violation the runner stops
the propellers, ends the manoeuvre (outcome "guard: <reason>") and goes on.

Needs the workspace sourced (bash) and, on the sim, Unity running.
"""

import argparse
import csv
import datetime
import json
import math
import os
import re
import signal
import subprocess
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ANGLE_KEYS = ("stern", "rudder")


# ------------------------------------------------------------------ manoeuvres

def seg(name, dur, until=None, **cmd):
    """A segment: hold `cmd` (partial; angles in deg) for `dur` s or until
    `until` (dict: bow_x_gt / stern_x_lt)."""
    return dict(name=name, dur=float(dur), until=until or {}, cmd=cmd)


def levels_with_flags(levels, repeats=(), validation=()):
    """[(level, rep, validation)] for the fitting levels, extra repeats and
    validation levels."""
    out = [(l, 1, False) for l in levels]
    out += [(l, 2, False) for l in repeats]
    out += [(l, 1, True) for l in validation]
    return out


def build_manoeuvres(cfg):
    g, poses, neu = cfg["groups"], cfg["poses"], cfg["neutral"]
    ms = []

    def add(name, group, start, segments, validation=False, rep=1, purpose=""):
        full = f"{name}_rep{rep}" if rep > 1 else name
        ms.append(dict(name=full, group=group, start=dict(start), segments=segments,
                       validation=bool(validation), rep=rep, purpose=purpose))

    if "vbs_hold" in g:
        c = g["vbs_hold"]
        for lv, rep, val in levels_with_flags(c["levels"], c.get("repeat_levels", ()), c.get("validation_levels", ())):
            start = poses["shallow"] if lv > neu["vbs"] else poses["deep"]
            add(f"vbs_hold_{lv:03.0f}", "static_vbs", start,
                [seg("baseline", c["baseline"], lcg=c["lcg"]), seg("hold", c["hold"], vbs=lv, lcg=c["lcg"])],
                val, rep, "neutral VBS, heave damping, pitch effect of the VBS")
    if "lcg_hold" in g:
        c = g["lcg_hold"]
        for lv, rep, val in levels_with_flags(c["levels"], c.get("repeat_levels", ()), c.get("validation_levels", ())):
            add(f"lcg_hold_{lv:03.0f}", "static_lcg", poses["centre"],
                [seg("baseline", c["baseline"]), seg("hold", c["hold"], lcg=lv)],
                val, rep, "vertical CG offset, level-trim LCG")
    if "surge" in g:
        c = g["surge"]
        lv = levels_with_flags(c["forward"] + c["reverse"], c.get("repeat_levels", ()), c.get("validation_levels", ()))
        for rpm, rep, val in lv:
            fwd = rpm > 0
            until = {"bow_x_gt": c["stop_thrust_bow_x"]} if fwd else {"stern_x_lt": c["stop_thrust_stern_x"]}
            add(f"surge_{'fwd' if fwd else 'rev'}_{abs(rpm):03.0f}", "surge", poses["west" if fwd else "east_rev"],
                [seg("rest", c["rest"]), seg("thrust", c["max_thrust"], until, rpm1=rpm, rpm2=rpm),
                 seg("coast", c["coast"])], val, rep, "thrust scale, surge damping")
    if "yaw_step" in g:
        c = g["yaw_step"]
        amps = levels_with_flags(c["amplitudes_deg"], c.get("repeat_amplitudes", ()), c.get("validation_amplitudes", ()))
        for a, rep, val in amps:
            for sgn, side in ((1, "stbd"), (-1, "port")):
                start = dict(poses["west"]); start["y"] = -sgn * c["start_y"]
                add(f"yaw_step_{side}_{a:.1f}".replace(".", "p"), "yaw", start,
                    [seg("rest", 2), seg("run_up", c["run_up_max"], {"bow_x_gt": c["run_up_bow_x"]},
                                         rpm1=c["rpm"], rpm2=c["rpm"]),
                     seg("rudder", c["hold"], rudder=sgn * a, rpm1=c["rpm"], rpm2=c["rpm"]),
                     seg("coast", c["coast"])], val, rep, "yaw and sway damping, steady turn rate")
    if "pivot" in g:
        c = g["pivot"]
        vals = set(c.get("validation", ()))
        for sgn, side in ((1, "stbd"), (-1, "port")):
            n = f"full_rudder_{side}"
            add(f"pivot_{n}", "yaw_low_speed", poses["centre"],
                [seg("rest", 2), seg("turn", c["full_rudder_hold"], rudder=sgn * c["rudder_deg"],
                                     rpm1=c["rpm"], rpm2=c["rpm"]), seg("coast", 5)],
                n in vals, 1, "yaw response from rest")
            n = f"alternate_{'starboard' if sgn > 0 else 'port'}"
            segs = [seg("rest", 2)]
            for k in range(c["alternate_cycles"]):
                segs.append(seg(f"fwd{k}", c["alternate_half_period"], rudder=sgn * c["rudder_deg"],
                                rpm1=c["rpm"], rpm2=c["rpm"]))
                segs.append(seg(f"rev{k}", c["alternate_half_period"], rudder=-sgn * c["rudder_deg"],
                                rpm1=c["reverse_rpm"], rpm2=c["reverse_rpm"]))
            segs.append(seg("coast", 5))
            add(f"pivot_{n}", "yaw_low_speed", poses["centre"], segs, n in vals, 1,
                "pivot as the controller does it")
    if "pitch_step" in g:
        c = g["pitch_step"]
        for a, rep, val in levels_with_flags(c["amplitudes_deg"], (), c.get("validation_amplitudes", ())):
            for sgn, side in ((1, "up"), (-1, "down")):
                add(f"pitch_step_{side}_{a:.1f}".replace(".", "p"), "pitch", poses["west"],
                    [seg("rest", 2), seg("run_up", c["run_up_max"], {"bow_x_gt": c["run_up_bow_x"]},
                                         rpm1=c["rpm"], rpm2=c["rpm"]),
                     seg("stern", c["hold"], stern=sgn * a, rpm1=c["rpm"], rpm2=c["rpm"]),
                     seg("coast", c["coast"])], val, rep, "pitch damping, stern authority")
    if "actuators" in g:
        c = g["actuators"]
        add("act_vbs", "actuators", poses["centre"],
            [seg("baseline", 2)] + [seg(f"vbs{v:.0f}", c["vbs_hold"], vbs=v) for v in c["vbs_steps"]],
            purpose="VBS rate and lag")
        add("act_lcg", "actuators", poses["centre"],
            [seg("baseline", 2)] + [seg(f"lcg{v:.0f}", c["lcg_hold"], lcg=v) for v in c["lcg_steps"]],
            purpose="LCG rate and lag")
        add("act_tv", "actuators", poses["centre"],
            [seg("baseline", 2)] + [seg(f"stern{v:.0f}", c["tv_hold"], stern=v) for v in c["tv_steps_deg"]]
            + [seg(f"rudder{v:.0f}", c["tv_hold"], rudder=v) for v in c["tv_steps_deg"]],
            purpose="thrust-vector response (no feedback on the sim)")
        add("act_rpm", "actuators", poses["centre"],
            [seg("baseline", 2)] + [seg(f"rpm{v:.0f}", c["rpm_hold"], rpm1=v, rpm2=v) for v in c["rpm_steps"]],
            purpose="RPM response")
    names = [m["name"] for m in ms]
    dup = {n for n in names if names.count(n) > 1}
    if dup:
        raise ValueError(f"duplicate manoeuvre names: {sorted(dup)}")
    return ms


def describe(ms, cfg):
    lines = []
    total = 0.0
    reset_est = 15.0 if cfg.get("reset", "teleport") == "teleport" else 60.0
    for m in ms:
        dur = sum(s["dur"] for s in m["segments"])
        total += dur + reset_est + 3
        st = m["start"]
        lines.append(f"{m['name']:<32} {m['group']:<14} {'VALIDATION' if m['validation'] else '':<10} "
                     f"start ({st['x']:.1f}, {st['y']:+.1f}, {st['z']:.1f}) yaw {st.get('yaw_deg', 0):.0f}  "
                     f"max {dur:.0f} s")
        for s in m["segments"]:
            cmd = ", ".join(f"{k} {v:g}{' deg' if k in ANGLE_KEYS else ''}" for k, v in s["cmd"].items()) or "neutral"
            until = ", ".join(f"until {k.replace('_', ' ')} {v}" for k, v in s["until"].items())
            lines.append(f"    {s['name']:<10} {s['dur']:5.1f} s  {cmd}{'  ' + until if until else ''}")
    n_val = sum(m["validation"] for m in ms)
    lines.append(f"\n{len(ms)} manoeuvres ({n_val} validation); upper bound {total / 60:.0f} min "
                 f"including ~{reset_est:.0f} s per reset (guards and 'until' conditions shorten it)")
    return "\n".join(lines)


# ------------------------------------------------------------------ running

def git_rev(path):
    try:
        rev = subprocess.run(["git", "-C", path, "rev-parse", "--short", "HEAD"], capture_output=True,
                             text=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", path, "diff", "--quiet", "HEAD", "--", "."]).returncode != 0
        return rev + ("+dirty" if dirty else "")
    except Exception:
        return "?"


class Runner:
    def __init__(self, cfg, out, io):
        self.cfg, self.out, self.io = cfg, out, io
        self.gcfg = cfg["guard"]

    def start_bag(self, mdir):
        if not self.cfg.get("record_bag", True):
            return None
        robot = self.io.platform["robot_name"]
        topics = [t if t.startswith("/") else f"/{robot}/{t}" for t in self.cfg["bag_topics"]]
        cmd = ["ros2", "bag", "record", "-o", os.path.join(mdir, "bag"), *topics]
        if self.io.platform.get("use_sim_time"):
            cmd.append("--use-sim-time")
        log = open(os.path.join(mdir, "bag.log"), "w")
        return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    @staticmethod
    def stop_bag(proc):
        if proc is None:
            return
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)

    def until_met(self, until, s):
        bow, stern = self.io.hull_points(s)
        if "bow_x_gt" in until and bow[0] > until["bow_x_gt"]:
            return True
        if "stern_x_lt" in until and stern[0] < until["stern_x_lt"]:
            return True
        return False

    def run_one(self, m):
        io = self.io
        mdir = os.path.join(self.out, m["name"])
        os.makedirs(mdir, exist_ok=True)
        meta = dict(m, platform=io.pfile, started=datetime.datetime.now().isoformat(timespec="seconds"))
        t_wall0 = time.monotonic()

        # Reset.
        if self.cfg.get("reset", "teleport") == "teleport":
            rs = self.cfg.get("reset_settings", {})
            res = io.reset(m["start"], self.cfg["neutral"], timeout=rs.get("timeout", 60),
                           pos_tol=rs.get("pos_tol", 0.15), iterations=rs.get("iterations", 3),
                           log=lambda s: print("  " + s, flush=True))
            meta["reset"] = {k: v for k, v in res.items()}
        else:
            io.set_cmd(**io.neutral); io.set_cmd(**self.cfg["neutral"])
            io.publish()
            input(f"  Place the vehicle at {m['start']} at rest, actuators neutral, then press Enter ")
            meta["reset"] = dict(manual=True)
        s0 = io.state()
        why = io.guard(s0, self.gcfg["margin"], self.gcfg["z_max"], self.gcfg.get("z_min"))
        if why:
            meta.update(outcome=f"not started: start pose violates the guard ({why})")
            return meta

        # Recording.
        bag = self.start_bag(mdir)
        fcsv = open(os.path.join(mdir, "data.csv"), "w", newline="")
        from vehicle_io import ACT_KEYS, CSV_COLUMNS
        wr = csv.writer(fcsv)
        wr.writerow(CSV_COLUMNS)
        state = dict(seg="pre", guard="")

        def on_odom(s):
            c, fb = io.cmd, io.fb
            wr.writerow([f"{s['t']:.3f}", state["seg"], state["guard"]]
                        + [f"{c[k]:.6g}" for k in ACT_KEYS]
                        + [f"{fb[k]:.4g}" for k in ("vbs", "lcg", "rpm1", "rpm2")]
                        + [f"{s[k]:.6g}" for k in ("x", "y", "z", "qw", "qx", "qy", "qz",
                                                    "roll_deg", "pitch_deg", "yaw_deg",
                                                    "u", "v", "w", "p", "q", "r", "depth")])
            if not state["guard"]:
                state["guard"] = io.guard(s, self.gcfg["margin"], self.gcfg["z_max"], self.gcfg.get("z_min"))
            state["last"] = s

        io.on_odom = on_odom
        outcome = "completed"
        seg_times = []
        try:
            io.spin_for(2.0)  # bag start-up, a pre-roll at neutral
            for sg in m["segments"]:
                state["seg"] = sg["name"]
                io.set_cmd(**io.neutral); io.set_cmd(**self.cfg["neutral"])
                cmd = {k: (math.radians(v) if k in ANGLE_KEYS else v) for k, v in sg["cmd"].items()}
                io.set_cmd(**cmd)
                t0 = io.now()
                print(f"  {sg['name']:<10} {sg['cmd'] or 'neutral'}", flush=True)
                ended_by = "time"
                while io.now() - t0 < sg["dur"]:
                    n0 = io.odom_count
                    io.spin_for(0.05)
                    if state["guard"]:
                        break
                    if io.odom_count != n0 and sg["until"] and self.until_met(sg["until"], state["last"]):
                        ended_by = "until"
                        break
                seg_times.append(dict(name=sg["name"], t0=t0, t1=io.now(), ended_by=ended_by))
                if state["guard"]:
                    io.stop_props()
                    outcome = f"guard: {state['guard']}"
                    print(f"  GUARD in {sg['name']}: {state['guard']}; propellers stopped", flush=True)
                    seg_times[-1]["ended_by"] = "guard"
                    break
            state["seg"] = "post"
            io.set_cmd(**io.neutral)
            io.spin_for(1.0)
        finally:
            io.on_odom = None
            try:
                io.stop_props()  # after Ctrl-C rclpy may be shut down; Unity zeroes
            except Exception:    # the props itself when commands stop (< 2 Hz)
                pass
            fcsv.close()
            self.stop_bag(bag)
        meta.update(outcome=outcome, segment_times=seg_times, wall_time=time.monotonic() - t_wall0,
                    finished=datetime.datetime.now().isoformat(timespec="seconds"))
        return meta


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config")
    ap.add_argument("--out")
    ap.add_argument("--only", help="regex on manoeuvre names")
    ap.add_argument("--resume", action="store_true", help="skip manoeuvres with a meta.json in --out")
    ap.add_argument("--dry-run", action="store_true", help="list what would be commanded; no ROS")
    a = ap.parse_args()

    with open(os.path.expanduser(a.config)) as f:
        cfg = yaml.safe_load(f)
    ms = build_manoeuvres(cfg)
    if a.only:
        ms = [m for m in ms if re.search(a.only, m["name"])]
    if a.dry_run:
        print(describe(ms, cfg))
        return 0

    import rclpy
    sys.path.insert(0, HERE)
    from vehicle_io import VehicleIO

    out = os.path.expanduser(a.out or os.path.join(
        "~/dev/traces/sysid", f"{cfg['platform']}_{datetime.datetime.now():%Y%m%d_%H%M%S}"))
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "config.yaml"), "w") as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    from vehicle_io import load_platform, platform_path
    try:
        from sam_diving_controller.Platform import unset_signs
    except ImportError:
        from vehicle_io import SignMap  # noqa: F401  (vehicle_io set up the path)
        from sam_diving_controller.Platform import unset_signs
    missing = unset_signs(load_platform(platform_path(cfg["platform"])))
    if missing:
        sys.exit(f"platform {cfg['platform']}: signs unset ({', '.join(missing)}); run the sign checks "
                 "and fill in the platform file first. Nothing was commanded.")
    rclpy.init()
    io = VehicleIO(cfg["platform"], name="excitation_runner")
    io.wait_ready()
    with open(os.path.join(out, "platform.yaml"), "w") as f:
        yaml.safe_dump(io.platform, f, sort_keys=False)
    vers = dict(smarc2=git_rev(os.path.join(HERE, "..")),
                smarc_modelling=git_rev(os.path.expanduser("~/dev/smarc_modelling")))
    man_path = os.path.join(out, "manifest.csv")
    new_manifest = not os.path.exists(man_path)
    man = open(man_path, "a", newline="")
    mw = csv.writer(man)
    if new_manifest:
        mw.writerow(["name", "group", "validation", "rep", "outcome", "started", "wall_time_s", "reset_error_m"])
    t_all = time.monotonic()
    try:
        for i, m in enumerate(ms, 1):
            mdir = os.path.join(out, m["name"])
            if a.resume and os.path.exists(os.path.join(mdir, "meta.json")):
                print(f"[{i}/{len(ms)}] {m['name']}: done before, skipped")
                continue
            if os.path.isdir(mdir):  # interrupted earlier: keep it aside, record again
                old = f"{mdir}.interrupted_{datetime.datetime.now():%H%M%S}"
                os.rename(mdir, old)
                print(f"[{i}/{len(ms)}] {m['name']}: partial run moved to {os.path.basename(old)}")
            print(f"[{i}/{len(ms)}] {m['name']} ({m['group']}{', validation' if m['validation'] else ''})",
                  flush=True)
            meta = Runner(cfg, out, io).run_one(m)
            meta["versions"] = vers
            os.makedirs(mdir, exist_ok=True)
            with open(os.path.join(mdir, "meta.json"), "w") as f:
                json.dump(meta, f, indent=1, default=str)
            err = meta.get("reset", {}).get("error")
            mw.writerow([m["name"], m["group"], int(m["validation"]), m["rep"], meta["outcome"], meta["started"],
                         f"{meta.get('wall_time', 0):.0f}",
                         f"{math.sqrt(sum(e * e for e in err)):.3f}" if err else ""])
            man.flush()
            print(f"  -> {meta['outcome']} ({meta.get('wall_time', 0):.0f} s)", flush=True)
    finally:
        try:
            io.stop_props()
        except Exception:
            pass
        man.close()
        total = time.monotonic() - t_all
        with open(os.path.join(out, "run.txt"), "a") as f:
            f.write(f"{datetime.datetime.now().isoformat(timespec='seconds')} {len(ms)} manoeuvres "
                    f"selected, total wall time {total:.0f} s, versions {vers}\n")
        print(f"total wall time {total / 60:.1f} min; output {out}")
        io.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
