#!/usr/bin/env python3
"""
sim_reset.py: put the Unity vehicle at a pose with neutral actuators, at rest.

  python3 sim_reset.py                      # the platform's spawn pose
  python3 sim_reset.py --pose 4.5 0 1.2 0   # x y z yaw_deg in mocap (z down)
  options: --platform sim --vbs 50 --lcg 50 --timeout 60 --tol 0.1 --dry-run

Teleports through /<robot>/teleport (ENU, odom frame), commands the actuators
(default: the platform's neutral_actuators, stern/rudder 0, rpm 0), waits until
the actuator feedback matches the command and the vehicle is at rest, and
repeats the teleport with the offset subtracted if it settled more than --tol
from the target (each teleport resets Unity's actuator joints, so the vehicle
drifts while they recover). Prints the pose read back from odometry.

Exit status: 0 settled within tolerance, 1 not settled or outside tolerance.
"""

import argparse
import sys

import rclpy

from vehicle_io import VehicleIO


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--platform", default="sim")
    ap.add_argument("--pose", nargs=4, type=float, metavar=("X", "Y", "Z", "YAW_DEG"))
    ap.add_argument("--vbs", type=float)
    ap.add_argument("--lcg", type=float)
    ap.add_argument("--timeout", type=float, default=60.0, help="per teleport, s of sim time")
    ap.add_argument("--tol", type=float, default=0.1, help="position tolerance, m")
    ap.add_argument("--iterations", type=int, default=3)
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    rclpy.init()
    io = VehicleIO(a.platform, name="sim_reset", dry_run=a.dry_run)
    if "spawn" not in io.platform:
        sys.exit(f"{io.pfile} has no spawn pose: this platform cannot be reset")
    sp = io.platform["spawn"]["mocap"]
    pose = dict(x=sp["x"], y=sp["y"], z=sp["z"], yaw_deg=sp.get("yaw_deg", 0.0))
    if a.pose:
        pose = dict(zip(("x", "y", "z", "yaw_deg"), a.pose))
    act = dict(io.neutral)
    if a.vbs is not None:
        act["vbs"] = a.vbs
    if a.lcg is not None:
        act["lcg"] = a.lcg
    if a.dry_run:
        print(f"dry run: would teleport to {pose} (mocap) with actuators {act}, up to {a.iterations} times")
        return 0
    io.wait_ready()
    res = io.reset(pose, act, timeout=a.timeout, pos_tol=a.tol, iterations=a.iterations)
    s = res["state"]
    print(f"target  x {pose['x']:.3f}  y {pose['y']:.3f}  z {pose['z']:.3f}  yaw {pose['yaw_deg']:.1f}")
    print(f"read    x {s['x']:.3f}  y {s['y']:.3f}  z {s['z']:.3f}  yaw {s['yaw_deg']:.1f}  "
          f"pitch {s['pitch_deg']:+.2f}  roll {s['roll_deg']:+.2f}  depth {s['depth']:.3f}")
    print(f"speeds  u {s['u']:+.4f} v {s['v']:+.4f} w {s['w']:+.4f}  p {s['p']:+.4f} q {s['q']:+.4f} r {s['r']:+.4f}")
    print(f"feedback vbs {res['fb']['vbs']:.1f} lcg {res['fb']['lcg']:.1f}; settled={res['settled']} "
          f"after {res['iterations']} teleport(s), {res['time']:.1f} s")
    ok = res["settled"] and max(abs(e) for e in res["error"]) <= a.tol
    io.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
