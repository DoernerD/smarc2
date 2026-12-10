#!/usr/bin/env python3
"""
tv_sign_check.py: open-loop sign check for the thrust-vector commands.

Decides `flip_stern_command` and `flip_rudder_command` for the MPC
(DiveControllerMPC._map_actuator_commands). The MPC sends the model's
delta_s to thruster_vertical_radians and delta_r to
thruster_horizontal_radians, each negated if its flip flag is set.

Model convention (SAM_casadi, body FRD, after handoff 02):
  +delta_s -> propellers tilt UP, force DOWN at the stern -> nose UP (q > 0)
  +delta_r -> propellers swing to STARBOARD, force to PORT at the stern
              -> nose to STARBOARD (r > 0)

Procedure, per axis: RPM on with angle 0, then +angle, then -angle, each for
--phase seconds, then everything to zero. The script logs the IMU angular
rate, converts FLU -> FRD the same way the MPC does (q = -wy, r = -wz) and
compares mean(+angle) with mean(-angle). Drift cancels in that difference.

  flip_* = False if the vehicle responds like the model, True otherwise.

Do not run the MPC node at the same time (it publishes the same topics).
Confirm by eye in Unity: nose up/down, turn to starboard/port.

Usage (bash, workspace sourced):
  python3 tv_sign_check.py --axis vertical
  python3 tv_sign_check.py --axis horizontal
Options: --robot sam0 --angle 0.05 --rpm 400 --phase 4 --imu-topic core/imu --dry-run
"""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from sam_msgs.msg import ThrusterAngles, ThrusterRPMs
from sensor_msgs.msg import Imu
from smarc_msgs.msg import ThrusterRPM


class SignCheck(Node):
    def __init__(self, args):
        super().__init__("tv_sign_check", namespace=args.robot)
        self.args = args
        self.tv_pub = self.create_publisher(ThrusterAngles, "core/thrust_vector_cmd", 10)
        self.rpm1_pub = self.create_publisher(ThrusterRPM, "core/thruster1_cmd", 10)
        self.rpm2_pub = self.create_publisher(ThrusterRPM, "core/thruster2_cmd", 10)
        self.rpms_pub = self.create_publisher(ThrusterRPMs, "core/thruster_rpms_cmd", 10)
        self.create_subscription(Imu, args.imu_topic, self._imu_cb, 50)
        self.samples = []  # (phase, wx, wy, wz)
        self.phase = None

    def _imu_cb(self, msg):
        if self.phase is not None:
            w = msg.angular_velocity
            self.samples.append((self.phase, w.x, w.y, w.z))

    def command(self, angle, rpm):
        tv = ThrusterAngles()
        tv.header.stamp = self.get_clock().now().to_msg()
        if self.args.axis == "vertical":
            tv.thruster_vertical_radians, tv.thruster_horizontal_radians = angle, 0.0
        else:
            tv.thruster_vertical_radians, tv.thruster_horizontal_radians = 0.0, angle
        r = ThrusterRPM()
        r.rpm = int(rpm)
        rs = ThrusterRPMs()
        rs.header.stamp = tv.header.stamp
        rs.thruster_1_rpm = rs.thruster_2_rpm = int(rpm)
        if self.args.dry_run:
            return
        self.tv_pub.publish(tv)
        self.rpm1_pub.publish(r)
        self.rpm2_pub.publish(r)
        self.rpms_pub.publish(rs)

    def run_phase(self, name, angle, rpm, duration):
        self.get_logger().info(f"phase {name}: {self.args.axis}={angle:+.3f} rad, rpm={rpm}")
        self.phase = name
        t_end = time.monotonic() + duration
        while time.monotonic() < t_end:
            self.command(angle, rpm)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.phase = None


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--axis", choices=["vertical", "horizontal"], required=True)
    ap.add_argument("--robot", default="sam0")
    ap.add_argument("--angle", type=float, default=0.05, help="rad, applied as +angle then -angle")
    ap.add_argument("--rpm", type=int, default=400)
    ap.add_argument("--phase", type=float, default=4.0, help="seconds per phase")
    ap.add_argument("--imu-topic", default="core/imu", help="relative to the robot namespace")
    ap.add_argument("--dry-run", action="store_true", help="log only, publish nothing")
    args = ap.parse_args()

    rclpy.init()
    node = SignCheck(args)
    try:
        node.run_phase("zero", 0.0, args.rpm, args.phase)
        node.run_phase("plus", +args.angle, args.rpm, args.phase)
        node.run_phase("minus", -args.angle, args.rpm, args.phase)
    finally:
        for _ in range(10):
            node.command(0.0, 0)
            time.sleep(0.05)

    # FLU -> FRD as in DiveControllerMPC.convert_flu_to_frd: q = -wy, r = -wz
    idx, rate, model_sign = (2, "q (pitch rate, FRD, + = nose up)", "nose UP") if args.axis == "vertical" \
        else (3, "r (yaw rate, FRD, + = starboard)", "STARBOARD")
    per_phase = {p: mean([-s[idx] for s in node.samples if s[0] == p]) for p in ("zero", "plus", "minus")}
    counts = {p: sum(1 for s in node.samples if s[0] == p) for p in per_phase}
    diff = per_phase["plus"] - per_phase["minus"]
    flag = "flip_stern_command" if args.axis == "vertical" else "flip_rudder_command"

    print(f"\n{args.axis} thrust vector, angle +/-{args.angle} rad, rpm {args.rpm}")
    print(f"IMU samples per phase: {counts}")
    for p, v in per_phase.items():
        print(f"  mean {rate} [{p:>5}]: {v:+.4f} rad/s")
    print(f"  plus - minus: {diff:+.4f} rad/s")
    if not node.samples:
        print(f"No IMU data on /{args.robot}/{args.imu_topic}. Check the topic; decide from what you saw.")
    elif math.isnan(diff) or abs(diff) < 1e-3:
        print("Response too small to decide. Increase --rpm, --angle or --phase.")
    elif diff > 0:
        print(f"+{args.axis} gives {model_sign} like the model  ->  {flag} = False")
    else:
        print(f"+{args.axis} gives the opposite of the model ({model_sign} expected)  ->  {flag} = True")
    print("Confirm by eye before setting the flag. This assumes the IMU reports FLU rates.")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
