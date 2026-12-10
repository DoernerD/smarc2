#!/usr/bin/env python3
"""
platform_sign_check.py: open-loop checks of the LCG, VBS and propeller signs.

Companion to tv_sign_check.py (thrust vector). Fills the sign entries of a
platform file (config/platform_<name>.yaml). Do not run the MPC node at the
same time: it publishes the same command topics.

Tests
  lcg    command 0, then 100, each held until the feedback settles.
         Reports feedback and pitch per phase. Answers: is the feedback
         inverted relative to the command, and which end does 100 move the
         mass to (nose down = forward, as in the model).
  vbs    command 0, then 100. Reports feedback and whether the vehicle
         rises or sinks.
  props  propeller 1 alone, then propeller 2 alone, at +RPM. Reports surge
         direction and roll direction for each.

Model conventions (SAM_casadi, body FRD) the results are compared with:
  LCG 100  -> mass forward -> nose DOWN (static pitch about -28 deg)
  VBS 100  -> tank full    -> heavier  -> SINKS
  +rpm     -> forward surge (u > 0)
  prop 1 alone at +rpm -> roll torque +K (FRD p > 0, starboard side down)
  prop 2 alone at +rpm -> roll torque -K (port side down)

Rate and angle conventions used here (same as tv_sign_check.py and the MPC):
  The IMU angular rate is taken as FLU: p = wx, q = -wy, r = -wz (FRD).
  Pitch change is measured by integrating q, so it does not depend on the
  IMU orientation's world frame. "nose up" = positive integrated q.
  Validate this once with `tv_sign_check.py --axis vertical`: on this sim
  +vertical is known to pitch the nose up, so that check must report
  flip_stern_command = False; if it does not, the IMU is not FLU and the
  pitch and roll directions below are reversed.

Usage (bash, workspace sourced, same ROS_DOMAIN_ID as the sim bridge):
  python3 platform_sign_check.py lcg
  python3 platform_sign_check.py vbs
  python3 platform_sign_check.py props
  python3 platform_sign_check.py all
Options: --robot sam_auv_v1 --settle 40 --rpm 300 --prop-time 8 --dry-run
"""

import argparse
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sam_msgs.msg import ThrusterAngles, ThrusterRPMs
from sensor_msgs.msg import Imu
from smarc_msgs.msg import PercentStamped, ThrusterRPM
from std_msgs.msg import Float32


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


def slope(ts, ys):
    """Least-squares slope of ys over ts."""
    n = len(ts)
    if n < 3:
        return float("nan")
    mt, my = mean(ts), mean(ys)
    den = sum((t - mt) ** 2 for t in ts)
    return sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / den if den > 0 else float("nan")


class Check(Node):
    def __init__(self, a):
        super().__init__("platform_sign_check", namespace=a.robot)
        self.a = a
        self.vbs_pub = self.create_publisher(PercentStamped, "core/vbs_cmd", 10)
        self.lcg_pub = self.create_publisher(PercentStamped, "core/lcg_cmd", 10)
        self.tv_pub = self.create_publisher(ThrusterAngles, "core/thrust_vector_cmd", 10)
        self.rpm1_pub = self.create_publisher(ThrusterRPM, "core/thruster1_cmd", 10)
        self.rpm2_pub = self.create_publisher(ThrusterRPM, "core/thruster2_cmd", 10)
        self.rpms_pub = self.create_publisher(ThrusterRPMs, "core/thruster_rpms_cmd", 10)
        self.create_subscription(Imu, a.imu_topic, self._imu, 50)
        self.create_subscription(PercentStamped, "core/lcg_fb", self._lcg, 10)
        self.create_subscription(PercentStamped, "core/vbs_fb", self._vbs, 10)
        self.create_subscription(Odometry, a.odom_topic, self._odom, 20)
        self.create_subscription(Float32, a.depth_topic, self._depth, 20)
        self.cmd = dict(vbs=50.0, lcg=50.0, rpm1=0, rpm2=0)
        self.log = []  # (t, kind, values)
        self.t0 = time.monotonic()

    # ---- inputs ----
    def _t(self):
        return time.monotonic() - self.t0

    def _imu(self, m):
        w = m.angular_velocity
        self.log.append((self._t(), "imu", (w.x, -w.y, -w.z)))  # FRD p, q, r
        q = m.orientation  # pitch as the IMU reports it, convention not assumed
        self.log.append((self._t(), "imu_pitch",
                         math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))))

    def _lcg(self, m):
        self.log.append((self._t(), "lcg_fb", m.value))

    def _vbs(self, m):
        self.log.append((self._t(), "vbs_fb", m.value))

    def _odom(self, m):
        self.log.append((self._t(), "odom", (m.pose.pose.position.z, m.twist.twist.linear.x)))

    def _depth(self, m):
        self.log.append((self._t(), "depth", m.data))

    # ---- outputs ----
    def publish(self):
        if self.a.dry_run:
            return
        stamp = self.get_clock().now().to_msg()
        v = PercentStamped(); v.header.stamp = stamp; v.value = float(self.cmd["vbs"])
        lc = PercentStamped(); lc.header.stamp = stamp; lc.value = float(self.cmd["lcg"])
        tv = ThrusterAngles(); tv.header.stamp = stamp
        r1 = ThrusterRPM(); r1.rpm = int(self.cmd["rpm1"])
        r2 = ThrusterRPM(); r2.rpm = int(self.cmd["rpm2"])
        rs = ThrusterRPMs(); rs.header.stamp = stamp
        rs.thruster_1_rpm, rs.thruster_2_rpm = r1.rpm, r2.rpm
        self.vbs_pub.publish(v); self.lcg_pub.publish(lc); self.tv_pub.publish(tv)
        self.rpm1_pub.publish(r1); self.rpm2_pub.publish(r2); self.rpms_pub.publish(rs)

    def hold(self, name, duration, settle_key=None):
        """Publish self.cmd for `duration` s, or until the feedback `settle_key`
        has moved less than 0.5 % over the last 3 s (after at least 5 s)."""
        self.get_logger().info(f"phase {name}: {self.cmd}")
        t_start = self._t()
        while self._t() - t_start < duration:
            self.publish()
            rclpy.spin_once(self, timeout_sec=0.05)
            if settle_key and self._t() - t_start > 5.0:
                fb = [(t, v) for t, k, v in self.log if k == settle_key and t > self._t() - 3.0]
                if len(fb) > 5 and max(v for _, v in fb) - min(v for _, v in fb) < 0.5:
                    break
        return (name, t_start, self._t())

    def window(self, phase, kind, tail=None):
        _, t0, t1 = phase
        if tail is not None:
            t0 = max(t0, t1 - tail)
        return [(t, v) for t, k, v in self.log if k == kind and t0 <= t <= t1]


def integrate(samples, idx):
    """Integral of component idx of IMU samples [(t, (p, q, r))] over time."""
    s = 0.0
    for (t0, v0), (t1, v1) in zip(samples, samples[1:]):
        s += 0.5 * (v0[idx] + v1[idx]) * (t1 - t0)
    return s


def report_lcg(n, ph0, ph100):
    print("\n=== LCG ===")
    fb0 = mean([v for _, v in n.window(ph0, "lcg_fb", tail=3)])
    fb100 = mean([v for _, v in n.window(ph100, "lcg_fb", tail=3)])
    dpitch = math.degrees(integrate(n.window(ph100, "imu"), 1))
    pr0 = mean([v for _, v in n.window(ph0, "imu_pitch", tail=3)])
    pr100 = mean([v for _, v in n.window(ph100, "imu_pitch", tail=3)])
    print(f"cmd   0 -> feedback {fb0:6.1f}   IMU-orientation pitch {pr0:+6.1f} deg (raw)   ({ph0[2]-ph0[1]:.0f} s)")
    print(f"cmd 100 -> feedback {fb100:6.1f}   IMU-orientation pitch {pr100:+6.1f} deg (raw)   ({ph100[2]-ph100[1]:.0f} s)")
    print(f"pitch change 0 -> 100 (integrated q, + = nose up): {dpitch:+.1f} deg")
    if math.isnan(fb0) or math.isnan(fb100):
        print("No LCG feedback received.")
    elif fb100 > fb0 + 20:
        print("Feedback follows the command: NOT inverted  ->  invert_lcg_feedback: false")
    elif fb100 < fb0 - 20:
        print("Feedback is inverted relative to the command  ->  invert_lcg_feedback: true")
    else:
        print("Feedback barely moved: cannot decide inversion. Increase --settle.")
    if abs(dpitch) < 2:
        print("Pitch change too small to decide which end is forward.")
    elif dpitch < 0:
        print("LCG 100 pitches the nose DOWN: 100 = mass forward, same as the model.")
    else:
        print("LCG 100 pitches the nose UP: 100 = mass aft, OPPOSITE to the model (command sign must flip).")


def report_vbs(n, ph0, ph100):
    print("\n=== VBS ===")
    for name, ph in (("0", ph0), ("100", ph100)):
        fb = mean([v for _, v in n.window(ph, "vbs_fb", tail=3)])
        od = n.window(ph, "odom", tail=10)
        dz = slope([t for t, _ in od], [v[0] for _, v in od])
        dp = n.window(ph, "depth", tail=10)
        dd = slope([t for t, _ in dp], [v for _, v in dp])
        print(f"cmd {name:>3} -> feedback {fb:6.1f}   odom dz/dt {dz:+.4f} m/s   depth d/dt {dd:+.4f} m/s"
              f"   ({ph[2]-ph[1]:.0f} s)")
    print("Read: depth increasing = sinking. Model: VBS 100 sinks, VBS 0 rises (or stays at the surface).")
    print("odom z: the sign of its vertical axis depends on the odom frame; use depth if they disagree.")


def report_prop(n, name, ph, model_roll):
    imu = n.window(ph, "imu")
    od = n.window(ph, "odom", tail=max(1.0, (ph[2] - ph[1]) / 2))
    u = mean([v[1] for _, v in od])
    p = mean([v[0] for _, v in imu])
    droll = math.degrees(integrate(imu, 0))
    surge = "FORWARD" if u > 0.01 else ("BACKWARD" if u < -0.01 else "none")
    roll = "starboard down (+p)" if droll > 0.5 else ("port down (-p)" if droll < -0.5 else "none")
    print(f"{name} alone at +{n.a.rpm} rpm: surge u = {u:+.3f} m/s ({surge}), mean p = {p:+.4f} rad/s, "
          f"roll change {droll:+.1f} deg ({roll}); model: forward, {model_roll}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("test", choices=["lcg", "vbs", "props", "all"])
    ap.add_argument("--robot", default="sam_auv_v1")
    ap.add_argument("--settle", type=float, default=40.0, help="max seconds per LCG/VBS phase")
    ap.add_argument("--rpm", type=int, default=300)
    ap.add_argument("--prop-time", type=float, default=8.0)
    ap.add_argument("--imu-topic", default="core/imu")
    ap.add_argument("--odom-topic", default="smarc/odom")
    ap.add_argument("--depth-topic", default="smarc/depth")
    ap.add_argument("--dry-run", action="store_true", help="publish nothing")
    a = ap.parse_args()

    rclpy.init()
    n = Check(a)
    res = {}
    try:
        n.hold("neutral", 5.0)
        if a.test in ("lcg", "all"):
            n.cmd.update(lcg=0.0); p0 = n.hold("lcg 0", a.settle, "lcg_fb")
            n.cmd.update(lcg=100.0); p100 = n.hold("lcg 100", a.settle, "lcg_fb")
            res["lcg"] = (p0, p100)
            n.cmd.update(lcg=50.0); n.hold("lcg back to 50", a.settle, "lcg_fb")
        if a.test in ("vbs", "all"):
            n.cmd.update(vbs=0.0); p0 = n.hold("vbs 0", a.settle, "vbs_fb")
            n.cmd.update(vbs=100.0); p100 = n.hold("vbs 100", a.settle, "vbs_fb")
            res["vbs"] = (p0, p100)
            n.cmd.update(vbs=50.0); n.hold("vbs back to 50", a.settle, "vbs_fb")
        if a.test in ("props", "all"):
            n.cmd.update(rpm1=a.rpm, rpm2=0); p1 = n.hold("prop 1", a.prop_time)
            n.cmd.update(rpm1=0, rpm2=0); n.hold("coast", 6.0)
            n.cmd.update(rpm1=0, rpm2=a.rpm); p2 = n.hold("prop 2", a.prop_time)
            res["props"] = (p1, p2)
    finally:
        n.cmd.update(rpm1=0, rpm2=0)
        for _ in range(10):
            n.publish()
            time.sleep(0.05)

    kinds = {k for _, k, _ in n.log}
    print(f"\nTopics received: {sorted(kinds) or 'none'}")
    if "lcg" in res:
        report_lcg(n, *res["lcg"])
    if "vbs" in res:
        report_vbs(n, *res["vbs"])
    if "props" in res:
        print("\n=== Propellers ===")
        report_prop(n, "prop 1", res["props"][0], "starboard down (+p)")
        report_prop(n, "prop 2", res["props"][1], "port down (-p)")
        print("Surge backward for a propeller -> its rpm sign is -1 on this platform.")
    print("\nConfirm by eye in Unity. Record the results in the platform file.")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
