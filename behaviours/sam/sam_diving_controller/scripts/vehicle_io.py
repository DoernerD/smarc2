#!/usr/bin/env python3
"""
vehicle_io.py: open-loop vehicle access shared by sim_reset.py and
excitation_runner.py.

- State in the controller's frames: position and orientation in the mocap frame
  (world_prefix + "mocap", z down), body velocities in FRD. Same conversion as
  DiveControllerMPC: the odometry pose is mapped into mocap with the TF
  <odom_frame> -> mocap, the twist is body FLU and is turned into FRD.
- Commands in the model convention (SAM_casadi): VBS/LCG in %, stern/rudder
  in rad, rpm. The platform signs (config/platform_<name>.yaml) are applied on
  the way out and on the feedback coming in, as in the controller.
- Reset (sim only): teleport through /<robot>/teleport, hold actuators at a
  given setting, wait until feedback and motion settle, correct the pose.
- Wall guard: hull end points (bow and stern) against the platform walls minus
  a margin, and a depth limit.

Not a ROS package module on purpose: scripts/ is not installed as Python;
the scripts next to this file import it from their own directory.
"""

import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sam_msgs.msg import ThrusterAngles, ThrusterRPMs
from scipy.spatial.transform import Rotation as R
from smarc_msgs.msg import PercentStamped, ThrusterFeedback, ThrusterRPM
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener

try:
    from sam_diving_controller.Platform import SignMap, load_platform
except ImportError:  # workspace not sourced: use the source tree
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    from sam_diving_controller.Platform import SignMap, load_platform

CONFIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config")
ACT_KEYS = ["vbs", "lcg", "stern", "rudder", "rpm1", "rpm2"]
HALF_LENGTH = 0.75  # m, CO to bow / stern end, for the wall guard

CSV_COLUMNS = (
    ["t", "seg", "guard"]
    + [f"cmd_{k}" for k in ACT_KEYS]
    + ["fb_vbs", "fb_lcg", "fb_rpm1", "fb_rpm2"]
    + ["x", "y", "z", "qw", "qx", "qy", "qz", "roll_deg", "pitch_deg", "yaw_deg"]
    + ["u", "v", "w", "p", "q", "r", "depth"]
)


def platform_path(name_or_file):
    if os.path.isfile(os.path.expanduser(name_or_file)):
        return os.path.expanduser(name_or_file)
    return os.path.join(CONFIG_DIR, f"platform_{name_or_file}.yaml")


def quat_flu_to_frd(q_wxyz):
    """[w, x, y, z] of a FLU body -> [w, x, y, z] of the FRD body (x Rx(180))."""
    r = R.from_quat([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]]) * R.from_euler("x", 180, degrees=True)
    x, y, z, w = r.as_quat()
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    return np.array([w, x, y, z])


class VehicleIO(Node):
    def __init__(self, platform="sim", name="vehicle_io", dry_run=False):
        self.pfile = platform_path(platform)
        self.platform = load_platform(self.pfile)
        p = self.platform
        super().__init__(name, namespace=p["robot_name"],
                         parameter_overrides=[Parameter("use_sim_time", value=bool(p.get("use_sim_time", False)))])
        self.signs = SignMap(p)
        self.dry_run = dry_run
        self.mocap_frame = p.get("world_prefix", "") + "mocap"
        self.odom_frame = p.get("odom_frame", "")
        self.walls = p["walls"]
        self.neutral = dict(vbs=50.0, lcg=50.0, stern=0.0, rudder=0.0, rpm1=0.0, rpm2=0.0)
        self.neutral.update(p.get("neutral_actuators", {}))
        self.cmd = dict(self.neutral)

        self.pub = {
            "vbs": self.create_publisher(PercentStamped, "core/vbs_cmd", 10),
            "lcg": self.create_publisher(PercentStamped, "core/lcg_cmd", 10),
            "tv": self.create_publisher(ThrusterAngles, "core/thrust_vector_cmd", 10),
            "rpm1": self.create_publisher(ThrusterRPM, "core/thruster1_cmd", 10),
            "rpm2": self.create_publisher(ThrusterRPM, "core/thruster2_cmd", 10),
            "rpms": self.create_publisher(ThrusterRPMs, "core/thruster_rpms_cmd", 10),
        }
        self.teleport_pub = self.create_publisher(PoseStamped, "teleport", 10)
        self.fb = dict(vbs=float("nan"), lcg=float("nan"), rpm1=float("nan"), rpm2=float("nan"))
        self.depth = float("nan")
        self.odom = None
        self.odom_count = 0
        self.on_odom = None  # callback(state) for recorders
        self.create_subscription(Odometry, "smarc/odom", self._odom_cb, 20)
        self.create_subscription(PercentStamped, "core/vbs_fb",
                                 lambda m: self.fb.__setitem__("vbs", self.signs.vbs_fb(m.value)), 10)
        self.create_subscription(PercentStamped, "core/lcg_fb",
                                 lambda m: self.fb.__setitem__("lcg", self.signs.lcg_fb(m.value)), 10)
        self.create_subscription(ThrusterFeedback, "core/thruster1_fb",
                                 lambda m: self.fb.__setitem__("rpm1", self.signs.rpm1(m.rpm.rpm)), 10)
        self.create_subscription(ThrusterFeedback, "core/thruster2_fb",
                                 lambda m: self.fb.__setitem__("rpm2", self.signs.rpm2(m.rpm.rpm)), 10)
        self.create_subscription(Float32, "smarc/depth", lambda m: setattr(self, "depth", m.data), 20)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.T_odom_mocap = None  # (R, t): p_odom = R p_mocap + t

    # ------------------------------------------------------------ time, spin
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds, publish=True):
        """Spin for `seconds` of node time (sim time on the sim), publishing
        the current command at about 10 Hz."""
        t_end = self.now() + seconds
        next_pub = 0.0
        while rclpy.ok() and self.now() < t_end:
            if publish and time.monotonic() >= next_pub:
                self.publish()
                next_pub = time.monotonic() + 0.1
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_ready(self, timeout=20.0):
        """Wait (wall time) for odometry, feedback, the mocap TF and the clock."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.T_odom_mocap is None:
                self._lookup_mocap()
            if self.odom is not None and self.T_odom_mocap is not None and self.now() > 0:
                return True
        missing = [n for n, ok in (("odometry", self.odom is not None),
                                   (f"TF {self.odom_frame} -> {self.mocap_frame}", self.T_odom_mocap is not None),
                                   ("clock", self.now() > 0)) if not ok]
        raise RuntimeError(f"not ready after {timeout:.0f} s: no {', '.join(missing)}")

    def _lookup_mocap(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.mocap_frame, rclpy.time.Time())
        except Exception:
            return
        tr, ro = tf.transform.translation, tf.transform.rotation
        self.T_odom_mocap = (R.from_quat([ro.x, ro.y, ro.z, ro.w]), np.array([tr.x, tr.y, tr.z]))

    # ------------------------------------------------------------ state
    def _odom_cb(self, m):
        self.odom = m
        self.odom_count += 1
        if self.on_odom is not None and self.T_odom_mocap is not None:
            self.on_odom(self.state())

    def state(self):
        """Current state: dict with t, x y z (mocap), q (FRD in mocap, wxyz),
        roll/pitch/yaw (deg), u v w p q r (FRD), depth."""
        m = self.odom
        rot, t = self.T_odom_mocap
        pp, o = m.pose.pose.position, m.pose.pose.orientation
        pos = rot.inv().apply(np.array([pp.x, pp.y, pp.z]) - t)
        r_flu = rot.inv() * R.from_quat([o.x, o.y, o.z, o.w])
        x, y, z, w = r_flu.as_quat()
        q = quat_flu_to_frd([w, x, y, z])
        rr = R.from_quat([q[1], q[2], q[3], q[0]])
        yaw, pitch, roll = rr.as_euler("ZYX", degrees=True)
        lin, ang = m.twist.twist.linear, m.twist.twist.angular
        return dict(t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                    x=pos[0], y=pos[1], z=pos[2], qw=q[0], qx=q[1], qy=q[2], qz=q[3],
                    roll_deg=roll, pitch_deg=pitch, yaw_deg=yaw,
                    u=lin.x, v=-lin.y, w=-lin.z, p=ang.x, q=-ang.y, r=-ang.z, depth=self.depth)

    def hull_points(self, s):
        """Bow and stern positions in mocap for state s."""
        rr = R.from_quat([s["qx"], s["qy"], s["qz"], s["qw"]])
        c = np.array([s["x"], s["y"], s["z"]])
        return [c + rr.apply([HALF_LENGTH, 0, 0]), c + rr.apply([-HALF_LENGTH, 0, 0])]

    def guard(self, s, margin, z_max, z_min=None):
        """'' if inside the safe box, else a reason. The box is the platform
        walls shrunk by `margin` in x and y; z must stay in [z_min, z_max]
        (mocap, z down; z_min defaults to the top wall)."""
        w = self.walls
        z_min = w["z"][0] if z_min is None else z_min
        for name, pt in zip(("bow", "stern"), self.hull_points(s)):
            if pt[0] < w["x"][0] + margin or pt[0] > w["x"][1] - margin:
                return f"{name} x {pt[0]:.2f} within {margin} m of an x wall"
            if pt[1] < w["y"][0] + margin or pt[1] > w["y"][1] - margin:
                return f"{name} y {pt[1]:.2f} within {margin} m of a y wall"
            if pt[2] > z_max:
                return f"{name} z {pt[2]:.2f} below depth limit {z_max}"
            if pt[2] < z_min:
                return f"{name} z {pt[2]:.2f} above top limit {z_min}"
        return ""

    # ------------------------------------------------------------ commands
    def set_cmd(self, **kw):
        for k, v in kw.items():
            if k not in ACT_KEYS:
                raise KeyError(f"unknown actuator {k}")
            self.cmd[k] = float(v)

    def publish(self):
        if self.dry_run:
            return
        c, s = self.cmd, self.signs
        stamp = self.get_clock().now().to_msg()
        v = PercentStamped(); v.header.stamp = stamp; v.value = s.vbs_cmd(c["vbs"])
        lc = PercentStamped(); lc.header.stamp = stamp; lc.value = s.lcg_cmd(c["lcg"])
        tv = ThrusterAngles(); tv.header.stamp = stamp
        tv.thruster_vertical_radians = float(s.stern(c["stern"]))
        tv.thruster_horizontal_radians = float(s.rudder(c["rudder"]))
        r1 = ThrusterRPM(); r1.rpm = int(round(s.rpm1(c["rpm1"])))
        r2 = ThrusterRPM(); r2.rpm = int(round(s.rpm2(c["rpm2"])))
        rs = ThrusterRPMs(); rs.header.stamp = stamp
        rs.thruster_1_rpm, rs.thruster_2_rpm = r1.rpm, r2.rpm
        self.pub["vbs"].publish(v); self.pub["lcg"].publish(lc); self.pub["tv"].publish(tv)
        self.pub["rpm1"].publish(r1); self.pub["rpm2"].publish(r2); self.pub["rpms"].publish(rs)

    def stop_props(self):
        self.set_cmd(rpm1=0, rpm2=0)
        for _ in range(5):
            self.publish()
            rclpy.spin_once(self, timeout_sec=0.02)

    # ------------------------------------------------------------ teleport / reset
    def teleport(self, x, y, z, yaw_deg=0.0):
        """Teleport to a mocap pose (z down, level, heading yaw_deg in mocap).
        The teleporter takes ENU in the odom frame (frame_id must contain
        'odom'); the pose is converted with the TF odom -> mocap."""
        rot, t = self.T_odom_mocap
        p = rot.apply([x, y, z]) + t
        r_frd = R.from_euler("ZYX", [yaw_deg, 0, 0], degrees=True)
        r_flu = rot * r_frd * R.from_euler("x", 180, degrees=True)
        qx, qy, qz, qw = r_flu.as_quat()
        m = PoseStamped()
        m.header.frame_id = f"{self.platform['robot_name']}_odom"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
        m.pose.orientation.x, m.pose.orientation.y = float(qx), float(qy)
        m.pose.orientation.z, m.pose.orientation.w = float(qz), float(qw)
        if not self.dry_run:
            self.teleport_pub.publish(m)
        return m

    def settled(self, window, tol):
        """True if over the last `window` s of samples the actuator feedback
        has stopped moving (range < tol['act_rate'] %), is within tol['act']
        of the command, and speeds are below tol['lin'] m/s and tol['ang'] rad/s."""
        samples = self._settle_log
        if not samples or samples[-1][0] - samples[0][0] < window:
            return False
        recent = [s for s in samples if s[0] >= samples[-1][0] - window]
        for k in ("vbs", "lcg"):
            vals = [fb[k] for _, _, fb in recent]
            # Moving less than tol['act_rate'] over the window and near the command.
            # Not exact: in Unity, gravity along the LCG rail offsets it by ~1 % per 2 deg of pitch.
            if max(vals) - min(vals) > tol["act_rate"] or abs(vals[-1] - self.cmd[k]) > tol["act"]:
                return False
        for _, st, fb in recent:
            if math.sqrt(st["u"] ** 2 + st["v"] ** 2 + st["w"] ** 2) > tol["lin"]:
                return False
            if max(abs(st["p"]), abs(st["q"]), abs(st["r"])) > tol["ang"]:
                return False
        return True

    def reset(self, pose, actuators=None, timeout=60.0, window=2.0, pos_tol=0.1, iterations=3,
              tol=None, log=print):
        """Teleport to `pose` = dict(x, y, z, yaw_deg) in mocap and hold the
        actuators at `actuators` (default: the platform's neutral) until
        settled. A teleport resets the actuator joints in Unity (VBS near
        empty, LCG kicked), so the vehicle moves while they recover; if it
        settles more than pos_tol from the target, teleport again with the
        observed offset subtracted. Returns a dict describing the result."""
        tol = tol or {"act": 5.0, "act_rate": 0.3, "lin": 0.01, "ang": 0.01}
        self.set_cmd(**self.neutral)   # props stopped, angles zero
        self.set_cmd(**(actuators or {}))
        target = np.array([pose["x"], pose["y"], pose["z"]], float)
        # Unity: the joint reset makes the vehicle rise ~0.3 m before it settles
        # at neutral; the platform's teleport_rise pre-aims the first teleport.
        aim = target + np.array([0.0, 0.0, float(self.platform.get("teleport_rise", 0.0))])
        t_start = self.now()
        result = {}
        for it in range(1, iterations + 1):
            self.publish()
            self.teleport(*aim, pose.get("yaw_deg", 0.0))
            self.spin_for(0.5)
            self._settle_log = []
            t_it = self.now()
            ok = False
            while self.now() - t_it < timeout:
                n0 = self.odom_count
                self.spin_for(0.1)
                if self.odom_count != n0:
                    s = self.state()
                    self._settle_log.append((self.now(), s, dict(self.fb)))
                    self._settle_log = [e for e in self._settle_log if e[0] >= self.now() - window - 0.5]
                    if self.settled(window, tol):
                        ok = True
                        break
            s = self.state()
            pos = np.array([s["x"], s["y"], s["z"]])
            err = pos - target
            result = dict(settled=ok, iterations=it, error=err.tolist(), state=s, fb=dict(self.fb),
                          time=self.now() - t_start)
            log(f"reset {it}: settled={ok} after {self.now() - t_it:.1f} s, pos ({pos[0]:.2f}, {pos[1]:.2f}, "
                f"{pos[2]:.2f}), error {np.linalg.norm(err):.3f} m, pitch {s['pitch_deg']:+.1f} deg, "
                f"vbs {self.fb['vbs']:.1f} lcg {self.fb['lcg']:.1f}")
            if np.linalg.norm(err) <= pos_tol:
                break
            aim = aim - err
        return result


def load_yaml(path):
    with open(os.path.expanduser(path)) as f:
        return yaml.safe_load(f)
