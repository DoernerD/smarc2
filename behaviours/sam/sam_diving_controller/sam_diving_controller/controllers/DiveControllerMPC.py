#!/usr/bin/python3
"""ROS wrapper of the MPCC path-following controller.

The control logic is smarc_modelling.control.mpcc_controller.MPCCController
(also driven by the Python closed-loop simulation). This class does the ROS
side: parameters, mission states, message conversion (FLU -> FRD), platform
signs, publishing, the trace file and the convenience topics.
"""

import atexit
import csv
import os
import time

import numpy as np
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation as R
from smarc_control_msgs.msg import ControlInput
from smarc_modelling.control.mpcc_config import load_config
from smarc_modelling.control.mpcc_controller import TRACE_HEADER, MPCCController

from sam_diving_controller.controllers.DiveControllerInterface import (
    DiveControllerInterface,
)
from sam_diving_controller.IDivePub import ActuatorStates, MissionStates
from sam_diving_controller.Platform import SignMap, platform_from_node, unset_signs


class DiveControllerMPC(DiveControllerInterface):
    def __init__(
        self, node, dive_pub, dive_sub, param, ref_is_trajectory=False, rate=0.1
    ):
        self._node = node
        self._dive_sub = dive_sub
        self._dive_pub = dive_pub
        self.param = param
        self._dt = rate

        super().__init__(
            self._node, self._dive_pub, self._dive_sub, self.param, self._dt
        )

        self._current_state = None
        self._current_state_in_mocap = None
        self._current_control = None
        self._ref = None
        self._input = None
        self._control_ref = None
        self.waypoint = None
        self.ref_is_traj = ref_is_trajectory

        # MPCC configuration (smarc_modelling control/config/mpcc_default.yaml),
        # optionally merged with a user file and ';'-separated dotted overrides.
        self._node.declare_parameter("mpcc_config", "")
        self._node.declare_parameter("mpcc_overrides", "")
        cfg_path = self._node.get_parameter("mpcc_config").get_parameter_value().string_value
        cfg_over = self._node.get_parameter("mpcc_overrides").get_parameter_value().string_value
        # mpcc_mode: "path" (default) or "area_turn"; a config file's `mode:` key also selects it.
        self._node.declare_parameter("mpcc_mode", "")
        # mission: a mission file or a name in smarc_modelling control/missions/
        # (smarc_modelling.control.mission): a sequence of path and area-turn
        # segments in one controller. Set, it replaces mpcc_mode/mpcc_config.
        self._node.declare_parameter("mission", "")
        self.mission = self._node.get_parameter("mission").get_parameter_value().string_value or None
        mode = self._node.get_parameter("mpcc_mode").get_parameter_value().string_value or None
        self.cfg = load_config(cfg_path or None, [o for o in cfg_over.split(";") if o.strip()], kind=mode)
        self.area_mode = self.cfg.get("mode") == "area_turn"
        self._loginfo(f"MPCC mode: {self.cfg.get('mode')}")
        self._loginfo(f"MPCC config: {cfg_path or 'default'}; overrides: {cfg_over or 'none'}")

        # Rebuild the solver even if a build for these settings exists.
        self._node.declare_parameter("build_ocp", False)
        build = self._node.get_parameter("build_ocp").get_parameter_value().bool_value

        # Platform: frames, actuator signs, tank walls (config/platform_<name>.yaml).
        self.platform = platform_from_node(self._node)
        self._signs = SignMap(self.platform)
        self._unset_signs = unset_signs(self.platform)
        if self._unset_signs:
            self._node.get_logger().error(
                f"Platform signs unset: {', '.join(self._unset_signs)}. "
                "The controller will not engage the actuators until they are set.")
        self._loginfo(f"Platform signs: {self.platform['signs']}")

        # Path interpolator per axis: cubic (not-a-knot) or pchip.
        interps = []
        for ax in "xyz":
            self._node.declare_parameter(f"mpcc_{ax}_interpolator", "cubic")
            interps.append(self._node.get_parameter(
                f"mpcc_{ax}_interpolator").get_parameter_value().string_value)

        # Model parameter set: the launch's model_params, else the platform's
        # (default | sim | file; smarc_modelling vehicles/params/sam_<set>.yaml).
        self._node.declare_parameter("model_params", "")
        model_params = (self._node.get_parameter("model_params").get_parameter_value().string_value
                        or self.platform.get("model_params", "default"))
        self._loginfo(f"Model parameter set: {model_params}")

        log_fns = {"info": self._loginfo, "warn": self._logwarn, "info_once": self._loginfo_once}
        if self.mission:
            # As in area mode, the trajectory from the path client only starts
            # the mission; the segments come from the mission file.
            from smarc_modelling.control.mission import MissionController
            self.ctrl = MissionController(
                self.mission, walls=self.platform.get("walls"), limits=self.platform, build=build, rate=self._dt,
                log=lambda level, msg: log_fns[level](msg), model_params=model_params)
            self.area_mode = True          # completion is reported like an area turn
            self._loginfo(f"Mission {self.mission}: " + ", ".join(
                s["type"] for s in self.ctrl.mission["segments"]))
        elif self.area_mode:
            # The trajectory from the path client only starts the mission; the
            # task (centre, radius, heading change, depth) comes from the config.
            from smarc_modelling.control.area_turn_controller import AreaTurnController
            self.ctrl = AreaTurnController(
                self.cfg, walls=self.platform.get("walls"), limits=self.platform, build=build, rate=self._dt,
                log=lambda level, msg: log_fns[level](msg), model_params=model_params)
        else:
            self.ctrl = MPCCController(
                self.cfg, walls=self.platform.get("walls"), limits=self.platform, build=build, rate=self._dt,
                interpolators=interps, ref_is_trajectory=ref_is_trajectory,
                log=lambda level, msg: log_fns[level](msg), model_params=model_params)
        self.ctrl.tv_map = lambda stern, rudder: (self._signs.stern(stern), self._signs.rudder(rudder))
        self.N_horizon = self.ctrl.N_horizon
        self.nmpc = self.ctrl.nmpc

        # Named actuator states (model convention):
        #   neutral   idle before the mission starts, holds depth: the config's
        #             `neutral` with VBS/LCG from the platform's trim
        #             (neutral_actuators). Sent from here until the trigger.
        #   emergency on solver failure, VBS 0: floats up (cfg failure.emergency,
        #             published by the controller on failed ticks).
        self.neutral = dict(self.ctrl.neutral)
        self.neutral.update({k: float(v) for k, v in (self.platform.get("neutral_actuators") or {}).items()})
        self.emergency = dict(self.ctrl.emergency)
        # End of the mission (COMPLETED or CANCELLED): the platform's
        # end_of_mission, "neutral" (hold depth; sim) or "emergency" (float up;
        # the real vehicle, the old behaviour). Solver failures always send the
        # emergency state.
        eom = self.platform.get("end_of_mission", "emergency")
        if eom not in ("neutral", "emergency"):
            raise ValueError(f"platform end_of_mission {eom!r}: neutral | emergency")
        self.end_state = self.neutral if eom == "neutral" else self.emergency
        self._loginfo(f"Actuator states: neutral {self.neutral}; emergency {self.emergency}; "
                      f"end of mission: {eom}")
        # Trace rows after the mission ended (state only, no solve), for this long.
        self._node.declare_parameter("post_trace_s", 60.0)
        self._post_trace_s = self._node.get_parameter("post_trace_s").get_parameter_value().double_value
        self._end_t0 = None
        # DivePub starts from the legacy vbs_u_neutral parameter (0.0 = VBS
        # empty, which made the vehicle rise while waiting for the trigger).
        # Load the neutral state instead; DivePub publishes it every tick.
        if not self._unset_signs:
            self.set_publishers(self.neutral)

        self._prev_commanding = False
        self._loginfo("Dive Controller created")

        # Log reference vs state every `throttle` successful ticks.
        self._node.declare_parameter("debug_print_ref_state", False)
        self._print_ref_state_debug = self._node.get_parameter(
            "debug_print_ref_state").get_parameter_value().bool_value
        self._node.declare_parameter("debug_print_ref_state_throttle", 10)
        self._print_ref_state_period = max(1, int(self._node.get_parameter(
            "debug_print_ref_state_throttle").get_parameter_value().integer_value))
        self._print_ref_state_throttle = 0

        # Per-tick CSV trace (TRACE_HEADER columns), flushed every row.
        self._node.declare_parameter("debug_trace_csv_path", "")
        self._debug_trace_csv_path = self._node.get_parameter(
            "debug_trace_csv_path").get_parameter_value().string_value
        self._trace_file = None
        self._trace_writer = None
        self._trace_t0 = None
        if self._debug_trace_csv_path:
            self._open_trace_csv(self._debug_trace_csv_path)

    # Controller state, for the convenience publisher and tools.
    theta = property(lambda self: self.ctrl.theta)
    v_theta = property(lambda self: self.ctrl.v_theta)
    simU = property(lambda self: self.ctrl.simU)
    pred_mpc = property(lambda self: self.ctrl.pred_mpc)
    ref = property(lambda self: self.ctrl.ref)

    def update(self):
        mission_state = self._dive_sub.get_mission_state()

        has_ref = self.get_reference()
        commanding = (mission_state == MissionStates.RUNNING) and has_ref

        # Marker for mission start and end
        if commanding != self._prev_commanding:
            self._dive_pub.publish_mission_event(commanding, mission_state)
            self._prev_commanding = commanding

        if mission_state == MissionStates.RECEIVED:
            self._loginfo_once("Mission Received")
            self._set_actuators_neutral()
            return

        # After the mission: the platform's end-of-mission state.
        if mission_state == MissionStates.COMPLETED:
            self._loginfo_once("Mission Complete")
            self._set_actuators_end()
            return

        if mission_state == MissionStates.CANCELLED:
            self._loginfo_once("Mission Cancelled")
            self._set_actuators_end()
            return

        # Refuse to drive actuators whose sign on this platform is unknown.
        if self._unset_signs:
            self._node.get_logger().error(
                f"Not engaging: platform signs unset: {', '.join(self._unset_signs)}",
                throttle_duration_sec=5.0)
            self._set_actuators_neutral()
            return

        # Engage actuators in case they were off before.
        self._dive_pub.set_actuator_states(ActuatorStates.ENGAGED, "DC")

        if not has_ref:
            # Waiting for the trigger: hold depth.
            if not self.ctrl.initialized:
                self.set_publishers(self.neutral)
            return

        self._current_state_in_mocap = self._dive_sub.get_states_in_mocap()
        if self._current_state_in_mocap is None:
            self._loginfo("No state available yet.")
            return

        self._current_state = self.convert_flu_to_frd(self._current_state_in_mocap, True)
        self._current_control = self._dive_sub.get_control_input()

        x13 = self._odom_to_x13(self._current_state)
        vbs = self._signs.vbs_fb(self._current_control["vbs"])
        lcg = self._signs.lcg_fb(self._current_control["lcg"])

        trace_time = None
        if self._trace_writer is not None:
            def trace_time():
                now = time.time()
                return (now - self._trace_t0 if self._trace_t0 is not None else 0.0), now

        res = self.ctrl.step(x13, vbs, lcg, trace_time=trace_time, debug=self._print_ref_state_debug)

        # res.command is what to publish: the solution, clipped to the actuator
        # limits, or the emergency state on a failed tick (res.emergency).
        # Both go through the platform signs.
        self.set_publishers(res.command)
        if not res.emergency:
            if res.debug is not None:
                self._print_ref_state_throttle += 1
                if self._print_ref_state_throttle >= self._print_ref_state_period:
                    self._print_ref_state_throttle = 0
                    self._loginfo(res.debug)

        if res.trace_row is not None and self._trace_writer is not None:
            try:
                self._trace_writer.writerow(res.trace_row)
            except Exception as exc:
                self._logwarn(f"trace CSV write failed, disabling trace: {exc}")
                self._close_trace_csv()
                self._trace_writer = None

        if self.area_mode:
            # The action server completes when current_idx reaches the path length.
            self._dive_sub.set_current_idx(10 ** 9 if res.completed else 0)
        else:
            self._dive_sub.set_current_idx(res.traj_idx)
        self._loginfo(res.info)

    # ---- references ------------------------------------------------------------

    def get_reference(self):
        if self.ref_is_traj and not self.ctrl.initialized:
            trajectory = self._dive_sub.get_path()
            if trajectory is None:
                self._loginfo_once("No trajectory received")
                return False
            trajectory = np.array(trajectory)
            self._loginfo("get ref")
            self._loginfo(f"trajectory: {trajectory}")
            self.ctrl.set_path(trajectory)

        elif not self.ref_is_traj:
            if not self._dive_sub.has_waypoint():
                self._loginfo("No waypoint available")
                return False
            waypoint_in_mocap = self._dive_sub.get_waypoint()
            if waypoint_in_mocap is None:
                self._loginfo("waypoint_in_mocap is None")
                return False
            self.waypoint = self.convert_wp_to_odometry(waypoint_in_mocap)
            p = self.waypoint.pose.pose.position
            o = self.waypoint.pose.pose.orientation
            self.ctrl.set_waypoint([p.x, p.y, p.z], [o.w, o.x, o.y, o.z])

        return True

    # ---- message conversion ------------------------------------------------------

    @staticmethod
    def _odom_to_x13(msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        return np.array([p.x, p.y, p.z, o.w, o.x, o.y, o.z, v.x, v.y, v.z, w.x, w.y, w.z])

    def get_state_array(self, state_msg, control_msg, is_init_state=False, is_trajectory=False):
        """Augmented state (21) from messages, as the controller builds it."""
        x = self.ctrl.get_state_array(self._odom_to_x13(state_msg),
                                      self._signs.vbs_fb(control_msg["vbs"]),
                                      self._signs.lcg_fb(control_msg["lcg"]))
        if is_init_state and not is_trajectory:
            x[17] = 1e-6
            x[18] = 1e-6
        return x

    def convert_flu_to_frd(self, flu_msg, convert_state=True):
        """Odometry from FLU to FRD: quaternion x Rx(180), v, w, q, r negated."""
        if not convert_state:
            return flu_msg
        frd = Odometry()
        frd.header.frame_id = flu_msg.header.frame_id
        frd.header.stamp = flu_msg.header.stamp
        frd.pose.pose.position.x = flu_msg.pose.pose.position.x
        frd.pose.pose.position.y = flu_msg.pose.pose.position.y
        frd.pose.pose.position.z = flu_msg.pose.pose.position.z
        o = flu_msg.pose.pose.orientation
        quat = self.quat_flu_to_frd([o.w, o.x, o.y, o.z])
        frd.pose.pose.orientation.w = quat[0]
        frd.pose.pose.orientation.x = quat[1]
        frd.pose.pose.orientation.y = quat[2]
        frd.pose.pose.orientation.z = quat[3]
        lin, ang = flu_msg.twist.twist.linear, flu_msg.twist.twist.angular
        frd.twist.twist.linear.x = lin.x
        frd.twist.twist.linear.y = -lin.y
        frd.twist.twist.linear.z = -lin.z
        frd.twist.twist.angular.x = ang.x
        frd.twist.twist.angular.y = -ang.y
        frd.twist.twist.angular.z = -ang.z
        return frd

    @staticmethod
    def quat_flu_to_frd(q_flu):
        """[w, x, y, z] FLU -> [w, x, y, z] FRD (right-multiply by Rx(180))."""
        r_frd = R.from_quat([q_flu[1], q_flu[2], q_flu[3], q_flu[0]]).as_matrix() \
            @ R.from_euler("x", 180, degrees=True).as_matrix()
        q = R.from_matrix(r_frd).as_quat()
        return np.array([q[3], q[0], q[1], q[2]])

    def convert_wp_to_odometry(self, wp_msg):
        odom_wp = Odometry()
        if isinstance(wp_msg, PoseStamped):
            odom_wp.header.frame_id = wp_msg.header.frame_id
            odom_wp.header.stamp = wp_msg.header.stamp
            odom_wp.pose.pose = wp_msg.pose
        elif isinstance(wp_msg, Pose):
            odom_wp.header.frame_id = "/mocap"
            odom_wp.header.stamp = self._node.get_clock().now().to_msg()
            odom_wp.pose.pose.position = wp_msg.position
            odom_wp.pose.pose.orientation = wp_msg.orientation
        elif isinstance(wp_msg, Odometry):
            odom_wp = wp_msg
        else:
            return None
        return odom_wp

    # ---- output ------------------------------------------------------------------

    def _set_actuators_neutral(self):
        """Before the mission: the neutral state (holds depth) through the
        platform signs. With signs unset, the parameter values as before (the
        controller does not engage then)."""
        if self._unset_signs or not hasattr(self, "ctrl"):
            return super()._set_actuators_neutral()
        if self._dive_pub.get_actuator_states() == ActuatorStates.ENGAGED:
            self.set_publishers(self.neutral)

    def _set_actuators_end(self):
        """End of the mission: the platform's end_of_mission state through the
        platform signs; with signs unset, the old parameter values. Also
        writes state-only trace rows for post_trace_s."""
        if self._unset_signs or not hasattr(self, "ctrl"):
            return super()._set_actuators_emergency()
        if self._dive_pub.get_actuator_states() == ActuatorStates.ENGAGED:
            self.set_publishers(self.end_state)
        self._trace_after_end()

    def _trace_after_end(self):
        if self._trace_writer is None:
            return
        now = time.time()
        if self._end_t0 is None:
            self._end_t0 = now
        if now - self._end_t0 > self._post_trace_s:
            return
        st = self._dive_sub.get_states_in_mocap()
        if st is None:
            return
        x13 = self._odom_to_x13(self.convert_flu_to_frd(st, True))
        ctl = self._dive_sub.get_control_input()
        try:
            self._trace_writer.writerow(self.ctrl.idle_trace_row(
                TRACE_HEADER, now - self._trace_t0, now, x13, self.end_state,
                self._signs.vbs_fb(ctl["vbs"]), self._signs.lcg_fb(ctl["lcg"]), "ENDED"))
        except Exception as exc:
            self._logwarn(f"trace CSV write failed after the mission: {exc}")

    def _set_actuators_emergency(self):
        """The emergency state (VBS 0, floats up) through the platform signs.
        With signs unset, the parameter values (the controller does not engage)."""
        if self._unset_signs or not hasattr(self, "ctrl"):
            return super()._set_actuators_emergency()
        if self._dive_pub.get_actuator_states() == ActuatorStates.ENGAGED:
            self.set_publishers(self.emergency)

    def set_publishers(self, command):
        """Publish a command (model convention) with the platform signs.
        ControlInput stays in model convention."""
        u_stern, u_rudder = self.ctrl.tv_map(command["stern"], command["rudder"])
        self._dive_pub.set_vbs(self._signs.vbs_cmd(command["vbs"]))
        self._dive_pub.set_lcg(self._signs.lcg_cmd(command["lcg"]))
        self._dive_pub.set_thrust_vector(u_rudder, u_stern)
        self._dive_pub.set_rpm(self._signs.rpm1(command["rpm1"]), self._signs.rpm2(command["rpm2"]))

        self._input = ControlInput()
        self._input.vbs = command["vbs"]
        self._input.lcg = command["lcg"]
        self._input.thrustervertical = u_stern
        self._input.thrusterhorizontal = u_rudder
        self._input.thrusterrpm1 = float(command["rpm1"])
        self._input.thrusterrpm2 = float(command["rpm2"])

        ref = self.ctrl.ref
        if ref is not None:
            self._ref = Odometry()
            self._ref.pose.pose.position.x = ref[0, 0]
            self._ref.pose.pose.position.y = ref[0, 1]
            self._ref.pose.pose.position.z = ref[0, 2]
            self._ref.pose.pose.orientation.w = ref[0, 3]
            self._ref.pose.pose.orientation.x = ref[0, 4]
            self._ref.pose.pose.orientation.y = ref[0, 5]
            self._ref.pose.pose.orientation.z = ref[0, 6]
            self._ref.twist.twist.linear.x = ref[0, 7]
            self._ref.twist.twist.linear.y = ref[0, 8]
            self._ref.twist.twist.linear.z = ref[0, 9]
            self._ref.twist.twist.angular.x = ref[0, 10]
            self._ref.twist.twist.angular.y = ref[0, 11]
            self._ref.twist.twist.angular.z = ref[0, 12]

            self._control_ref = ControlInput()
            self._control_ref.vbs = ref[0, 13]
            self._control_ref.lcg = ref[0, 14]
            self._control_ref.thrustervertical = ref[0, 15]
            self._control_ref.thrusterhorizontal = ref[0, 16]
            self._control_ref.thrusterrpm1 = float(ref[0, 17])
            self._control_ref.thrusterrpm2 = float(ref[0, 18])

    def _open_trace_csv(self, path):
        """Open the trace CSV; failure only disables tracing."""
        try:
            abspath = os.path.abspath(os.path.expanduser(path))
            os.makedirs(os.path.dirname(abspath) or ".", exist_ok=True)
            self._trace_file = open(abspath, "w", newline="", buffering=1)
            self._trace_writer = csv.writer(self._trace_file)
            extra = []
            if getattr(self, "mission", None):
                from smarc_modelling.control.mission import TRACE_EXTRA
                extra = TRACE_EXTRA
            self._trace_writer.writerow(TRACE_HEADER + extra)
            self._trace_t0 = time.time()
            atexit.register(self._close_trace_csv)
            self._loginfo(f"MPCC trace CSV opened: {abspath}")
        except Exception as exc:
            self._logwarn(f"Failed to open MPCC trace CSV at {path!r}: {exc}")
            self._trace_file = None
            self._trace_writer = None

    def _close_trace_csv(self):
        try:
            if self._trace_file is not None and not self._trace_file.closed:
                self._trace_file.close()
        except Exception:
            pass

    def get_mpc_pred(self):
        return self.ctrl.pred_mpc

    def get_mpc_path_ref(self):
        return self.ctrl.ref

    def get_spline_traj(self):
        pos_spline = self.ctrl.spline_points()
        if pos_spline is None:
            return None
        quat_spline = np.tile(R.from_euler("xyz", [0, 0, 0]).as_quat(), (len(pos_spline), 1))
        return np.column_stack((pos_spline, quat_spline))
