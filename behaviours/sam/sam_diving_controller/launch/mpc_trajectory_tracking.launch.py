"""MPCC trajectory tracking.

  ros2 launch sam_diving_controller mpc_trajectory_tracking.launch.py platform:=sim

`platform` selects config/platform_<platform>.yaml, which sets the robot name
(namespace), world prefix, use_sim_time, frames, actuator signs and tank walls.
Controller tuning comes from the MPCC config (smarc_modelling
control/config/mpcc_default.yaml), optionally a user file `mpcc_config` and
dotted overrides `mpcc_overrides` ("a.b=v;c.d=w").
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch.actions import GroupAction

PKG = "sam_diving_controller"


def _setup(context):
    share = get_package_share_directory(PKG)
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    platform = lc("platform")
    pfile = os.path.join(share, "config", f"platform_{platform}.yaml")
    if not os.path.exists(pfile):
        raise RuntimeError(f"no platform file {pfile}")
    with open(pfile) as f:
        plat = yaml.safe_load(f)
    robot = plat["robot_name"]

    params = [
        lc("control_yaml"),
        {
            "platform_file": pfile,
            "robot_name": robot,
            "world_prefix": plat["world_prefix"],
            "dr_frame": plat.get("dr_frame", ""),
            "tf_suffix": lc("tf_suffix"),
            "use_sim_time": bool(plat["use_sim_time"]),
            "mpcc_config": lc("mpcc_config"),
            "mpcc_overrides": lc("mpcc_overrides"),
            "mpcc_mode": lc("mpcc_mode"),
            "mission": lc("mission"),
            "build_ocp": lc("build_ocp").lower() == "true",
            "debug_print_ref_state": lc("debug_print_ref_state").lower() == "true",
            "debug_print_ref_state_throttle": int(lc("debug_print_ref_state_throttle")),
            "debug_trace_csv_path": lc("debug_trace_csv_path"),
            "mpcc_x_interpolator": lc("mpcc_x_interpolator"),
            "mpcc_y_interpolator": lc("mpcc_y_interpolator"),
            "mpcc_z_interpolator": lc("mpcc_z_interpolator"),
            "mission_timeout_sec": float(lc("mission_timeout_sec")),
            "model_params": lc("model_params"),
        },
    ]
    return [GroupAction([
        PushRosNamespace(robot),
        Node(package=PKG, executable="mpc_trajectory_tracking", name="diving_node",
             output="screen", parameters=params),
    ])]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    args = [
        ("platform", "sim", "platform file config/platform_<platform>.yaml (sim | sam)"),
        ("control_yaml", os.path.join(share, "config", "sam_diving_controller_config.yaml"),
         "PID gains and legacy actuator values (the MPCC's neutral/emergency states come from its config and the platform file)"),
        ("tf_suffix", "", ""),
        ("mpcc_config", "", "MPCC config file merged over the default; empty = default"),
        ("mpcc_overrides", "", "dotted overrides, ';'-separated, e.g. addons.brake_funnel.enabled=false"),
        ("mpcc_mode", "", "path | area_turn; empty = the config's mode (default path)"),
        ("mission", "", "mission file or name in smarc_modelling control/missions/ (path and area-turn segments); "
                        "set, it replaces mpcc_mode/mpcc_config"),
        ("build_ocp", "False", "always regenerate and rebuild the solver"),
        ("debug_print_ref_state", "false", ""),
        ("debug_print_ref_state_throttle", "10", ""),
        ("debug_trace_csv_path", "", "write one CSV row per control tick to this path"),
        ("mpcc_x_interpolator", "cubic", "cubic | pchip"),
        ("mpcc_y_interpolator", "cubic", "cubic | pchip (use pchip for the gentle_dive trajectories)"),
        ("mpcc_z_interpolator", "cubic", "cubic | pchip"),
        ("mission_timeout_sec", "370.0", "abort the mission after this many seconds"),
        ("model_params", "", "controller model parameter set: default | sim | FILE; empty = the platform's"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
        + [OpaqueFunction(function=_setup)]
    )
