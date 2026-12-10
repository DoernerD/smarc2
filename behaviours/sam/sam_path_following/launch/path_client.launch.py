"""Path client: holds the trajectory until std_msgs/Bool on /sam/uwgps/nachos.

  ros2 launch sam_path_following path_client.launch.py platform:=sim

`platform` selects sam_diving_controller/config/platform_<platform>.yaml for the
robot name (namespace), world prefix and use_sim_time.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def _setup(context):
    platform = LaunchConfiguration("platform").perform(context)
    pfile = os.path.join(get_package_share_directory("sam_diving_controller"),
                         "config", f"platform_{platform}.yaml")
    with open(pfile) as f:
        plat = yaml.safe_load(f)
    params = {
        "robot_name": plat["robot_name"],
        "world_prefix": plat["world_prefix"],
        "use_sim_time": bool(plat["use_sim_time"]),
        "tf_suffix": LaunchConfiguration("tf_suffix").perform(context),
    }
    traj = LaunchConfiguration("trajectory").perform(context)
    if traj:
        params["trajectory"] = traj
    return [GroupAction([
        PushRosNamespace(plat["robot_name"]),
        Node(package="sam_path_following", executable="path_client", name="path_client_node",
             output="screen", parameters=[params]),
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("platform", default_value="sim"),
        DeclareLaunchArgument("tf_suffix", default_value=""),
        DeclareLaunchArgument("trajectory", default_value="",
                              description="trajectory CSV path; empty = the client's built-in default"),
        OpaqueFunction(function=_setup),
    ])
