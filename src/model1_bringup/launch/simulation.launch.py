"""Bring up Fortress, the command controller, optional mission navigation and RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def start(context):
    share = {name: Path(get_package_share_directory(f"model1_{name}"))
             for name in ("gazebo", "control", "navigation", "bringup")}
    config = yaml.safe_load(Path(LaunchConfiguration("vehicle_config").perform(context)).read_text())
    clock = {"use_sim_time": True}
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share["gazebo"] / "launch/underwater.launch.py")),
            launch_arguments={key: LaunchConfiguration(key) for key in ("gui", "current", "vehicle_config", "ros2_control", "obstacles")}.items(),
        ),
        Node(package="model1_control", executable="controller.py", output="screen",
             parameters=[LaunchConfiguration("pid_config"), clock,
                         {"csv_path": ParameterValue(LaunchConfiguration("csv_path"), value_type=str),
                          "ros2_control": ParameterValue(LaunchConfiguration("ros2_control"), value_type=bool),
                          "max_thrust": float(config["max_thrust"])}]),
        Node(package="model1_navigation", executable="waypoint_node.py", output="screen",
             condition=IfCondition(LaunchConfiguration("navigation")),
             parameters=[clock, {"mission_file": ParameterValue(LaunchConfiguration("mission_file"), value_type=str),
                                 "surface_z": float(config["surface_z"])}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share["bringup"] / "rviz/mission.rviz")],
             parameters=[clock], condition=IfCondition(LaunchConfiguration("rviz")), output="screen"),
    ]


def generate_launch_description():
    gazebo = Path(get_package_share_directory("model1_gazebo"))
    control = Path(get_package_share_directory("model1_control"))
    nav = Path(get_package_share_directory("model1_navigation"))
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("navigation", default_value="true"),
        DeclareLaunchArgument("ros2_control", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("current", default_value=""),
        DeclareLaunchArgument("obstacles", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("csv_path", default_value=""),
        DeclareLaunchArgument("vehicle_config", default_value=str(gazebo / "config/vehicle.yaml")),
        DeclareLaunchArgument("pid_config", default_value=str(control / "config/pid.yaml")),
        DeclareLaunchArgument("mission_file", default_value=str(nav / "config/mission.yaml")),
        OpaqueFunction(function=start),
    ])
