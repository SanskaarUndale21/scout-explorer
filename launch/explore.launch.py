"""Simulated building, robot, mapping, navigation and exploration. Runs without a display; gui:=true shows Gazebo."""
import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from scout.world import START, sdf


def generate_launch_description():
    share = get_package_share_directory("scout")
    world = os.path.join(tempfile.mkdtemp(prefix="scout_"), "building.world")
    with open(world, "w") as f:
        f.write(sdf())
    urdf = xacro.process_file(os.path.join(share, "urdf", "scout.urdf.xacro")).toxml()
    sim = {"use_sim_time": True}
    nav = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("output", default_value="run.npz"),
        DeclareLaunchArgument("seed", default_value="1"),
        ExecuteProcess(cmd=["gzserver", "--seed", LaunchConfiguration("seed"), "-s", "libgazebo_ros_init.so", "-s", "libgazebo_ros_factory.so", world], output="log"),
        ExecuteProcess(cmd=["gzclient"], condition=IfCondition(LaunchConfiguration("gui")), output="log"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="log",
             parameters=[sim, {"robot_description": urdf}]),
        Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
             arguments=["-topic", "robot_description", "-entity", "scout", "-x", str(START[0]), "-y", str(START[1]), "-z", "0.02"]),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="log",
             parameters=[os.path.join(share, "config", "slam.yaml")]),
        TimerAction(period=6.0, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(nav), launch_arguments={
                "use_sim_time": "true", "params_file": os.path.join(share, "config", "nav2.yaml")}.items()),
            Node(package="scout", executable="explorer", output="screen", parameters=[sim]),
            Node(package="scout", executable="recorder", output="screen", parameters=[sim, {"output": LaunchConfiguration("output")}]),
        ]),
    ])
