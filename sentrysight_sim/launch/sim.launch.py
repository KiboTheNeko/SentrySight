"""ros2 launch sentrysight_sim sim.launch.py scenario:=orbit fly:=auto gui:=true

Runs scripts/run_sim.py and mirrors the Gazebo topics into ROS 2."""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration as Cfg
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("sentrysight_sim")
    run = os.path.join(get_package_prefix("sentrysight_sim"), "lib", "sentrysight_sim", "run_sim.py")
    sim = ExecuteProcess(output="screen", cmd=[
        "python3", run, "--scenario", Cfg("scenario"), "--seed", Cfg("seed"), "--fly", Cfg("fly"), "--gui", Cfg("gui"), "--out", Cfg("out")])
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="orbit"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("fly", default_value="auto", description="auto, or qgc to fly it yourself"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("out", default_value="sentrysight_results"),
        sim,
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
             additional_env={"GZ_PARTITION": "sentrysight_0", "GZ_IP": "127.0.0.1"},      # as in run_sim.py
             parameters=[{"config_file": os.path.join(share, "config", "bridge.yaml")}]),
        RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[EmitEvent(event=Shutdown())])),
    ])
