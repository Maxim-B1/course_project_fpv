"""Запуск усієї системи: Gazebo, ArduPilot SITL, міст, SLAM і вузли місії."""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOME_LOCATION = "-35.3632621,149.1652374,10,90"  # збігається зі spherical_coordinates світу


def setup(context):
    share = get_package_share_directory("uav_mission")
    value = {name: LaunchConfiguration(name).perform(context)
             for name in ("scenario", "safe_distance", "gui", "results_dir", "ardupilot_dir",
                          "ardupilot_gazebo_dir", "snapshots_dir")}
    config = LaunchConfiguration("config_file").perform(context) or os.path.join(share, "config", "mission.yaml")
    ardupilot = os.path.expanduser(value["ardupilot_dir"])
    plugin = os.path.expanduser(value["ardupilot_gazebo_dir"])
    sim_time = {"use_sim_time": True}

    gazebo = ["gz", "sim", "-r", os.path.join(share, "worlds", "course_maze.sdf")]
    if value["gui"] != "true":
        gazebo += ["-s", "--headless-rendering"]
    defaults = ",".join([os.path.join(ardupilot, "Tools/autotest/default_params/copter.parm"),
                         os.path.join(share, "config", "sitl.parm")])
    sitl = [os.path.join(ardupilot, "build/sitl/bin/arducopter"), "--model", "JSON", "--wipe",
            "--defaults", defaults, "--home", HOME_LOCATION, "--serial0", "udpclient:127.0.0.1:14550"]

    mission = Node(package="uav_mission", executable="mission_node", output="screen", parameters=[
        sim_time, {"config_file": config, "scenario": value["scenario"],
                   "safe_distance": float(value["safe_distance"]), "results_dir": value["results_dir"]}])
    actions = [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.pathsep.join(
            [os.path.join(share, "models"), os.path.join(plugin, "models")])),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", os.path.join(plugin, "build")),
        ExecuteProcess(cmd=gazebo, output="log"),
        # eeprom.bin та журнали SITL залишаються в тимчасовому каталозі
        # SITL не реагує на SIGINT, тому чекати довго немає сенсу
        ExecuteProcess(cmd=sitl, cwd=tempfile.mkdtemp(prefix="sitl_"), output="log",
                       sigterm_timeout="1", sigkill_timeout="1"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log", arguments=[
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/overview_camera@sensor_msgs/msg/Image[gz.msgs.Image"]),
        Node(package="tf2_ros", executable="static_transform_publisher", output="log", parameters=[sim_time],
             arguments=["--z", "0.12", "--frame-id", "base_footprint", "--child-frame-id", "lidar_link"]),
        Node(package="uav_mission", executable="autopilot_bridge", output="screen",
             parameters=[sim_time, {"config_file": config}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")),
            launch_arguments={"slam_params_file": os.path.join(share, "config", "slam.yaml"),
                              "use_sim_time": "true"}.items()),
        Node(package="uav_mission", executable="obstacle_spawner", output="screen",
             parameters=[sim_time, {"config_file": config, "scenario": value["scenario"]}]),
        Node(package="rviz2", executable="rviz2", output="log", parameters=[sim_time],
             arguments=["-d", os.path.join(share, "rviz", "mission.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
        mission,
        RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=[
            EmitEvent(event=Shutdown(reason="місію завершено"))])),
    ]
    if value["snapshots_dir"]:
        actions.append(Node(package="uav_mission", executable="snapshot_recorder", output="log",
                            parameters=[sim_time, {"output_dir": value["snapshots_dir"]}]))
    return actions


def generate_launch_description():
    arguments = {
        "scenario": "T2", "safe_distance": "0.0", "gui": "true", "rviz": "false", "config_file": "",
        "results_dir": "results", "snapshots_dir": "",
        "ardupilot_dir": os.environ.get("ARDUPILOT_DIR", "~/ardupilot"),
        "ardupilot_gazebo_dir": os.environ.get("ARDUPILOT_GAZEBO_DIR", "~/ardupilot_gazebo"),
    }
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default) for name, default in arguments.items()]
        + [OpaqueFunction(function=setup)])
