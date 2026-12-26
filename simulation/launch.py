"""Gazebo、コントローラ、デモを起動する。gui:=true で画面を出す。"""
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
MODELS = HERE.parent / "assets/chess_sim_models/gazebo_models"


def generate_launch_description():
    urdf = (HERE / "build/cobotta.urdf").read_text()
    sim_time = {"use_sim_time": True}
    demo = ExecuteProcess(cmd=[sys.executable, str(HERE / "demo.py")], output="screen")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(MODELS)),
        ExecuteProcess(cmd=["gz", "sim", "-s", "-r", "--headless-rendering", str(HERE / "build/world.sdf")], output="log"),
        ExecuteProcess(cmd=["gz", "sim", "-g"], condition=IfCondition(LaunchConfiguration("gui")), output="log"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}, sim_time], output="log"),
        Node(package="ros_gz_sim", executable="create",
             arguments=["-world", "chess", "-name", "cobotta", "-topic", "robot_description"], output="log"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log", arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/viewer@sensor_msgs/msg/Image[gz.msgs.Image"]),
        Node(package="controller_manager", executable="spawner", output="log", arguments=[
            "joint_state_broadcaster", "arm_controller", "gripper_controller", "--controller-manager-timeout", "60"]),
        demo,
        RegisterEventHandler(OnProcessExit(target_action=demo, on_exit=[EmitEvent(event=Shutdown(reason="デモ終了"))])),
    ])
