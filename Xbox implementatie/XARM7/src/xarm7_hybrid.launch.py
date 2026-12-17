"""Launch the xArm planner stack with a shared MoveIt Servo server."""

import os
import sys

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    robot_ip = LaunchConfiguration("robot_ip").perform(context).strip()
    auto_home_real = (
        LaunchConfiguration("auto_home_real").perform(context).strip().lower()
    )
    if auto_home_real not in ("true", "false"):
        raise ValueError("auto_home_real must be 'true' or 'false'")

    prefix = LaunchConfiguration("prefix", default="").perform(context)
    hw_ns = LaunchConfiguration("hw_ns", default="xarm").perform(context)
    gripper_version = LaunchConfiguration(
        "gripper_version", default="G2"
    ).perform(context)
    add_gripper = LaunchConfiguration("add_gripper", default="true").perform(context)
    add_vacuum_gripper = LaunchConfiguration(
        "add_vacuum_gripper", default="false"
    )
    limited = LaunchConfiguration("limited", default="true")
    effort_control = LaunchConfiguration("effort_control", default="false")
    velocity_control = LaunchConfiguration("velocity_control", default="false")
    add_other_geometry = LaunchConfiguration("add_other_geometry", default="false")
    geometry_type = LaunchConfiguration("geometry_type", default="box")
    geometry_mass = LaunchConfiguration("geometry_mass", default="0.1")
    geometry_height = LaunchConfiguration("geometry_height", default="0.1")
    geometry_radius = LaunchConfiguration("geometry_radius", default="0.1")
    geometry_length = LaunchConfiguration("geometry_length", default="0.1")
    geometry_width = LaunchConfiguration("geometry_width", default="0.1")
    geometry_mesh_filename = LaunchConfiguration("geometry_mesh_filename", default="")
    geometry_mesh_origin_xyz = LaunchConfiguration(
        "geometry_mesh_origin_xyz", default='"0 0 0"'
    )
    geometry_mesh_origin_rpy = LaunchConfiguration(
        "geometry_mesh_origin_rpy", default='"0 0 0"'
    )
    geometry_mesh_tcp_xyz = LaunchConfiguration(
        "geometry_mesh_tcp_xyz", default='"0 0 0"'
    )
    geometry_mesh_tcp_rpy = LaunchConfiguration(
        "geometry_mesh_tcp_rpy", default='"0 0 0"'
    )
    ros2_control_plugin = (
        "uf_robot_hardware/UFRobotSystemHardware"
        if robot_ip
        else "uf_robot_hardware/UFRobotFakeSystemHardware"
    )
    robot_type = "xarm"
    dof = "7"
    xarm_type = f"{robot_type}{dof}"

    planner_launch = (
        "xarm7_planner_realmove.launch.py"
        if robot_ip
        else "xarm7_planner_fake.launch.py"
    )
    planner_arguments = {
        "prefix": prefix,
        "hw_ns": hw_ns,
        "limited": limited,
        "effort_control": effort_control,
        "velocity_control": velocity_control,
        "add_gripper": add_gripper,
        "gripper_version": gripper_version,
        "add_vacuum_gripper": add_vacuum_gripper,
        "add_other_geometry": add_other_geometry,
        "geometry_type": geometry_type,
        "geometry_mass": geometry_mass,
        "geometry_height": geometry_height,
        "geometry_radius": geometry_radius,
        "geometry_length": geometry_length,
        "geometry_width": geometry_width,
        "geometry_mesh_filename": geometry_mesh_filename,
        "geometry_mesh_origin_xyz": geometry_mesh_origin_xyz,
        "geometry_mesh_origin_rpy": geometry_mesh_origin_rpy,
        "geometry_mesh_tcp_xyz": geometry_mesh_tcp_xyz,
        "geometry_mesh_tcp_rpy": geometry_mesh_tcp_rpy,
    }
    if robot_ip:
        planner_arguments["robot_ip"] = robot_ip
    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("xarm_planner"), "launch", planner_launch]
            )
        ),
        launch_arguments=planner_arguments.items(),
    )

    config_package = "xarm_moveit_config"
    config_share = get_package_share_directory(config_package)
    config_library = os.path.join(
        config_share, "launch", "lib", "robot_moveit_config_lib.py"
    )
    from launch.launch_description_sources import load_python_launch_file_as_module

    config = load_python_launch_file_as_module(config_library)
    robot_description_parameters = config.get_xarm_robot_description_parameters(
        xacro_urdf_file=PathJoinSubstitution(
            [FindPackageShare("xarm_description"), "urdf", "xarm_device.urdf.xacro"]
        ),
        xacro_srdf_file=PathJoinSubstitution(
            [FindPackageShare(config_package), "srdf", "xarm.srdf.xacro"]
        ),
        urdf_arguments={
            "prefix": prefix,
            "hw_ns": hw_ns.strip("/"),
            "limited": limited,
            "effort_control": effort_control,
            "velocity_control": velocity_control,
            "add_gripper": add_gripper,
            "gripper_version": gripper_version,
            "add_vacuum_gripper": add_vacuum_gripper,
            "dof": dof,
            "robot_type": robot_type,
            "ros2_control_plugin": ros2_control_plugin,
            "add_other_geometry": add_other_geometry,
            "geometry_type": geometry_type,
            "geometry_mass": geometry_mass,
            "geometry_height": geometry_height,
            "geometry_radius": geometry_radius,
            "geometry_length": geometry_length,
            "geometry_width": geometry_width,
            "geometry_mesh_filename": geometry_mesh_filename,
            "geometry_mesh_origin_xyz": geometry_mesh_origin_xyz,
            "geometry_mesh_origin_rpy": geometry_mesh_origin_rpy,
            "geometry_mesh_tcp_xyz": geometry_mesh_tcp_xyz,
            "geometry_mesh_tcp_rpy": geometry_mesh_tcp_rpy,
        },
        srdf_arguments={
            "prefix": prefix,
            "dof": dof,
            "robot_type": robot_type,
            "add_gripper": add_gripper,
            "add_vacuum_gripper": add_vacuum_gripper,
            "add_other_geometry": add_other_geometry,
        },
        arguments={"context": context, "xarm_type": xarm_type},
    )
    servo_yaml = config.load_yaml(
        "xarm_moveit_servo", "config/xarm_moveit_servo_config.yaml"
    )
    servo_yaml["move_group_name"] = xarm_type
    servo_yaml["command_out_topic"] = (
        f"/{prefix}{xarm_type}_traj_controller/joint_trajectory"
    )
    servo = Node(
        package="moveit_servo",
        executable="servo_node_main",
        name="servo_server",
        parameters=[
            {"moveit_servo": servo_yaml},
            robot_description_parameters,
        ],
        output="screen",
    )
    arbiter = ExecuteProcess(
        cmd=[sys.executable, os.path.join(os.path.dirname(__file__), "motion_arbiter.py")],
        output="screen",
    )
    actions = [planner, servo, arbiter]
    if not robot_ip or auto_home_real == "true":
        actions.append(
            ExecuteProcess(
                cmd=[
                    sys.executable,
                    os.path.join(os.path.dirname(__file__), "simple_move.py"),
                ],
                output="screen",
            )
        )
    else:
        actions.append(
            LogInfo(
                msg=(
                    "Real-arm startup homing is disabled; pass "
                    "auto_home_real:=true to enable it."
                )
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value=""),
            DeclareLaunchArgument("auto_home_real", default_value="false"),
            DeclareLaunchArgument("prefix", default_value=""),
            DeclareLaunchArgument("hw_ns", default_value="xarm"),
            DeclareLaunchArgument("add_gripper", default_value="true"),
            DeclareLaunchArgument("gripper_version", default_value="G2"),
            DeclareLaunchArgument("add_vacuum_gripper", default_value="false"),
            DeclareLaunchArgument("limited", default_value="true"),
            DeclareLaunchArgument("effort_control", default_value="false"),
            DeclareLaunchArgument("velocity_control", default_value="false"),
            DeclareLaunchArgument("add_other_geometry", default_value="false"),
            DeclareLaunchArgument("geometry_type", default_value="box"),
            DeclareLaunchArgument("geometry_mass", default_value="0.1"),
            DeclareLaunchArgument("geometry_height", default_value="0.1"),
            DeclareLaunchArgument("geometry_radius", default_value="0.1"),
            DeclareLaunchArgument("geometry_length", default_value="0.1"),
            DeclareLaunchArgument("geometry_width", default_value="0.1"),
            DeclareLaunchArgument("geometry_mesh_filename", default_value=""),
            DeclareLaunchArgument(
                "geometry_mesh_origin_xyz", default_value='"0 0 0"'
            ),
            DeclareLaunchArgument(
                "geometry_mesh_origin_rpy", default_value='"0 0 0"'
            ),
            DeclareLaunchArgument(
                "geometry_mesh_tcp_xyz", default_value='"0 0 0"'
            ),
            DeclareLaunchArgument(
                "geometry_mesh_tcp_rpy", default_value='"0 0 0"'
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
