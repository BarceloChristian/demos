#!/usr/bin/env python3
# Copyright (C) 2026 ROS Physical AI Demos contributors
# Licensed under the Apache License, Version 2.0
"""Host-side launch for the Isaac Sim variant of the SO-ARM101 bringup.

Mirrors :file:`pai_bringup/launch/so_arm_gz_bringup.launch.py` and
:file:`pai_bringup/launch/so_arm_mujoco_bringup.launch.py`. What runs **here**:

  * ``robot_state_publisher`` (URDF: ``so_arm_isaac.urdf.xacro``)
  * ``ros2_control_node`` with ``topic_based_ros2_control/TopicBasedSystem``
  * Standard controller spawners + RViz (via ``so_arm_common.launch.py``)

What runs **inside the isaac-sim Docker container** (started separately, e.g.
``docker compose up isaac-sim``):

  * ``pai_isaac.runner`` via ``scripts/run_isaac.py`` — owns physics, cameras,
    ``/clock`` and the ``/robot_joint_{commands,states}`` topics consumed by
    the topic-based hardware interface here on the host.

The two sides exchange messages over the project-wide Zenoh router started
with ``pixi run start_zenoh``.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString, RewrittenYaml


def launch_setup(context, *args, **kwargs):
    prefix = LaunchConfiguration("prefix").perform(context)
    description_file = LaunchConfiguration("description_file").perform(context)
    controllers_file = LaunchConfiguration("controllers_file")
    initial_joint_controller = LaunchConfiguration("initial_joint_controller").perform(context)
    activate_joint_controller = LaunchConfiguration("activate_joint_controller").perform(context)
    launch_rviz = LaunchConfiguration("launch_rviz").perform(context)
    rviz_config_file = LaunchConfiguration("rviz_config_file").perform(context)
    cam_static_xyz = LaunchConfiguration("cam_static_xyz").perform(context)
    cam_static_rpy = LaunchConfiguration("cam_static_rpy").perform(context)
    x = LaunchConfiguration("x").perform(context)
    y = LaunchConfiguration("y").perform(context)
    z = LaunchConfiguration("z").perform(context)
    roll = LaunchConfiguration("roll").perform(context)
    pitch = LaunchConfiguration("pitch").perform(context)
    yaw = LaunchConfiguration("yaw").perform(context)
    joint_commands_topic = LaunchConfiguration("joint_commands_topic").perform(context)
    joint_states_topic = LaunchConfiguration("joint_states_topic").perform(context)
    start_isaac_container = LaunchConfiguration("start_isaac_container")

    description_xacro_args = (
        f"prefix:={prefix}"
        f" x:={x} y:={y} z:={z}"
        f" roll:={roll} pitch:={pitch} yaw:={yaw}"
        f" cam_static_xyz:='{cam_static_xyz}'"
        f" cam_static_rpy:='{cam_static_rpy}'"
        f" joint_commands_topic:={joint_commands_topic}"
        f" joint_states_topic:={joint_states_topic}"
    )

    # Controller params (shared with gz/mujoco/real) — root-key strip + namespace replace.
    controllers_file_replaced = ReplaceString(
        source_file=controllers_file,
        replacements={"<robot_namespace>": ""},
    )
    controller_parameters = ParameterFile(
        RewrittenYaml(
            source_file=controllers_file_replaced,
            root_key="",
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"use_sim_time": True}, controller_parameters],
        remappings=[("~/robot_description", "/robot_description")],
        output="both",
    )

    common = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("pai_bringup"),
                    "launch",
                    "include",
                    "so_arm_common.launch.py",
                ]
            )
        ),
        launch_arguments={
            "description_file": description_file,
            "description_xacro_args": description_xacro_args,
            "use_sim_time": "true",
            "initial_joint_controller": initial_joint_controller,
            "activate_joint_controller": activate_joint_controller,
            "launch_rviz": launch_rviz,
            "rviz_config_file": rviz_config_file,
        }.items(),
    )

    nodes = [
        LogInfo(
            msg=(
                "pai_isaac host bringup: launching controller_manager with "
                "topic_based_ros2_control. Make sure the isaac-sim container is "
                "running (e.g. `docker compose up isaac-sim`)."
            )
        ),
        common,
        ros2_control_node,
    ]

    isaac_container = ExecuteProcess(
        cmd=[
            "docker",
            "compose",
            "-f",
            PathJoinSubstitution([FindPackageShare("pai_isaac"), "..", "..", "..", "..", "docker", "docker-compose.yaml"]),
            "up",
            "isaac-sim",
        ],
        output="screen",
        condition=IfCondition(start_isaac_container),
    )
    nodes.append(isaac_container)

    return nodes


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument("prefix", default_value="", description="Joint name prefix."),
        DeclareLaunchArgument(
            "description_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("pai_isaac"), "urdf", "so_arm_isaac.urdf.xacro"]
            ),
            description="Robot URDF/XACRO description file.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("pai_bringup"), "config", "control", "ros2_controllers.yaml"]
            ),
            description="ros2_control controller manager configuration (shared with gz/mujoco).",
        ),
        DeclareLaunchArgument(
            "initial_joint_controller",
            default_value="forward_position_controller",
            description="Controller to spawn (matches gz/mujoco bringups).",
        ),
        DeclareLaunchArgument("activate_joint_controller", default_value="true"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("pai_bringup"), "config", "rviz", "so_arm_101.rviz"]
            ),
        ),
        # Robot spawn pose — kept identical to the gz/mujoco defaults for parity.
        DeclareLaunchArgument("x", default_value="0.38"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.4"),
        DeclareLaunchArgument("roll", default_value="0.0"),
        DeclareLaunchArgument("pitch", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="3.14159"),
        DeclareLaunchArgument(
            "cam_static_xyz",
            default_value="0.0 0.0 0.50",
            description="Static (overhead) camera position. Must also be reflected in runtime.yaml on the Isaac side.",
        ),
        DeclareLaunchArgument(
            "cam_static_rpy",
            default_value="3.6652 0.0 -1.5708",
            description="Static (overhead) camera orientation. Must also be reflected in runtime.yaml on the Isaac side.",
        ),
        DeclareLaunchArgument(
            "joint_commands_topic",
            default_value="/robot_joint_commands",
            description="Topic the hardware interface PUBLISHES position targets on (Isaac subscribes).",
        ),
        DeclareLaunchArgument(
            "joint_states_topic",
            default_value="/robot_joint_states",
            description="Topic the hardware interface SUBSCRIBES to (Isaac publishes joint states).",
        ),
        DeclareLaunchArgument(
            "start_isaac_container",
            default_value="false",
            description="If true, run `docker compose up isaac-sim` as part of the launch graph.",
        ),
    ]
    return LaunchDescription([*declared_arguments, OpaqueFunction(function=launch_setup)])
