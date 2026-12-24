"""Gazebo Fortress 6.18 + ros2_control simulation launch file for Dingo-X.

Launch Sequence (Deterministic under WSL2 CPU load):
  1. Environment setup:
     - Prepend parent of `quadruped_description` share to `IGN_GAZEBO_RESOURCE_PATH`
       and `GZ_SIM_RESOURCE_PATH` (resolves `model://quadruped_description/...`).
     - Prepend `/opt/ros/humble/lib` to `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` and
       `GZ_SIM_SYSTEM_PLUGIN_PATH` (resolves `libgz_ros2_control-system.so`).
  2. `robot_state_publisher` starts FIRST (`use_sim_time: True`) publishing expanded
     `dingo_x.urdf.xacro` on `/robot_description` (`TRANSIENT_LOCAL`).
  3. `gz_sim.launch.py` (`ros_gz_sim`, Fortress v6) launches the resolved world SDF
     with `-r -s` (`headless:=true`) or `-r` (`headless:=false`).
  4. `ros_gz_bridge` (`parameter_bridge`) loads `quadruped_gazebo/config/gz_bridge.yaml`.
  5. `ros_gz_sim create` spawns `dingo_x` at `(spawn_x, spawn_y, spawn_z)` (`z = 0.222 m`,
     7 mm gentle drop above `H_nom = 0.215 m`).
  6. `OnProcessExit(create)` -> `controller_manager/spawner joint_state_broadcaster`
     (`--controller-manager-timeout 30`).
  7. `OnProcessExit(joint_state_broadcaster)` -> `controller_manager/spawner position_controller`
     (`--controller-manager-timeout 30`).
  8. `OnProcessExit(position_controller)` -> optional `stand_hold_node.py` (`hold_stand:=true`)
     and optional `rviz2` (`use_rviz:=true`).
"""

from __future__ import annotations

import os
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


KNOWN_WORLDS = ("flat", "ramp", "uneven", "obstacles", "friction", "cross_slope")


def _resolve_world_path(world_arg: str, gazebo_pkg_share: str) -> str:
    """Resolve short world name ('flat', 'ramp', ...) or explicit path to an SDF file."""
    if os.path.isabs(world_arg) and os.path.isfile(world_arg):
        return world_arg
    if world_arg.endswith(".sdf"):
        return os.path.join(gazebo_pkg_share, "worlds", world_arg)
    return os.path.join(gazebo_pkg_share, "worlds", f"{world_arg}.sdf")


def _launch_gz_sim_opaque(context: LaunchContext) -> List:
    """Resolve world SDF + headless flags and include `ros_gz_sim/launch/gz_sim.launch.py`."""
    gazebo_pkg_share = get_package_share_directory("quadruped_gazebo")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world_name = LaunchConfiguration("world").perform(context).strip()
    headless_str = LaunchConfiguration("headless").perform(context).strip().lower()
    is_headless = headless_str in ("true", "1", "yes", "on")

    world_sdf = _resolve_world_path(world_name, gazebo_pkg_share)
    gz_flags = "-r -s" if is_headless else "-r"
    gz_args = f"{gz_flags} {world_sdf}"

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": gz_args,
            "gz_version": "6",
        }.items(),
    )
    return [gz_sim_launch]


def generate_launch_description() -> LaunchDescription:
    desc_pkg_share = get_package_share_directory("quadruped_description")
    desc_share_parent = os.path.dirname(desc_pkg_share)

    default_controllers_yaml = os.path.join(desc_pkg_share, "config", "controllers.yaml")
    default_rviz_config = os.path.join(desc_pkg_share, "rviz", "dingo_x_display.rviz")
    default_bridge_config = PathJoinSubstitution(
        [FindPackageShare("quadruped_gazebo"), "config", "gz_bridge.yaml"]
    )
    default_params_file = PathJoinSubstitution(
        [FindPackageShare("quadruped_bringup"), "config", "dingo_x_params.yaml"]
    )

    # -------------------------------------------------------------------------
    # Launch Arguments
    # -------------------------------------------------------------------------
    declared_arguments = [
        DeclareLaunchArgument(
            "world",
            default_value="flat",
            description=(
                f"World preset ({', '.join(KNOWN_WORLDS)}) resolved under "
                "quadruped_gazebo/worlds/<world>.sdf, or an explicit .sdf path."
            ),
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="true",
            description="Run Ignition Gazebo headless (-r -s) when true, or with GUI (-r) when false.",
        ),
        DeclareLaunchArgument(
            "enable_payload",
            default_value="false",
            description="Enable +0.25 kg top payload inertia (3.180 kg gross vs 2.930 kg nominal).",
        ),
        DeclareLaunchArgument(
            "spawn_x",
            default_value="0.0",
            description="Initial robot X position in world frame (m).",
        ),
        DeclareLaunchArgument(
            "spawn_y",
            default_value="0.0",
            description="Initial robot Y position in world frame (m).",
        ),
        DeclareLaunchArgument(
            "spawn_z",
            default_value="0.222",
            description="Initial robot Z height (m); 0.222 m gives a gentle 7 mm settle above H_nom = 0.215 m.",
        ),
        DeclareLaunchArgument(
            "spawn_roll",
            default_value="0.0",
            description="Initial robot roll orientation in world frame (rad).",
        ),
        DeclareLaunchArgument(
            "spawn_pitch",
            default_value="0.0",
            description="Initial robot pitch orientation in world frame (rad).",
        ),
        DeclareLaunchArgument(
            "spawn_yaw",
            default_value="0.0",
            description="Initial robot yaw orientation in world frame (rad).",
        ),
        DeclareLaunchArgument(
            "hold_stand",
            default_value="true",
            description="Launch standalone stand_hold_node.py to hold q_nom after controller activation.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="false",
            description="Launch RViz2 visualization alongside Gazebo.",
        ),
        DeclareLaunchArgument(
            "controllers_yaml",
            default_value=default_controllers_yaml,
            description="Absolute path to ros2_control controllers YAML.",
        ),
        DeclareLaunchArgument(
            "bridge_config",
            default_value=default_bridge_config,
            description="Absolute path to ros_gz_bridge YAML configuration.",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params_file,
            description="Absolute path to centralized Dingo-X ROS 2 parameter YAML.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=default_rviz_config,
            description="Absolute path to RViz2 configuration file.",
        ),
    ]

    # -------------------------------------------------------------------------
    # Environment Variables (must run BEFORE gz_sim.launch.py)
    # -------------------------------------------------------------------------
    set_ign_resource_path = AppendEnvironmentVariable(
        name="IGN_GAZEBO_RESOURCE_PATH",
        value=desc_share_parent,
        prepend=True,
    )
    set_gz_resource_path = AppendEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=desc_share_parent,
        prepend=True,
    )
    set_ign_plugin_path = AppendEnvironmentVariable(
        name="IGN_GAZEBO_SYSTEM_PLUGIN_PATH",
        value="/opt/ros/humble/lib",
        prepend=True,
    )
    set_gz_plugin_path = AppendEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value="/opt/ros/humble/lib",
        prepend=True,
    )

    # -------------------------------------------------------------------------
    # 1. Robot State Publisher (FIRST, publishes /robot_description)
    # -------------------------------------------------------------------------
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("quadruped_description"), "urdf", "dingo_x.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " use_sim:=true",
                " enable_payload:=",
                LaunchConfiguration("enable_payload"),
                " controllers_yaml:=",
                LaunchConfiguration("controllers_yaml"),
            ]
        ),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    # -------------------------------------------------------------------------
    # 2. Gazebo Fortress Simulator (`ros_gz_sim`)
    # -------------------------------------------------------------------------
    gz_sim_action = OpaqueFunction(function=_launch_gz_sim_opaque)

    # -------------------------------------------------------------------------
    # 3. ROS <-> Gazebo Transport Bridge (`ros_gz_bridge`)
    # -------------------------------------------------------------------------
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        parameters=[
            {
                "config_file": LaunchConfiguration("bridge_config"),
                "use_sim_time": True,
            }
        ],
    )

    # -------------------------------------------------------------------------
    # 4. Spawn Dingo-X Entity into Gazebo (`ros_gz_sim create`)
    # -------------------------------------------------------------------------
    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_dingo_x",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "dingo_x",
            "-x",
            LaunchConfiguration("spawn_x"),
            "-y",
            LaunchConfiguration("spawn_y"),
            "-z",
            LaunchConfiguration("spawn_z"),
            "-R",
            LaunchConfiguration("spawn_roll"),
            "-P",
            LaunchConfiguration("spawn_pitch"),
            "-Y",
            LaunchConfiguration("spawn_yaw"),
        ],
    )

    # Brief 1.5 s settle window ensures Gazebo world server is accepting /create under WSL2 load.
    delayed_spawn_entity = TimerAction(
        period=1.5,
        actions=[spawn_entity],
    )

    # -------------------------------------------------------------------------
    # 5. Deterministic ros2_control Spawner Chain
    #    create exit -> joint_state_broadcaster -> position_controller -> stand_hold / rviz2
    # -------------------------------------------------------------------------
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_joint_state_broadcaster",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
            "--switch-timeout",
            "30",
            "--service-call-timeout",
            "30",
        ],
    )

    position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_position_controller",
        output="screen",
        arguments=[
            "position_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
            "--switch-timeout",
            "30",
            "--service-call-timeout",
            "30",
        ],
    )

    stand_hold_node = Node(
        package="quadruped_bringup",
        executable="stand_hold_node.py",
        name="stand_hold_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("hold_stand")),
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": True},
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[{"use_sim_time": True}],
    )

    on_spawn_exit_load_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    on_jsb_exit_load_pos_ctrl = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[position_controller_spawner],
        )
    )

    on_pos_ctrl_exit_start_hold_and_rviz = RegisterEventHandler(
        OnProcessExit(
            target_action=position_controller_spawner,
            on_exit=[stand_hold_node, rviz_node],
        )
    )

    return LaunchDescription(
        [
            *declared_arguments,
            set_ign_resource_path,
            set_gz_resource_path,
            set_ign_plugin_path,
            set_gz_plugin_path,
            robot_state_publisher,
            gz_sim_action,
            ros_gz_bridge,
            delayed_spawn_entity,
            on_spawn_exit_load_jsb,
            on_jsb_exit_load_pos_ctrl,
            on_pos_ctrl_exit_start_hold_and_rviz,
        ]
    )
