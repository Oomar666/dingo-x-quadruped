"""Top-level simulation bringup launch file for Dingo-X.

Wraps `quadruped_bringup/launch/gazebo.launch.py` and attaches the Phase 6+
closed-loop control stack (`ik_solver_node`, `gait_controller_node`, and later
Phases 8-9 nodes) using the centralized `config/dingo_x_params.yaml` file.

Dual-Publisher Guard:
  `stand_hold_node` (inside `gazebo.launch.py`) is ONLY enabled when
  `enable_kinematics:=false` AND `hold_stand:=true`, guaranteeing that
  `stand_hold_node` and `ik_solver_node` NEVER contend on
  `/position_controller/commands`.

Usage examples:
  # Phase 7 full open-loop gait + analytical IK simulation (headless flat world):
  ros2 launch quadruped_bringup sim.launch.py

  # GUI simulation on ramp world with RViz2:
  ros2 launch quadruped_bringup sim.launch.py world:=ramp headless:=false use_rviz:=true

  # Phase 5 standalone stand-hold simulation (kinematics + gait disabled):
  ros2 launch quadruped_bringup sim.launch.py enable_kinematics:=false enable_gait:=false hold_stand:=true

  # Gross payload (3.180 kg) test on uneven terrain with IK + gait stack:
  ros2 launch quadruped_bringup sim.launch.py world:=uneven enable_payload:=true
"""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    default_params_file = PathJoinSubstitution(
        [FindPackageShare("quadruped_bringup"), "config", "dingo_x_params.yaml"]
    )
    gazebo_launch_path = PathJoinSubstitution(
        [FindPackageShare("quadruped_bringup"), "launch", "gazebo.launch.py"]
    )

    # -------------------------------------------------------------------------
    # Top-Level Launch Arguments (forwarded to gazebo.launch.py & control stack)
    # -------------------------------------------------------------------------
    declared_arguments = [
        DeclareLaunchArgument(
            "world",
            default_value="flat",
            description=(
                "Simulation world preset (flat, ramp, uneven, obstacles, friction, "
                "cross_slope) or explicit .sdf path."
            ),
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="true",
            description="Run Gazebo Fortress headless (-r -s) when true, GUI (-r) when false.",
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
            description="Initial robot Z height (m); 7 mm gentle settle above H_nom = 0.215 m.",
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
            "enable_kinematics",
            default_value="true",
            description="Launch Phase 6 analytical IK node (`quadruped_kinematics/ik_solver_node`).",
        ),
        DeclareLaunchArgument(
            "enable_gait",
            default_value="true",
            description="Launch Phase 7 gait controller (`quadruped_gait_controller/gait_controller_node`).",
        ),
        DeclareLaunchArgument(
            "enable_state_estimation",
            default_value="true",
            description="Launch Phase 8 IMU attitude estimator (`quadruped_state_estimation/imu_estimator_node`).",
        ),
        DeclareLaunchArgument(
            "enable_balance",
            default_value="true",
            description="Launch Phase 9 active balance controller (`quadruped_balance_controller/balance_controller_node`).",
        ),
        DeclareLaunchArgument(
            "enable_contact_monitor",
            default_value="true",
            description="Launch Phase 10 foot-contact monitor & terrain reflexes (`quadruped_contact_monitor/contact_monitor_node`).",
        ),
        DeclareLaunchArgument(
            "hold_stand",
            default_value="true",
            description=(
                "Enable standalone stand_hold_node.py (Phase 5). Automatically forced to "
                "false whenever enable_kinematics:=true to prevent dual publishers on "
                "/position_controller/commands."
            ),
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="false",
            description="Launch RViz2 visualization alongside Gazebo.",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params_file,
            description="Centralized Dingo-X master ROS 2 parameter YAML.",
        ),
    ]

    # -------------------------------------------------------------------------
    # Dual-Publisher Guard:
    # Only allow stand_hold_node inside gazebo.launch.py when enable_kinematics
    # is false AND hold_stand is true. Never allow both stand_hold_node and
    # ik_solver_node to publish to /position_controller/commands simultaneously.
    # -------------------------------------------------------------------------
    effective_hold_stand = PythonExpression(
        [
            "'true' if ('",
            LaunchConfiguration("enable_kinematics"),
            "'.strip().lower() not in ('true', '1', 'yes', 'on') and '",
            LaunchConfiguration("hold_stand"),
            "'.strip().lower() in ('true', '1', 'yes', 'on')) else 'false'",
        ]
    )

    # -------------------------------------------------------------------------
    # Core Gazebo Fortress + ros2_control Simulation Stack
    # -------------------------------------------------------------------------
    gazebo_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch_path),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "headless": LaunchConfiguration("headless"),
            "enable_payload": LaunchConfiguration("enable_payload"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_z": LaunchConfiguration("spawn_z"),
            "spawn_roll": LaunchConfiguration("spawn_roll"),
            "spawn_pitch": LaunchConfiguration("spawn_pitch"),
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
            "hold_stand": effective_hold_stand,
            "use_rviz": LaunchConfiguration("use_rviz"),
            "params_file": LaunchConfiguration("params_file"),
        }.items(),
    )

    # -------------------------------------------------------------------------
    # Phase 6: Analytical 12-DOF Inverse Kinematics (`ik_solver_node`, 100 Hz)
    # -------------------------------------------------------------------------
    ik_solver_node = Node(
        package="quadruped_kinematics",
        executable="ik_solver_node",
        name="ik_solver_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_kinematics")),
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": True},
        ],
    )

    # -------------------------------------------------------------------------
    # Phase 7: Locomotion Gait Controller (`gait_controller_node`, 100 Hz)
    # -------------------------------------------------------------------------
    gait_controller_node = Node(
        package="quadruped_gait_controller",
        executable="gait_controller_node",
        name="gait_controller_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_gait")),
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": True},
        ],
    )

    # -------------------------------------------------------------------------
    # Phase 8: Acceleration-Gated IMU State Estimator (`imu_estimator_node`, 200 Hz in / 100 Hz out)
    # -------------------------------------------------------------------------
    imu_estimator_node = Node(
        package="quadruped_state_estimation",
        executable="imu_estimator_node",
        name="imu_estimator_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_state_estimation")),
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": True},
        ],
    )

    # -------------------------------------------------------------------------
    # Phase 9: Active Balance Controller (`balance_controller_node`, 100 Hz / 20 Hz HUD)
    # -------------------------------------------------------------------------
    balance_controller_node = Node(
        package="quadruped_balance_controller",
        executable="balance_controller_node",
        name="balance_controller_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_balance")),
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": True},
        ],
    )

    # -------------------------------------------------------------------------
    # Phase 10: Foot-Contact Monitor & Terrain Reflexes (`contact_monitor_node`, 100 Hz)
    # -------------------------------------------------------------------------
    contact_monitor_node = Node(
        package="quadruped_contact_monitor",
        executable="contact_monitor_node",
        name="contact_monitor_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_contact_monitor")),
        parameters=[
            LaunchConfiguration("params_file"),
            {"use_sim_time": True},
        ],
    )

    # -------------------------------------------------------------------------
    # Phase 11+ Hardware Bringup Hook:
    #   `hardware.launch.py` (`use_sim:=false`, `quadruped_hardware_interface` /
    #   `DingoXHardwareInterface` @ 200 Hz dual 1 Mbps UART).
    # -------------------------------------------------------------------------

    return LaunchDescription(
        [
            *declared_arguments,
            gazebo_bringup,
            ik_solver_node,
            gait_controller_node,
            imu_estimator_node,
            balance_controller_node,
            contact_monitor_node,
        ]
    )
