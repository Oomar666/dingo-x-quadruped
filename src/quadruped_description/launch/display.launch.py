"""Interactive RViz2 display launch file for Dingo-X (quadruped_description)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("quadruped_description")
    default_rviz = os.path.join(pkg_share, "rviz", "dingo_x_display.rviz")
    default_controllers = os.path.join(pkg_share, "config", "controllers.yaml")

    use_gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch joint_state_publisher_gui when true, headless joint_state_publisher when false.",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Launch RViz2 visualization.",
    )
    use_sim_arg = DeclareLaunchArgument(
        "use_sim",
        default_value="true",
        description="Use Gazebo Fortress gz_ros2_control tags when true, hardware HAL when false.",
    )
    enable_payload_arg = DeclareLaunchArgument(
        "enable_payload",
        default_value="false",
        description="Enable +0.25 kg top payload inertia (3.180 kg gross vs 2.930 kg nominal).",
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_rviz,
        description="Absolute path to RViz2 configuration file.",
    )

    xacro_file = PathJoinSubstitution(
        [FindPackageShare("quadruped_description"), "urdf", "dingo_x.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " use_sim:=",
                LaunchConfiguration("use_sim"),
                " enable_payload:=",
                LaunchConfiguration("enable_payload"),
                " controllers_yaml:=",
                default_controllers,
            ]
        ),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    # Nominal standing pose default for joint_state_publisher_gui / joint_state_publisher
    nominal_zeros = {
        "fl_haa_joint": 0.0,
        "fl_hfe_joint": 0.7503,
        "fl_kfe_joint": -1.4470,
        "fr_haa_joint": 0.0,
        "fr_hfe_joint": 0.7503,
        "fr_kfe_joint": -1.4470,
        "rl_haa_joint": 0.0,
        "rl_hfe_joint": 0.7503,
        "rl_kfe_joint": -1.4470,
        "rr_haa_joint": 0.0,
        "rr_hfe_joint": 0.7503,
        "rr_kfe_joint": -1.4470,
    }

    jsp_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        condition=IfCondition(LaunchConfiguration("gui")),
        parameters=[{"zeros": nominal_zeros}],
    )

    jsp_headless = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        condition=UnlessCondition(LaunchConfiguration("gui")),
        parameters=[{"zeros": nominal_zeros}],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", LaunchConfiguration("rviz_config")],
    )

    return LaunchDescription(
        [
            use_gui_arg,
            use_rviz_arg,
            use_sim_arg,
            enable_payload_arg,
            rviz_config_arg,
            robot_state_publisher,
            jsp_gui,
            jsp_headless,
            rviz_node,
        ]
    )
