import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    core_share = get_package_share_directory("agri_rover_core")
    params_file = os.path.join(core_share, "config", "greenhouse_params.yaml")
    rviz_config = os.path.join(core_share, "config", "agri_rover.rviz")
    urdf_file = os.path.join(core_share, "urdf", "agri_rover.urdf.xacro")

    use_rviz = LaunchConfiguration("use_rviz")
    use_web = LaunchConfiguration("use_web")
    web_port = LaunchConfiguration("web_port")
    auto_start = LaunchConfiguration("auto_start")
    spawn_initial_obstacle = LaunchConfiguration("spawn_initial_obstacle")

    robot_description = ParameterValue(
        Command(["xacro ", urdf_file]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_web", default_value="true"),
        DeclareLaunchArgument("web_port", default_value="8080"),
        DeclareLaunchArgument("auto_start", default_value="true"),
        DeclareLaunchArgument("spawn_initial_obstacle", default_value="true"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="agri_rover_core",
            executable="greenhouse_sim_node",
            name="greenhouse_sim_node",
            output="screen",
            parameters=[
                params_file,
                {"spawn_initial_obstacle": spawn_initial_obstacle},
            ],
        ),
        Node(
            package="agri_rover_core",
            executable="row_inspector_node",
            name="row_inspector_node",
            output="screen",
            parameters=[
                params_file,
                {"auto_start": auto_start},
            ],
        ),
        Node(
            package="agri_rover_web",
            executable="web_bridge_node",
            name="web_bridge_node",
            output="screen",
            condition=IfCondition(use_web),
            parameters=[
                params_file,
                {"port": web_port},
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(use_rviz),
        ),
    ])
