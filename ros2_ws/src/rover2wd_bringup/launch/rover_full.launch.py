import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory("rover2wd_bringup")
    urdf_path = os.path.join(bringup_share, "urdf", "rover2wd.urdf")
    ekf_config = os.path.join(bringup_share, "config", "ekf.yaml")
    slam_config = os.path.join(bringup_share, "config", "slam_toolbox_online_async.yaml")
    nav2_config = os.path.join(bringup_share, "config", "nav2_params.yaml")

    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()

    sim_arg = DeclareLaunchArgument("sim", default_value="false")
    use_slam_arg = DeclareLaunchArgument("use_slam", default_value="true")
    use_nav2_arg = DeclareLaunchArgument("use_nav2", default_value="true")
    rover_ip_arg = DeclareLaunchArgument("rover_ip", default_value="rover2wd.local")
    transport_arg = DeclareLaunchArgument("transport", default_value="auto")
    serial_port_arg = DeclareLaunchArgument("serial_port", default_value="auto")
    serial_baud_arg = DeclareLaunchArgument("serial_baud", default_value="115200")

    sim = LaunchConfiguration("sim")
    use_slam = LaunchConfiguration("use_slam")
    use_nav2 = LaunchConfiguration("use_nav2")
    rover_ip = LaunchConfiguration("rover_ip")
    transport = LaunchConfiguration("transport")
    serial_port = LaunchConfiguration("serial_port")
    serial_baud = LaunchConfiguration("serial_baud")

    effective_rover_ip = PythonExpression(
        ["'127.0.0.1' if '", sim, "'.lower() == 'true' else '", rover_ip, "'"]
    )
    publish_fallback_tf = PythonExpression(
        ["'", use_slam, "'.lower() != 'true'"]
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": False}],
    )

    sim_rover_node = Node(
        package="rover2wd_bridge",
        executable="sim_rover_node",
        name="sim_rover_node",
        output="screen",
        condition=IfCondition(sim),
        parameters=[
            {
                "cmd_host": "0.0.0.0",
                "cmd_port": 14550,
                "telem_host": "127.0.0.1",
                "telem_port": 14551,
                "physics_rate_hz": 60.0,
                "telem_rate_hz": 25.0,
            }
        ],
    )

    udp_bridge_node = Node(
        package="rover2wd_bridge",
        executable="udp_bridge_node",
        name="udp_bridge_node",
        output="screen",
        parameters=[
            {
                "rover_ip": effective_rover_ip,
                "rover_cmd_port": 14550,
                "telem_bind_ip": "0.0.0.0",
                "telem_port": 14551,
                "tof_pitch_deg": 0.0,
                "cmd_vel_watchdog_ms": 500,
                "transport": transport,
                "serial_port": serial_port,
                "serial_baud": serial_baud,
            }
        ],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config, {"use_sim_time": False}],
    )

    fallback_mapper_node = Node(
        package="rover2wd_bridge",
        executable="fallback_mapper_node",
        name="fallback_mapper_node",
        output="screen",
        parameters=[
            {
                "resolution_m": 0.04,
                "width_cells": 200,
                "height_cells": 200,
                "origin_x_m": -4.0,
                "origin_y_m": -4.0,
                "publish_map_to_odom_tf": publish_fallback_tf,
                "publish_rate_hz": 2.0,
            }
        ],
    )

    slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        condition=IfCondition(use_slam),
        parameters=[slam_config, {"use_sim_time": False}],
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])
        ),
        condition=IfCondition(use_nav2),
        launch_arguments={
            "use_sim_time": "false",
            "params_file": nav2_config,
            "autostart": "true",
        }.items(),
    )

    return LaunchDescription(
        [
            sim_arg,
            use_slam_arg,
            use_nav2_arg,
            rover_ip_arg,
            transport_arg,
            serial_port_arg,
            serial_baud_arg,
            robot_state_publisher_node,
            sim_rover_node,
            udp_bridge_node,
            ekf_node,
            fallback_mapper_node,
            slam_toolbox_node,
            nav2_launch,
        ]
    )
