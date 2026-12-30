"""Standalone, non-driving preview of the installed robot model."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model = Path(get_package_share_directory("tank_description")) / "urdf/robot.urdf"
    config = Path(get_package_share_directory("drive_controller")) / "config/imu.yaml"
    return LaunchDescription(
        [
            # TCP port (1–65535) for the Foxglove WebSocket.
            DeclareLaunchArgument("foxglove_port", default_value="8765"),
            # Startup-only absolute path to the preview filter YAML.
            DeclareLaunchArgument("imu_params_file", default_value=str(config)),
            Node(
                package="drive_controller",
                executable="imu_preview",
                parameters=[
                    LaunchConfiguration("imu_params_file"),
                    # True only here, where wheel odometry is absent.
                    {"preview_tf": True},
                ],
                on_exit=Shutdown(reason="IMU preview exited"),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": model.read_text()}],
            ),
            Node(package="joint_state_publisher", executable="joint_state_publisher"),
            # Tabletop convention only. No measured chassis mounting offset yet.
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--frame-id", "base_link", "--child-frame-id", "imu_link"],
            ),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="imu_foxglove_launcher",
                parameters=[
                    {
                        "port": ParameterValue(
                            LaunchConfiguration("foxglove_port"), value_type=int
                        ),
                        "capabilities": ["connectionGraph", "assets"],
                        "max_qos_depth": 100,
                        "topic_whitelist": [
                            r"^/(imu/data|tf|tf_static|robot_description|joint_states)$"
                        ],
                    }
                ],
            ),
        ]
    )
