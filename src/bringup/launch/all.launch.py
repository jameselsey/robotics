import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    EqualsSubstitution,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    laser_x = LaunchConfiguration("laser_x")
    laser_y = LaunchConfiguration("laser_y")
    laser_z = LaunchConfiguration("laser_z")
    laser_yaw = LaunchConfiguration("laser_yaw")

    # Get the path to the joystick launch file
    joystick_launch_path = os.path.join(
        get_package_share_directory("joystick"), "launch", "joystick.launch.py"
    )

    # Create an inclusion action for the joystick launch
    joystick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(joystick_launch_path),
        condition=IfCondition(LaunchConfiguration("enable_joystick")),
    )

    # Define the foxglove_bridge node
    foxglove_bridge_node = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        # The executable hosts a component which is itself named
        # foxglove_bridge. Give the host a distinct name so ROS does not see
        # two nodes with the same fully-qualified name.
        name="foxglove_bridge_launcher",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            {
                "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
                "use_compression": True,
                # Keep enough TF history to transform delayed 10 Hz scans against
                # the roughly 60 Hz transform stream. A depth of 1 made Foxglove
                # intermittently lose the robot and scan after reconnecting.
                "max_qos_depth": 100,
                "send_buffer_limit_bytes": 67108864,
                # Foxglove is used here for visualization and client publishing,
                # not parameter editing. Disabling parameter introspection avoids
                # repeated errors from Nav2's short-lived internal BT nodes.
                "capabilities": [
                    "clientPublish",
                    "services",
                    "connectionGraph",
                    "assets",
                ],
                # Expose only these topics to Foxglove (ECMAScript regex)
                "topic_whitelist": [
                    r"^(.*/)?camera_info$",
                    r"^(.*/)?cmd_vel$",
                    r"^(.*/)?image_viz/compressed$",
                    r"^(.*/)?joint_states$",
                    r"^(.*/)?goal_pose$",
                    r"^(.*/)?amcl_pose$",
                    r"^(.*/)?particle_cloud$",
                    r"^(.*/)?plan$",
                    r"^(.*/)?local_costmap/.*$",
                    r"^(.*/)?global_costmap/.*$",
                    r"^(.*/)?slam_toolbox/.*$",
                    r"^(.*/)?map_metadata$",
                    r"^(.*/)?map$",
                    r"^(.*/)?joy$",
                    r"^(.*/)?odom$",
                    # Expose the six-axis sensor stream to Foxglove.
                    r"^(.*/)?imu/data$",
                    r"^(.*/)?robot_description$",
                    r"^(.*/)?scan$",
                    r"^(.*/)?speech_input$",
                    r"^(.*/)?speech_output$",
                    r"^(.*/)?tf$",
                    r"^(.*/)?tf_static$",
                    r"^(.*/)?visualization_marker_array$",
                    r"^(.*/)?diagnostics$",
                    r"^(.*/)?foxglove_health$",
                    r"^(.*/)?navigation_diagnostics$",
                    r"^(.*/)?voice_transcript$",
                    r"^(.*/)?voice_state$",
                    r"^(.*/)?wheel_diagnostics$",
                ],
            }
        ],
    )

    # Drive controller node
    drive_controller_params = os.path.join(
        get_package_share_directory("drive_controller"),
        "config",
        "drive_controller.yaml",
    )
    drive_controller_node = Node(
        package="drive_controller",
        executable="drive_controller",
        name="drive_controller",
        condition=IfCondition(LaunchConfiguration("enable_robot_io")),
        output="screen",
        parameters=[
            LaunchConfiguration("drive_params_file"),
            {"hardware_backend": LaunchConfiguration("hardware_backend")},
        ],
    )

    imu_params = os.path.join(get_package_share_directory("drive_controller"), "config", "imu.yaml")
    imu_node = Node(
        package="drive_controller",
        executable="imu_preview",
        condition=IfCondition(
            AndSubstitution(
                LaunchConfiguration("enable_robot_io"),
                AndSubstitution(
                    EqualsSubstitution(LaunchConfiguration("hardware_backend"), "mcu"),
                    LaunchConfiguration("enable_imu"),
                ),
            )
        ),
        output="screen",
        parameters=[
            LaunchConfiguration("imu_params_file"),
            # False keeps wheel odometry the sole authority for base_link.
            {"preview_tf": False},
        ],
    )

    # robot description node to get the urdf onto /robot_description
    # foxglove will need this if you want the model available
    urdf_path = os.path.join(get_package_share_directory("tank_description"), "urdf", "robot.urdf")
    with open(urdf_path, encoding="utf-8") as description_file:
        robot_description = description_file.read()
    robot_description_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        respawn=True,
        respawn_delay=2.0,
        parameters=[{"robot_description": robot_description}],
    )
    joint_state_pub = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        condition=IfCondition(LaunchConfiguration("enable_robot_io")),
    )
    base_to_laser_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_laser_tf",
        condition=IfCondition(LaunchConfiguration("enable_robot_io")),
        respawn=True,
        respawn_delay=2.0,
        arguments=[
            "--x",
            laser_x,
            "--y",
            laser_y,
            "--z",
            laser_z,
            "--roll",
            "0.0",
            "--pitch",
            "0.0",
            "--yaw",
            laser_yaw,
            "--frame-id",
            "base_link",
            "--child-frame-id",
            "laser",
        ],
        output="screen",
    )
    foxglove_health_node = Node(
        package="bringup",
        executable="foxglove_health_monitor.py",
        name="foxglove_health_monitor",
        condition=IfCondition(LaunchConfiguration("enable_robot_io")),
        output="screen",
        respawn=True,
        respawn_delay=2.0,
    )

    senses_share_dir = get_package_share_directory("senses")
    eyes_launch_path = os.path.join(senses_share_dir, "launch", "senses.launch.py")
    bringup_share_dir = get_package_share_directory("bringup")
    slam_launch_path = os.path.join(bringup_share_dir, "launch", "slam.launch.py")
    nav2_launch_path = os.path.join(bringup_share_dir, "launch", "nav2.launch.py")
    localization_launch_path = os.path.join(bringup_share_dir, "launch", "localization.launch.py")

    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_robot_io", default_value="true"),
            DeclareLaunchArgument("hardware_backend", default_value="mcu"),
            # Enable /imu/data on MCU hardware. Set false for a robot without the sensor.
            DeclareLaunchArgument("enable_imu", default_value="true"),
            # Absolute path to IMU sampling and startup filter parameters.
            DeclareLaunchArgument("imu_params_file", default_value=imu_params),
            DeclareLaunchArgument("enable_joystick", default_value="true"),
            DeclareLaunchArgument("enable_mapping", default_value="true"),
            DeclareLaunchArgument("foxglove_port", default_value="8765"),
            DeclareLaunchArgument("drive_params_file", default_value=drive_controller_params),
            DeclareLaunchArgument(
                "enable_navigation",
                default_value="false",
                description="Start Nav2 navigation servers as part of all.launch.py",
            ),
            DeclareLaunchArgument(
                "use_saved_map",
                default_value="false",
                description="Use map-server and AMCL instead of online SLAM mapping",
            ),
            DeclareLaunchArgument(
                "saved_map_file",
                default_value=os.environ.get("ROBOT_MAP_FILE", os.path.abspath("maps/house.yaml")),
                description="Occupancy-map YAML used when use_saved_map is true",
            ),
            DeclareLaunchArgument("laser_x", default_value="0.0"),
            DeclareLaunchArgument("laser_y", default_value="0.0"),
            DeclareLaunchArgument("laser_z", default_value="0.16"),
            DeclareLaunchArgument("laser_yaw", default_value="3.141592653589793"),
            DeclareLaunchArgument(
                "localization_pose_file",
                default_value=os.path.join(
                    os.environ.get("ROS_HOME", os.path.expanduser("~/.ros")),
                    "robopi",
                    "localization_pose.json",
                ),
                description="Runtime file used to restore the last AMCL pose",
            ),
            DeclareLaunchArgument("initial_pose_x", default_value="-0.819"),
            DeclareLaunchArgument("initial_pose_y", default_value="0.823"),
            DeclareLaunchArgument("initial_pose_yaw", default_value="1.221"),
            joystick_launch,
            foxglove_bridge_node,
            drive_controller_node,
            imu_node,
            robot_description_node,
            joint_state_pub,
            base_to_laser_tf,
            foxglove_health_node,
            IncludeLaunchDescription(PythonLaunchDescriptionSource(eyes_launch_path)),
            GroupAction(
                condition=IfCondition(LaunchConfiguration("enable_mapping")),
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(slam_launch_path),
                        condition=UnlessCondition(LaunchConfiguration("use_saved_map")),
                    ),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(localization_launch_path),
                        condition=IfCondition(LaunchConfiguration("use_saved_map")),
                        launch_arguments={
                            "map": LaunchConfiguration("saved_map_file"),
                            "pose_file": LaunchConfiguration("localization_pose_file"),
                            "initial_pose_x": LaunchConfiguration("initial_pose_x"),
                            "initial_pose_y": LaunchConfiguration("initial_pose_y"),
                            "initial_pose_yaw": LaunchConfiguration("initial_pose_yaw"),
                        }.items(),
                    ),
                ],
            ),
            TimerAction(
                period=8.0,
                condition=IfCondition(LaunchConfiguration("enable_navigation")),
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(nav2_launch_path),
                    )
                ],
            ),
        ]
    )
