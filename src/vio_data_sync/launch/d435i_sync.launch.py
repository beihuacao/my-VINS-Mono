from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch_ros.actions import SetParameter
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    log_level_argument = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="Logging level for my-VINS-Mono nodes",
    )

    realsense_launch_file = Path(
        get_package_share_directory("realsense2_camera")
    ) / "launch" / "rs_launch.py"

    feature_tracker_share = Path(
        get_package_share_directory("feature_tracker")
    )
    feature_config = feature_tracker_share / "config" / "d435i.yaml"

    imu_frontend_share = Path(
            get_package_share_directory("imu_frontend")
    )
    imu_config = imu_frontend_share / "config" / "d435i.yaml"

    realsense_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(realsense_launch_file)
        ),
        launch_arguments={
            "log_level": "info",
            "initial_reset": "true",
            "enable_color": "false",
            "enable_depth": "false",
            "enable_infra1": "true",
            "enable_infra2": "false",
            "depth_module.infra_profile": "640x480x30",
            "enable_gyro": "true",
            "enable_accel": "true",
            "unite_imu_method": "2",
        }.items(),
    )

    realsense_driver = GroupAction(
        scoped=True,
        actions=[
            SetParameter(
                name="depth_module.emitter_enabled",
                value=0,
            ),
            realsense_include,
        ],
    )

    feature_tracker_node = Node(
        package="feature_tracker",
        executable="feature_tracker_node",
        name="feature_tracker",
        output="screen",
        parameters=[str(feature_config)],
    )

    data_sync_node = Node(
        package="vio_data_sync",
        executable="data_sync_node",
        name="vio_data_sync",
        output="screen",
        parameters=[
            str(imu_config),
            {
            "feature_topic":
                "/feature_tracker/features",
            "imu_topic":
                "/camera/camera/imu",
            },
        ],
        ros_arguments=[
            "--log-level",
            "info",

            "--log-level",
            [
                "vio_data_sync:=",
                LaunchConfiguration("log_level"),
            ],
        ]
    )

    return LaunchDescription([
        log_level_argument,
        realsense_driver,
        feature_tracker_node,
        data_sync_node,
    ])
