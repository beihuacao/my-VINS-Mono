from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    log_level_argument = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="Logging level for vio_data_sync",
    )

    feature_tracker_share = Path(
        get_package_share_directory("feature_tracker")
    )
    feature_config = feature_tracker_share / "config" / "euroc.yaml"

    imu_frontend_share = Path(
        get_package_share_directory("imu_frontend")
    )
    imu_config = imu_frontend_share / "config" / "euroc.yaml"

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
                "feature_topic": "/feature_tracker/features",
                "imu_topic": "/imu0",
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
        ],
    )

    return LaunchDescription([
        log_level_argument,
        feature_tracker_node,
        data_sync_node,
    ])
