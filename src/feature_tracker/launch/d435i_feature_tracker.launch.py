from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_share = Path(
        get_package_share_directory("feature_tracker")
    )

    config_file = package_share / "config" / "d435i.yaml"

    feature_tracker_node = Node(
        package="feature_tracker",
        executable="feature_tracker_node",
        name="feature_tracker",
        output="screen",
        parameters=[str(config_file)],
    )

    return LaunchDescription([
        feature_tracker_node,
    ])