"""Bring up the calibration node with explicit topic and frame arguments."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("imu_topic", default_value="/imu/data_raw"),
            DeclareLaunchArgument("frame_id", default_value="imu_link"),
            DeclareLaunchArgument("sample_count", default_value="2000"),
            DeclareLaunchArgument("gate_window", default_value="50"),
            DeclareLaunchArgument("output_file", default_value="imu_calibration.yaml"),
            Node(
                package="imu_calib",
                executable="calibrate",
                name="imu_calibrate",
                output="screen",
                parameters=[
                    {
                        "imu_topic": LaunchConfiguration("imu_topic"),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "sample_count": LaunchConfiguration("sample_count"),
                        "gate_window": LaunchConfiguration("gate_window"),
                        "output_file": LaunchConfiguration("output_file"),
                    }
                ],
            ),
        ]
    )
