"""Launch the ZED 2i camera using the official ROS 2 wrapper."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Create the standalone ATLAS ZED 2i launch description."""
    zed_camera_launch_file = PathJoinSubstitution([
        FindPackageShare('zed_wrapper'),
        'launch',
        'zed_camera.launch.py',
    ])

    atlas_config_file = PathJoinSubstitution([
        FindPackageShare('atlas_zed'),
        'config',
        'zed2i.yaml',
    ])

    include_camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(zed_camera_launch_file),
        launch_arguments={
            'camera_model': 'zed2i',
            'camera_name': 'zed',
            'ros_params_override_path': atlas_config_file,
            'publish_tf': 'false',
            'publish_map_tf': 'false',
            'publish_imu_tf': 'true',
        }.items(),
    )

    health_monitor = Node(
        package='atlas_zed',
        executable='health_monitor',
        name='zed_health_monitor',
        output='screen',
        parameters=[{
            'depth_topic': '/zed/zed_node/depth/depth_registered',
            'timeout_sec': 1.0,
            'check_period_sec': 0.2,
        }],
    )

    return LaunchDescription([
        include_camera,
        health_monitor,
    ])
