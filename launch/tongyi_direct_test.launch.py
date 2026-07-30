from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Minimal launch: driver node only, no teleop. Good for scripted testing."""
    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('tongyi_canopen_driver'),
                'config',
                'tongyi_direct_test.yaml',
            ]),
            description='Path to TongYi direct test YAML config',
        ),
        Node(
            package='tongyi_canopen_driver',
            executable='tongyi_canopen_node',
            name='tongyi_canopen_node',
            output='screen',
            parameters=[config_file],
        ),
    ])
