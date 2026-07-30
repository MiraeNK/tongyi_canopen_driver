from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration('config_file')
    teleop = LaunchConfiguration('teleop')

    return LaunchDescription([
        # ── Arguments ────────────────────────────────────────────────────────
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('tongyi_canopen_driver'),
                'config',
                'tongyi_direct_test.yaml',
            ]),
            description='Absolute path to the TongYi driver YAML config file.',
        ),
        DeclareLaunchArgument(
            'teleop',
            default_value='false',
            description=(
                'Set true to also launch teleop_twist_keyboard '
                'for interactive /cmd_vel control (opens an xterm window).'
            ),
        ),

        # ── TongYi CANopen driver ─────────────────────────────────────────────
        # Subscribes:  /cmd_vel  (geometry_msgs/Twist)
        # Publishes:   /odom     (nav_msgs/Odometry)
        #              TF odom → base_link
        Node(
            package='tongyi_canopen_driver',
            executable='tongyi_canopen_node',
            name='tongyi_canopen_node',
            output='screen',
            parameters=[config_file],
        ),

        # ── Optional keyboard teleop ──────────────────────────────────────────
        # Requires:  sudo apt install ros-jazzy-teleop-twist-keyboard
        #            xterm
        Node(
            package='teleop_twist_keyboard',
            executable='teleop_twist_keyboard',
            name='teleop_twist_keyboard',
            output='screen',
            prefix='xterm -e',
            remappings=[('/cmd_vel', '/cmd_vel')],
            condition=IfCondition(teleop),
        ),
    ])
