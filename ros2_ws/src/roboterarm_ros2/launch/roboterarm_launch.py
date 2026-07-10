"""
ROS2 Launch-Datei für den Roboterarm-Node.

Verwendung:
    ros2 launch roboterarm_ros2 roboterarm_launch.py
    ros2 launch roboterarm_ros2 roboterarm_launch.py port:=/dev/ttyUSB1 speed_deg_s:=45.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Launch-Argumente
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                             description='Serieller Port für RS485-Adapter'),
        DeclareLaunchArgument('speed_deg_s', default_value='30.0',
                             description='Gelenkgeschwindigkeit in °/s'),
        DeclareLaunchArgument('test_mode', default_value='true',
                             description='Testmodus mit limitierter Geschwindigkeit'),
        DeclareLaunchArgument('speed_factor', default_value='0.5',
                             description='Geschwindigkeitsfaktor (0.1–1.0)'),
        DeclareLaunchArgument('publish_rate_hz', default_value='10.0',
                             description='JointState Publish-Rate in Hz'),
        DeclareLaunchArgument('auto_connect', default_value='false',
                             description='Automatisch verbinden beim Start'),

        # Roboterarm-Node
        Node(
            package='roboterarm_ros2',
            executable='robot_node',
            name='roboterarm_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'speed_deg_s': LaunchConfiguration('speed_deg_s'),
                'test_mode': LaunchConfiguration('test_mode'),
                'speed_factor': LaunchConfiguration('speed_factor'),
                'publish_rate_hz': LaunchConfiguration('publish_rate_hz'),
                'auto_connect': LaunchConfiguration('auto_connect'),
            }],
        ),
    ])
