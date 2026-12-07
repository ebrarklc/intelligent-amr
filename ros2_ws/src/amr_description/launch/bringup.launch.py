"""
intelligent-amr bringup:
  robot_state_publisher (URDF) + amr_bridge (STM32 USB koprusu) + RViz (istege bagli)

Kullanim:
  ros2 launch amr_description bringup.launch.py
  ros2 launch amr_description bringup.launch.py rviz:=false port:=/dev/ttyACM1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('amr_description')
    xacro_file = os.path.join(pkg, 'urdf', 'amr.urdf.xacro')
    rviz_file = os.path.join(pkg, 'rviz', 'amr.rviz')

    port = LaunchConfiguration('port')
    use_rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0',
                              description='STM32 USB seri portu'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='RViz acilsin mi'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen'),

        Node(package='amr_bridge', executable='serial_bridge',
             parameters=[{'port': port}],
             output='screen'),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_file],
             condition=IfCondition(use_rviz),
             output='screen'),
    ])
