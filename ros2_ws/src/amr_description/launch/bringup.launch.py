"""
intelligent-amr bringup:
  robot_state_publisher (URDF) + amr_bridge (STM32) + RPLIDAR A3 + RViz

Kullanim:
  ros2 launch amr_description bringup.launch.py
  ros2 launch amr_description bringup.launch.py lidar:=false rviz:=false
  ros2 launch amr_description bringup.launch.py port:=/dev/ttyACM1 lidar_port:=/dev/ttyUSB1

Harita cikarmak icin: ros2 launch amr_description mapping.launch.py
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

    port = LaunchConfiguration('port')
    lidar_port = LaunchConfiguration('lidar_port')
    use_lidar = LaunchConfiguration('lidar')
    use_rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/amr_stm32',
                              description='STM32 USB seri portu'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar',
                              description='RPLIDAR seri portu'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='RPLIDAR baslatilsin mi'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='RViz acilsin mi'),
        DeclareLaunchArgument('min_turn_w', default_value='1.0',
                              description='Yerinde donus alt siniri (rad/s); 0 = kapali'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(pkg, 'rviz', 'robot.rviz'),
                              description='RViz ayar dosyasi'),

        # URDF -> TF (base_footprint -> base_link -> teker, caster, lidar)
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen'),

        # STM32 koprusu: /cmd_vel -> $V, $O -> /odom + TF odom -> base_footprint
        Node(package='amr_bridge', executable='serial_bridge',
             parameters=[{
                 'port': port,
                 'min_turn_w': ParameterValue(LaunchConfiguration('min_turn_w'),
                                              value_type=float),
             }],
             output='screen'),

        # RPLIDAR A3 -> /scan (lidar_link cercevesinde)
        Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
             parameters=[{
                 'channel_type': 'serial',
                 'serial_port': lidar_port,
                 'serial_baudrate': 256000,
                 'frame_id': 'lidar_link',
                 'inverted': False,
                 'angle_compensate': True,
                 'scan_mode': 'Sensitivity',
             }],
             condition=IfCondition(use_lidar),
             output='screen'),

        Node(package='rviz2', executable='rviz2',
             arguments=['-d', rviz_config],
             condition=IfCondition(use_rviz),
             output='screen'),
    ])
