"""
intelligent-amr otonom navigasyon (Nav2):
  bringup (robot + LiDAR) + map_server + AMCL + Nav2 (planlayici, kontrolcu, davranislar)

Kullanim (Jetson'da, SSH):
  ros2 launch amr_description navigation.launch.py
  ros2 launch amr_description navigation.launch.py map:=$HOME/intelligent-amr/maps/lab_v2.yaml

Laptopta:
  rviz2 -d $(ros2 pkg prefix amr_description)/share/amr_description/rviz/nav.rviz
  1) "2D Pose Estimate": robotun haritadaki yerini ve yonunu goster
  2) "2D Goal Pose": hedefi tikla

Komut zinciri:
  controller_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel -> amr_bridge -> STM32
Navigasyon sirasinda teleop KAPALI olmali (iki kaynak ayni /cmd_vel'e yazar).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('amr_description')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    default_map = os.path.join(os.path.expanduser('~'), 'intelligent-amr', 'maps', 'lab_v3.yaml')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'bringup.launch.py')),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
            'rviz': LaunchConfiguration('rviz'),
            'rviz_config': os.path.join(pkg, 'rviz', 'nav.rviz'),
        }.items())

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'false',
            'slam': 'False',
            'autostart': 'true',
            'use_composition': 'False',   # her dugum ayri surec: loglar daha okunakli
            'use_respawn': 'False',
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/amr_stm32'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Jetson (SSH) uzerinde false; RViz laptopta acilir'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Harita .yaml dosyasi'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(pkg, 'config', 'nav2.yaml')),
        bringup,
        nav2,
    ])
