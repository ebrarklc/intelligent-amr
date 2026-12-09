"""
intelligent-amr harita cikarma:
  bringup (robot + LiDAR + RViz) + SLAM Toolbox (online async)

Kullanim:
  ros2 launch amr_description mapping.launch.py
  (ikinci terminal) ros2 run teleop_twist_keyboard teleop_twist_keyboard

Haritayi kaydetmek (SLAM acikken, ucuncu terminal):
  ros2 run nav2_map_server map_saver_cli -f ~/intelligent-amr/maps/<isim>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('amr_description')
    slam_pkg = get_package_share_directory('slam_toolbox')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'bringup.launch.py')),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
            'rviz': LaunchConfiguration('rviz'),
            'rviz_config': os.path.join(pkg, 'rviz', 'amr.rviz'),   # Fixed Frame: map
        }.items())

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'use_sim_time': 'false',
        }.items())

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/amr_stm32'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Jetson (SSH) uzerinde false'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(pkg, 'config', 'slam.yaml')),
        bringup,
        slam,
    ])
