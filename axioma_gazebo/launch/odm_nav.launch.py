"""ODM 지형 위에서 Axioma Nav2 실행 (라이다·AMCL 없이, 경사 비용 맵 사용).

위치: Axioma_robot/src/axioma_gazebo/launch/odm_nav.launch.py
먼저 odm_terrain.launch.py 를 static_map_odom:=true 로 띄운 뒤, 다른 터미널에서:
  ros2 launch axioma_gazebo odm_nav.launch.py \
    map:=$HOME/datasets/sample_terrain/terrain/axioma_costmap.yaml \
    params_file:=$HOME/datasets/sample_terrain/terrain/axioma_nav2_terrain.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav2_bringup = get_package_share_directory('nav2_bringup')
    axioma_nav = get_package_share_directory('axioma_navigation')
    params = LaunchConfiguration('params_file')

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        output='screen',
        parameters=[{'use_sim_time': True, 'yaml_filename': LaunchConfiguration('map')}])
    map_lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map', output='screen',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}])

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                          'params_file': params}.items())

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2_nav', output='screen',
        arguments=['-d', os.path.join(axioma_nav, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('map', description='axioma_costmap.yaml 절대경로'),
        DeclareLaunchArgument('params_file', description='axioma_nav2_terrain.yaml 절대경로'),
        map_server, map_lifecycle, navigation, rviz,
    ])
