"""ODM 지형 경로 탐색 한 번에 실행: 시뮬레이션 + 실제 위치 보정 + Nav2 + RViz.

위치: Axioma_robot/src/axioma_gazebo/launch/odm_full_nav.launch.py
사용 (simclean 후):
  ros2 launch axioma_gazebo odm_full_nav.launch.py
기본 경로는 ~/datasets/sample_terrain 기준. 다른 데이터셋이면 dataset:=... 로 지정.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

HOME = os.path.expanduser('~')


def generate_launch_description():
    pkg = get_package_share_directory('axioma_gazebo')
    ds = LaunchConfiguration('dataset')
    world_name = LaunchConfiguration('world_name')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'odm_terrain.launch.py')),
        launch_arguments={
            'world': PathJoinSubstitution([ds, 'gazebo_world', LaunchConfiguration('world_file')]),
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_z': LaunchConfiguration('spawn_z'),
            'use_rviz': 'false',
            'use_teleop': LaunchConfiguration('use_teleop'),
            'static_map_odom': 'false',   # map->odom 은 gt_localizer 가 담당
        }.items())

    # Gazebo 실제 위치 -> /gt_poses
    gt_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gt_pose_bridge',
        output='screen',
        arguments=[['/world/', world_name, '/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']],
        remappings=[(['/world/', world_name, '/dynamic_pose/info'], '/gt_poses')])

    gt_localizer = ExecuteProcess(
        cmd=['python3', LaunchConfiguration('gt_localizer'),
             '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen')

    nav = TimerAction(
        period=LaunchConfiguration('nav_delay'),
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'odm_nav.launch.py')),
            launch_arguments={
                'map': PathJoinSubstitution([ds, 'terrain', 'axioma_costmap.yaml']),
                'params_file': PathJoinSubstitution([ds, 'terrain', 'axioma_nav2_terrain.yaml']),
            }.items())])

    return LaunchDescription([
        DeclareLaunchArgument('dataset', default_value=os.path.join(HOME, 'datasets', 'sample_terrain')),
        DeclareLaunchArgument('world_file', default_value='test_nosensor_full.sdf'),
        DeclareLaunchArgument('world_name', default_value='ortho_world',
                              description='SDF 의 <world name>, Makeconfig WORLD_NAME'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='5.261'),
        DeclareLaunchArgument('use_teleop', default_value='false'),
        DeclareLaunchArgument('gt_localizer', default_value=os.path.join(
            HOME, 'odm-to-gazebo-terrain-pipeline', 'scripts', 'gt_localizer.py')),
        DeclareLaunchArgument('nav_delay', default_value='15.0',
                              description='시뮬레이션이 뜬 뒤 Nav2 시작까지 대기(초)'),
        sim, gt_bridge, gt_localizer, nav,
    ])
