"""Axioma 로봇을 ODM 파이프라인이 만든 Gazebo Fortress 월드에 스폰한다.

위치: Axioma_robot/src/axioma_gazebo/launch/odm_terrain.launch.py
(setup.py가 launch/*.launch.py를 자동 설치하므로 colcon build만 다시 하면 된다)

사용 예:
  ros2 launch axioma_gazebo odm_terrain.launch.py \
      world:=$HOME/datasets/sample_terrain/gazebo_world/generated_world.sdf \
      spawn_z:=<make world 출력의 'Suggested ROBOT_Z near origin' 값>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_axioma_gazebo = get_package_share_directory('axioma_gazebo')

    world = LaunchConfiguration('world')
    use_ekf = LaunchConfiguration('use_ekf')
    use_rviz = LaunchConfiguration('use_rviz')
    use_teleop = LaunchConfiguration('use_teleop')
    static_map_odom = LaunchConfiguration('static_map_odom')

    # Gazebo + 브리지 + robot_state_publisher + EKF + 스폰은 기존 simulation.launch.py가 전부 처리
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_axioma_gazebo, 'launch', 'simulation.launch.py')),
        launch_arguments={
            'world': world,
            'use_ekf': use_ekf,
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_z': LaunchConfiguration('spawn_z'),
            'spawn_yaw': LaunchConfiguration('spawn_yaw'),
        }.items())

    # 산악 지형에서는 2D 라이다 + AMCL 위치추정이 의미가 없으므로,
    # 시뮬레이션에서는 map -> odom 을 고정(스폰 위치 = map 상의 위치)으로 둔다.
    # spawn_x/y/yaw 를 0이 아닌 값으로 쓰면 여기 값도 같이 맞춰야 한다.
    map_to_odom = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='map_to_odom',
        arguments=['--x', LaunchConfiguration('spawn_x'),
                   '--y', LaunchConfiguration('spawn_y'),
                   '--yaw', LaunchConfiguration('spawn_yaw'),
                   '--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(static_map_odom))

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(pkg_axioma_gazebo, 'rviz', 'terrain_demo.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz))

    teleop_gui = Node(
        package='axioma_teleop_gui', executable='teleop_gui',
        name='axioma_teleop_gui', output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_teleop))

    return LaunchDescription([
        DeclareLaunchArgument('world', description='ODM 파이프라인이 만든 generated_world.sdf 절대경로'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='1.0',
                              description='지면보다 높아야 함. make world 의 Suggested ROBOT_Z 사용'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_teleop', default_value='true'),
        DeclareLaunchArgument('static_map_odom', default_value='false',
                              description='Nav2(AMCL 없이)를 붙일 때 true'),
        simulation, map_to_odom, rviz, teleop_gui,
    ])
