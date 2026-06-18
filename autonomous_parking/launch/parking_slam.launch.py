"""parking_slam.launch.py — 주차장 SLAM 매핑 전용 launch.

이 launch는 자율 주차 실행 전 '지도 제작' 단계에서 사용한다.
slam_toolbox가 LiDAR 스캔을 쌓아 주차장 occupancy grid map을 만들고,
사용자가 teleop으로 차를 운전해 전체 주차장을 탐색한다.

실행 순서:
  1. 이 launch 실행 → Gazebo + slam_toolbox 구동
  2. 별도 터미널에서 teleop으로 주차장 전체 주행
       ros2 run teleop_twist_keyboard teleop_twist_keyboard
  3. 맵이 충분히 만들어지면 저장:
       ros2 run nav2_map_server map_saver_cli -f ~/parking_map
       산출물: ~/parking_map.pgm, ~/parking_map.yaml
  4. 이 launch 종료 후 parking_sim.launch.py 에 map 인수 전달:
       ros2 launch autonomous_parking parking_sim.launch.py \\
           map:=$HOME/parking_map.yaml

매핑 팁:
  - 빈 주차장(차 없는 상태)에서 매핑해야 static map이 영구 구조물(벽·방지턱)만 담음
  - 주차장 외곽 벽을 따라 천천히 한 바퀴 돈 다음 내부 통로를 훑는다
  - RViz에서 /map 토픽을 추가해 실시간 맵 생성을 확인한다
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_MAP_WORLDS = {
    'compact': 'compact_lot.world',
    'complex': 'complex_lot.world',
}


def _env_path(var_name, *paths):
    entries = [p for p in os.environ.get(var_name, '').split(os.pathsep) if p]
    for path in paths:
        if path and path not in entries:
            entries.append(path)
    return os.pathsep.join(entries)


def _launch_setup(context, *args, **kwargs):
    pkg_dir       = get_package_share_directory('autonomous_parking')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    models_path         = os.path.join(pkg_dir, 'models')
    gazebo_model_path   = '/usr/share/gazebo-11/models'
    gazebo_resource_path = '/usr/share/gazebo-11'

    map_config = LaunchConfiguration('map_config').perform(context)
    world_name = _MAP_WORLDS.get(map_config, 'parking_lot.world')
    world_file = os.path.join(pkg_dir, 'worlds', world_name)

    slam_params   = os.path.join(pkg_dir, 'config', 'slam_params.yaml')
    parking_rviz  = os.path.join(pkg_dir, 'config', 'parking.rviz')

    return [
        LogInfo(msg=(
            '[parking_slam] SLAM 매핑 모드 시작\n'
            '  1. teleop으로 주차장 전체를 주행하세요:\n'
            '       ros2 run teleop_twist_keyboard teleop_twist_keyboard\n'
            '  2. 매핑 완료 후 저장:\n'
            '       ros2 run nav2_map_server map_saver_cli -f ~/parking_map\n'
            '  3. 저장된 맵으로 주차 시뮬레이션 실행:\n'
            '       ros2 launch autonomous_parking parking_sim.launch.py '
            'map:=$HOME/parking_map.yaml'
        )),

        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            _env_path('GAZEBO_MODEL_PATH', gazebo_model_path, models_path),
        ),
        SetEnvironmentVariable(
            'GAZEBO_RESOURCE_PATH',
            _env_path('GAZEBO_RESOURCE_PATH', gazebo_resource_path, pkg_dir),
        ),

        # ── Gazebo (빈 주차장 — 차량 미삽입) ──────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={'world': world_file}.items(),
        ),

        # ── TF: chassis → lidar_link ────────────────────────────────────
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_link_tf',
            arguments=['0', '0', '1.5', '0', '0', '0', 'chassis', 'lidar_link'],
        ),

        # ── cmd_vel_relay: /cmd_vel → /ego/cmd_vel (teleop 용) ──────────
        Node(
            package='autonomous_parking',
            executable='cmd_vel_relay',
            name='cmd_vel_relay',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),

        # ── slam_toolbox (mapping mode) ─────────────────────────────────
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params],
        ),

        # ── RViz2 (parking.rviz 기반 — Map 디스플레이 수동 추가 권장) ──
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', parking_rviz],
        ),
    ]


def generate_launch_description():
    map_config_arg = DeclareLaunchArgument(
        'map_config',
        default_value='default',
        description='주차장 월드: default | compact | complex',
    )

    return LaunchDescription([
        map_config_arg,
        OpaqueFunction(function=_launch_setup),
    ])
