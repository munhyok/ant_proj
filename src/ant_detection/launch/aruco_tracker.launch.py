# 파일 역할: 로봇 1대의 ArUco 판독 노드(amr_aruco_tracker_node)를 단독으로 실행하는 런치 파일.
"""
aruco_tracker.launch.py
================================================================================
역할:
    amr_aruco_tracker_node를 로봇 네임스페이스(robot4 / robot5)와 함께
    간편하게 단독 실행하는 ROS 2 Launch 파일입니다.
    detection.launch.py / marker.launch.py 와 동일하게 robot:= 인자와
    rokey_venv 우선(미존재 시 시스템 python3 폴백) 설정을 사용합니다.

실행 예시:
    # 기본값(robot4) 실행
    ros2 launch ant_detection aruco_tracker.launch.py

    # 5번 로봇용 실행
    ros2 launch ant_detection aruco_tracker.launch.py robot:=robot5
================================================================================
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VENV = Path(os.environ.get('ANT_PYTHON', '~/venvs/rokey_venv/bin/python')).expanduser()


def generate_launch_description():
    """robot launch 인자를 받아 해당 네임스페이스로 amr_aruco_tracker_node를 실행합니다."""
    cfg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot',
            default_value='robot4',
            description='대상 로봇 네임스페이스 (예: robot4, robot5)',
        ),
        DeclareLaunchArgument(
            'python',
            default_value=str(VENV) if VENV.exists() else '',
            description='실행 파이썬 경로 (기본: rokey_venv 우선, 없으면 시스템 python3)',
        ),
        Node(
            package='ant_detection',
            executable='amr_aruco_tracker_node',
            name='amr_aruco_tracker_node',
            namespace=cfg('robot'),
            prefix=cfg('python'),
            output='screen',
            parameters=[{'robot_ns': cfg('robot')}],
        ),
    ])
