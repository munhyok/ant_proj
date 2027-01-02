# 파일 역할: 로봇 1대의 검출 노드(3-1), 추종·촬영 노드(3-2), ArUco 판독 노드를 같은 네임스페이스 아래에서 함께 실행하는 통합 런치 파일.
"""로봇 한 대의 gaiter_detector_node(3-1), gaiter_follower_node(3-2), amr_aruco_tracker_node를 함께 켠다.
  ros2 launch ant_detection detection.launch.py robot:=robot4
"""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

VENV = Path(os.environ.get('ANT_PYTHON', '~/venvs/rokey_venv/bin/python')).expanduser()   # torch, ultralytics, cv2 가 있는 파이썬


def generate_launch_description():
    cfg = LaunchConfiguration
    pkg_share = FindPackageShare('ant_detection')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='robot4'),
        DeclareLaunchArgument('params', default_value=PathJoinSubstitution([pkg_share, 'config', 'params.yaml'])),
        DeclareLaunchArgument('pose_weights', default_value=PathJoinSubstitution([pkg_share, 'weights', 'ant_pose_11n.pt'])),
        DeclareLaunchArgument('yolo_weights', default_value=PathJoinSubstitution([pkg_share, 'weights', 'ant_gaiter_11n.pt'])),
        DeclareLaunchArgument('python', default_value=str(VENV) if VENV.exists() else ''),

        # [노드 1: 플로우차트 3-1] 발목 영역 추출 + 각반 검출 -> band_candidates 발행
        Node(
            package='ant_detection',
            executable='detector_node',
            name='gaiter_detector_node',
            namespace=cfg('robot'),
            prefix=cfg('python'),
            output='screen',
            parameters=[cfg('params'), {
                'pose_weights': ParameterValue(cfg('pose_weights'), value_type=str),
                'yolo_weights': ParameterValue(cfg('yolo_weights'), value_type=str),
            }],
        ),

        # [노드 2: 플로우차트 3-2] follow_and_verify 액션 서버 + 20 Hz 속도 제어 + 정지 후 5장 ROI 촬영
        Node(
            package='ant_detection',
            executable='follower_node',
            name='gaiter_follower_node',
            namespace=cfg('robot'),
            prefix=cfg('python'),
            output='screen',
            parameters=[cfg('params')],
        ),

        # [노드 3: ArUco 판독] aruco/shots(5장 × ROI) 수신 -> ID 판독 -> aruco/result 1회 응답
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
