# 파일 역할: 검출 노드(3-1), 추종·촬영 노드(3-2), ArUco 판독 노드를 ROS 실행 파일로 등록하고 설정·런치·가중치 파일을 설치하는 설정.
from glob import glob

from setuptools import find_packages, setup

package_name = 'ant_detection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'tools']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/weights', [
            'weights/ant_pose_11n.pt',
            'weights/ant_gaiter_11n.pt',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'detector_node = ant_detection.detector_node:main',
            'follower_node = ant_detection.follower_node:main',
            'amr_aruco_tracker_node = ant_detection.amr_aruco_tracker_node:main',
        ],
    },
)
