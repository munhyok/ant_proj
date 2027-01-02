cmake_minimum_required(VERSION 3.8)
project(ant_interfaces)

# ROS 2 Jazzy 기본 C/C++ 경고 옵션
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_IS_CLANG)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ------------------------------------------------------------------------------
# 필수 빌드 도구 및 의존 패키지 탐색
# ------------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)  # .msg -> Python/C++ 코드 자동 생성기
find_package(std_msgs REQUIRED)                   # std_msgs/Header 사용
find_package(builtin_interfaces REQUIRED)         # builtin_interfaces/Time 사용
find_package(sensor_msgs REQUIRED)                # sensor_msgs/CompressedImage 사용
find_package(action_msgs REQUIRED)                # action 상태/결과 지원

# ------------------------------------------------------------------------------
# ROS 2 커스텀 액션(.action) · 메시지(.msg) 생성 대상 목록
# 주의: 의존 관계가 있는 메시지들을 함께 나열해야 합니다.
#   BandCandidateArray -> BandCandidate
#   ArucoShotArray -> ArucoShot -> ArucoRoi -> sensor_msgs/CompressedImage
# ------------------------------------------------------------------------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/FollowAndVerify.action"
  "msg/BandCandidate.msg"
  "msg/BandCandidateArray.msg"
  "msg/ArucoRoi.msg"
  "msg/ArucoShot.msg"
  "msg/ArucoShotArray.msg"
  "msg/ArucoResult.msg"
  DEPENDENCIES
    std_msgs
    builtin_interfaces
    sensor_msgs
    action_msgs
)

# 다른 패키지(ant_detection 등)가 이 패키지를 의존성으로
# 가져갈 수 있도록 런타임 의존성을 내보냅니다.
ament_export_dependencies(rosidl_default_runtime)

ament_package()
