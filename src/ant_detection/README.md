# `ant_detection`: 각반 검출 · 추종 · 정지 · ArUco ID 판독 통합 패키지

**ANT_PROJECT** Detection 파트 통합 ROS 2 패키지입니다 (`ament_python` / ROS 2 Jazzy).  
김용수(3-1 `gaiter_detector_node`, 3-2 `gaiter_follower_node`)와 장태원(`amr_aruco_tracker_node`)의 코드를 단일 패키지로 통합했습니다.

---

## 1. 파일 구성

| 경로 (`src/ant_detection/`) | 내용 |
| :--- | :--- |
| `ant_detection/detector_node.py` | **3-1 검출 노드** (`gaiter_detector_node`): 카메라 수신 → 발목·각반 검출 → `band_candidates` 발행 |
| `ant_detection/follower_node.py` | **3-2 추종·촬영 노드** (`gaiter_follower_node`): `follow_and_verify` 액션, 20 Hz `cmd_vel_nav`, 5장 `aruco/shots` 발행 |
| `ant_detection/amr_aruco_tracker_node.py` | **ArUco 판독 노드** (`amr_aruco_tracker_node`): `aruco/shots`(5장 × ROI) 수신 → ID 판독 → `aruco/result` 1회 응답 |
| `ant_detection/aruco_evaluator.py` | 순수 ArUco 판독·우선순위 로직 (`DICT_4X4_50`, `min_marker_px=20.0`, `is_target_person=true`만 `read_ids` 포함) |
| `ant_detection/detectors.py` | 발목 영역 추출(`AnkleFinder`) 및 각반 검출기(`GaiterDetector`: YOLO / HSV / LAB) |
| `ant_detection/follower.py` | 추종·재탐색·정지·촬영 판단 상태기계(`Follower`) |
| `ant_detection/geometry.py`, `defaults.py` | 640 정규화·원본 픽셀 크롭·방위각 계산 및 공통 QoS·기본 파라미터 |
| `config/params.yaml` | 조정 값 (플로우차트 값 / 숫자가 없어 정한 값 구분) |
| `weights/` | Pose(`ant_pose_11n.pt`) · 각반 YOLO(`ant_gaiter_11n.pt`) 가중치 |
| `launch/detection.launch.py` | **통합 런치** (`robot:=robot4` — 3개 노드 동시 실행) |
| `launch/marker.launch.py` | 개별 런치: 검출 + 추종 노드 2개만 실행 (`robot:=robot4`) |
| `launch/aruco_tracker.launch.py` | 개별 런치: ArUco 판독 노드만 실행 (`robot:=robot4`) |
| `test/` | 단위/통합 테스트 (`test_follower.py`, `test_vision.py`, `test_two_nodes.py`, `test_aruco_evaluator.py`, `mock_shots_publisher.py`, `live_oakd_aruco_check.py`) |
| `tools/` | 가상 세계(`fake_world.py`) 및 E2E 확인 도구(`e2e_check.py`) |

---

## 2. 빌드 및 실행

```bash
# 빌드 (워크스페이스 루트 ~/ant_proj)
cd ~/ant_proj
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_interfaces ant_detection
source install/setup.bash

# [통합] 3개 노드 동시 실행 (5번 로봇은 robot:=robot5)
ros2 launch ant_detection detection.launch.py robot:=robot4

# [개별] 각반 검출 + 추종 2개 노드만 실행
ros2 launch ant_detection marker.launch.py robot:=robot4

# [개별] ArUco 판독 노드만 실행
ros2 launch ant_detection aruco_tracker.launch.py robot:=robot4
```

> **안전 주의**: `gaiter_follower_node`는 `follow_and_verify` 호출을 받으면 즉시 `cmd_vel_nav`로 속도 명령을 발행하며 장애물 회피 기능이 없습니다. 실물 로봇 망에 붙이기 전에 반드시 격리된 로컬 통신망(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 별도 `ROS_DOMAIN_ID`)에서 먼저 검증하세요.

---

## 3. 입출력 인터페이스 (모두 `/robotN/` 아래)

| 방향 | 이름 | 형식 | 비고 |
| :--- | :--- | :--- | :--- |
| Action | `follow_and_verify` | `FollowAndVerify` | 시작 1회, 결과 1회 (`ARRIVED`, `WRONG_MARKER`, `NO_MARKER`, `MARKER_LOST`, `CANCELED`) |
| Sub | `oakd/rgb/image_raw/compressed`, `oakd/rgb/camera_info` | `CompressedImage`, `CameraInfo` | 호출받은 동안 |
| Sub | `odom` | `Odometry` | 회전 탐색 때만 |
| Pub | `cmd_vel_nav` | `TwistStamped` 20 Hz | 호출받은 동안. 종료 시 0 발행 |
| Pub | `band_candidates` | `BandCandidateArray` | 진단용 후보 목록 |
| Pub / Sub | `aruco/shots` | `ArucoShotArray` | `gaiter_follower_node` → `amr_aruco_tracker_node` (`RELIABLE`) |
| Pub / Sub | `aruco/result` | `ArucoResult` | `amr_aruco_tracker_node` → `gaiter_follower_node` (`RELIABLE`) |

---

## 4. 합의 사항 및 실물 확인 항목

- **설계 합의 사항 (원본 `ant_marker` 기준 유지)**:
  1. 0.5초 동안 각반 미검출 시 제자리 회전 탐색으로 전환
  2. 3초 안에 5장 미수집 시 재촬영, 재실패 시 탈락
  3. `odom` 끊김 시 보낸 회전 속도 × 시간으로 방향 추정
  4. 회전 중 영상/odom 끊김 시 정지 대기 후 복구되지 않으면 미검출 종료
  5. 처리 중 중복 호출 거절, 종료 시 속도 0 3회 발행, 고장/종료 시 `ABORTED`
  6. 시작 후 3초간 유효 영상 미수신 시 `ABORTED`
  7. 방향 계산은 `camera_info` k 대신 `fx_640`(935), `cx_640`(323) 사용 (robot5 기준)
  8. 각반 YOLO는 640 전체 1회 추론 후 발목/직전 박스 주변 검출만 필터링
  9. 놓침 재탐색은 마지막 방향 기준 +30° / -30°, ±30° 안만 같은 사람으로 인정
- **실물에서 확인할 것**:
  1. 흰 판을 붙인 각반이 한 박스로 잡히는지, ROI 20% 안에 마커가 다 들어오는지
  2. `follow_stop_px` (105.0 px) / `follow_slow_px` (75.0 px) — 약 1.2 m 정지 / 1.5 m 감속 기준으로 조정됨 (실물 주행으로 최종 확인)
  3. `fx_640` / `cx_640` (robot5 기준)이 robot4에도 맞는지 확인

---

## 5. 로컬 테스트 (실물 망 격리)

```bash
unset ROS_DISCOVERY_SERVER
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=99

source /opt/ros/jazzy/setup.bash
source ~/ant_proj/install/setup.bash

# 전체 pytest (rokey_venv 기준)
~/venvs/rokey_venv/bin/pytest \
  src/ant_detection/test/test_aruco_evaluator.py \
  src/ant_detection/test/test_follower.py \
  src/ant_detection/test/test_vision.py \
  src/ant_detection/test/test_two_nodes.py -v

# 가짜 세계 E2E 확인 (marker.launch.py + fake_world.py)
python3 src/ant_detection/tools/e2e_check.py
```
