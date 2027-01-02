# `ant_interfaces`

**ANT_PROJECT** 공용 ROS 2 인터페이스 패키지입니다 (`ament_cmake` / ROS 2 Jazzy).  
`mission_node`(임무) ↔ `ant_detection`(김용수: `gaiter_detector_node` / `gaiter_follower_node`, 장태원: `amr_aruco_tracker_node`) 간 통신 인터페이스를 정의합니다.

---

## 1. 패키지 구조

```text
ant_interfaces/
├── CMakeLists.txt
├── package.xml
├── README.md
├── action/
│   └── FollowAndVerify.action   # 임무 -> 추종·검증 액션 (follow_and_verify)
└── msg/
    ├── BandCandidate.msg        # 개별 각반 후보 (640x640 정규화 좌표, 방향)
    ├── BandCandidateArray.msg   # 진단용 각반 후보 목록 (band_candidates)
    ├── ArucoRoi.msg             # 개별 각반 ROI (JPEG q95, is_target_person)
    ├── ArucoShot.msg            # 1프레임 내 각반 ROI 목록
    ├── ArucoShotArray.msg       # IN:  /robot{4,5}/aruco/shots
    └── ArucoResult.msg          # OUT: /robot{4,5}/aruco/result
```

---

## 2. 인터페이스 요약 · QoS 규격

| 인터페이스 | 용도 / 토픽·액션 | 핵심 필드 | QoS |
| :--- | :--- | :--- | :--- |
| `FollowAndVerify.action` | **Action** `/robot{4,5}/follow_and_verify` | Goal: `mission_id (string)`, `marker_id (int32)` / Result: `success (bool)`, `reason (string)` | ROS 2 Action 기본 |
| `BandCandidateArray.msg` | **Topic** `/robot{4,5}/band_candidates` | `header`, `image_width`, `image_height`, `method`, `count`, `candidates (BandCandidate[])`, `proc_time_ms` | `SENSOR_DATA` |
| `BandCandidate.msg` | `candidates[]` 요소 | `index (uint8)`, `bbox (int32[4])`, `roi (int32[4])`, `confidence (float32)`, `bearing_rad (float32)` | - |
| `ArucoShotArray.msg` | **IN** `/robot{4,5}/aruco/shots` | `header`, `mission_id (string)`, `shot_set (uint8)`, `target_marker_id (int32)`, `rejected_marker_ids (int32[])`, `shots (ArucoShot[])` | `RELIABLE · KEEP_LAST(1)` / `depth=10` |
| `ArucoShot.msg` | `shots[]` 요소 | `stamp (Time)`, `rois (ArucoRoi[])` | - |
| `ArucoRoi.msg` | `rois[]` 요소 | `candidate_index (uint8)`, `roi (int32[4])`, `image (CompressedImage, JPEG q95)`, `is_target_person (bool)` | - |
| `ArucoResult.msg` | **OUT** `/robot{4,5}/aruco/result` | `header`, `mission_id (string 에코)`, `shot_set (uint8 에코)`, `status (TARGET_FOUND=1 / OTHER_ID=2 / NOT_FOUND=3)`, `read_ids (int32[] — 추종 대상만)`, `matched_count (uint8)` | `RELIABLE · KEEP_LAST(1)` / `depth=10` |

---

## 3. 빌드 및 확인 명령

```bash
# 빌드 (워크스페이스 루트 ~/ant_proj)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select ant_interfaces
source install/setup.bash

# 인터페이스 구조 확인
ros2 interface show ant_interfaces/action/FollowAndVerify
ros2 interface show ant_interfaces/msg/BandCandidate
ros2 interface show ant_interfaces/msg/BandCandidateArray
ros2 interface show ant_interfaces/msg/ArucoRoi
ros2 interface show ant_interfaces/msg/ArucoShot
ros2 interface show ant_interfaces/msg/ArucoShotArray
ros2 interface show ant_interfaces/msg/ArucoResult
```
