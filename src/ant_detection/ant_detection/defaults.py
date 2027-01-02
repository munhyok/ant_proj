# 파일 역할: 검출 노드(3-1)와 추종·촬영 노드(3-2)가 공유하는 화면 규격, 통신 QoS, 기본 파라미터 정의.
"""ant_detection 패키지 공통 상수, QoS 프로파일 및 기본 파라미터."""
import math

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

SIZE = 640       # 모든 검출 좌표의 기준 화면 크기(가로·세로 픽셀). 모델도 640 화면으로 학습했다.
RATE_HZ = 20.0   # 이동 판단과 속도 명령을 1초에 20번(0.05초마다) 낸다.

# 내부 노드 간 제어 토픽 이름 (추종 노드 -> 검출 노드: 활성 여부·세션·Pose 사용·탐색 영역 전달)
DETECTOR_REQ_TOPIC = 'detector/request'

# 카메라·위치 정보용 통신 방식: 가장 최근 1개만 받고, 빠진 것은 다시 보내 달라고 하지 않는다.
STREAM = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
# 속도 명령·판독 요청·판독 결과·검출 후보용 통신 방식: 하나라도 빠지면 안 되므로 도착할 때까지 다시 보낸다.
RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
# 추종 노드 -> 검출 노드 상태 동기화용: 늦게 켜진 구독자도 마지막 요청 상태를 즉시 받는다.
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 3-2 추종·정지·촬영 판단 기본 파라미터 (실제 구동 시 config/params.yaml 이 덮어쓴다)
FOLLOW_DEFAULTS = dict(
    # 라이다(scan) 실거리 기반 우선순위·감속·정지·근접 촬영 기준
    follow_slow_m=1.3,          # 추종 대상까지 라이다 평균 거리가 1.3 m 이하이면 느린 속도로 감속
    follow_stop_m=1.15,         # 라이다 평균 거리가 1.15 m 이하(실제 정지 구간 1.0~1.2 m)에 도달하면 정지
    approach_eps_m=0.03,        # 평균 거리가 이전 최소 거리보다 3 cm 이상 가까워져야 접근 진전으로 인정
    match_dist_gate_m=0.55,     # 라이다 유효 시 직전 대상과 거리 차이가 0.55 m 이내여야 같은 사람으로 매칭(뒷사람 박스 튐 차단)
    capture_max_m=1.5,          # 정지 후 촬영 시 1.5 m 이내 근접 각반만 크롭(원거리 배경 작업자 아루코 조기 종료 차단)
    capture_min_height_ratio=0.65,  # 촬영 시 멈춘 앞사람 박스 높이의 0.65배 미만인 작은 원거리 배경 박스 제외(폴백 겸용)
    box_dist_k=102.0,           # 박스 높이로 어림한 거리 = box_dist_k / 높이(px) + box_dist_c (robot4 거리별 rosbag 라벨로 맞춤)
    box_dist_c=0.16,
    # 360° 둘러보기 -> 거리순 방문 (odom 바닥 좌표 기준). odom 이 없으면 예전 방향 기준 방식으로 동작한다
    survey_enabled=True,        # False 면 처음부터 예전 방향 기준 방식(보이는 가장 가까운 각반 바로 추종)
    survey_step_rad=0.52,       # 둘러보기 때 한 번에 도는 각도 (약 30°, 카메라 화각 약 38°보다 작게 겹치도록)
    survey_settle_s=0.2,        # 멈춘 뒤 흔들림이 가라앉을 때까지 이 시간 이후 영상만 기록한다 (초)
    survey_look_frames=2,       # 멈춘 방향마다 기록할 영상 장수
    survey_look_max_s=1.5,      # 영상이 안 와도 한 방향에서 기다리는 최대 시간 (초)
    survey_max_m=5.0,           # 이보다 먼 각반은 방문 목록에 넣지 않는다 (m)
    survey_min_hits=2,          # 관측이 이 수보다 적은 묶음은 오검출로 보고 버린다
    survey_max=2,               # 한 호출에서 둘러보기 최대 횟수 (처음 1번 + 다음 사람을 못 찾았을 때 1번)
    person_group_m=0.4,         # 이 거리 안의 관측점(두 발)은 한 사람으로 묶는다 (m)
    reject_radius_m=0.5,        # 탈락한 사람 바닥 좌표 반경 0.5 m 안의 각반은 다시 고르지 않는다
    seek_rad=0.52,              # 다음 사람 방향으로 돈 뒤 양쪽 ±30° 안에서 찾는다
    seek_tol_rad=0.05,          # 목표 방향을 맞췄다고 보는 오차 (rad, 약 3°)
    seek_hold_s=0.6,            # 각 목표 방향에서 멈춰 보는 시간 (초)
    seek_dist_gate_m=0.8,       # 저장한 거리와 이만큼 넘게 다르면 다른 사람으로 본다 (m)
    seek_max_s=20.0,            # 한 사람 방향 찾기의 최대 시간 (초)
    call_max_s=260.0,           # 한 호출 전체 상한. 넘으면 WRONG_MARKER 또는 NO_MARKER 로 끝낸다 (임무 쪽 270초보다 먼저)
    memory_s=600.0,             # 같은 mission_id + marker_id 재호출 때 탈락 정보를 이어 쓰는 시간 (초, ARRIVED 면 지움)
    odom_jump_m=0.5,            # odom 위치가 한 번에 이만큼 넘게 튀면 저장한 바닥 좌표를 버린다 (m)
    # 플로우차트에 적힌 값 (라이다 미수신 시 픽셀 높이 폴백 포함)
    follow_stop_px=48.0,        # [라이다 미수신 폴백] 각반 높이(최근 3장 평균)가 이 이상이면 정지
    follow_slow_px=40.0,        # [라이다 미수신 폴백] 이 이상이면 천천히 가며 3초 정체 시 정지
    follow_max_vel=0.15,        # 평소 전진 속도이자 전진 상한 (m/s). 후진은 하지 않는다
    follow_slow_vel=0.05,       # 가까워졌을 때의 느린 전진 속도 (m/s)
    follow_settle_s=0.5,        # 멈춘 뒤 카메라 흔들림이 가라앉을 때까지 기다렸다가 촬영한다 (초)
    follow_max_people=3,        # 한 번의 요청에서 확인해 볼 최대 사람 수. 3명 모두 아니면 끝낸다
    follow_no_progress_s=30.0,  # 30초 동안 더 가까워지지 않으면 이 사람은 포기하고 다음 사람을 찾는다
    follow_person_s=60.0,       # 한 사람을 따라가는 최대 시간 (초)
    stall_s=3.0,                # 느린 구간에서 더 커지지 않을 때 멈추기까지 기다리는 시간 (초)
    avg_frames=3,               # 정지 판단에 쓰는 최근 각반 높이 개수
    max_ang_vel=0.6,            # 회전 속도 상한 (rad/s, 약 34°/초)
    unseen_s=0.5,               # 0.5초 넘게 각반·영상·방향 정보가 안 오면 끊겼다고 본다
    lost_wait_s=3.0,            # 따라가던 각반을 놓치면 멈춘 채 3초 기다린 뒤 돌아서 찾는다
    lost_search_rad=0.52,       # 놓친 뒤 다시 찾을 때 한쪽으로 도는 각도 (약 30°)
    lost_max_fail=2,            # 다시 찾기를 2번(왼쪽·오른쪽) 실패하면 놓쳤다고 보고한다
    scan_rad=2 * math.pi,       # 둘러보기(odom 없을 때는 아무도 안 보일 때의 탐색)에서 도는 각도 (한 바퀴)
    reject_half_rad=0.26,       # [odom 없을 때] 이미 아니라고 판단한 사람의 방향 양쪽 약 15° 안은 다시 고르지 않는다
    reject_dist_gap_m=0.6,      # [odom 없을 때] 단, 방금 탈락시킨 사람과 라이다 거리가 0.6 m 넘게 차이 나면 같은 방향이라도 고를 수 있다
    shot_count=5,               # 한 번에 찍어 판독 쪽에 보내는 사진 장수
    shot_interval_s=0.2,        # 사진 사이 간격 (초)
    result_wait_s=2.0,          # 사진을 보낸 뒤 판독 답을 기다리는 시간 (초)
    roi_margin_ratio=0.2,       # 판독용으로 자를 때 각반 상자보다 사방 20% 넓게 자른다
    # 플로우차트에 숫자가 없어 정한 값
    lost_match_rad=0.52,        # 놓친 뒤 다시 찾을 때, 마지막으로 보인 방향 ±30° 안의 각반만 같은 사람으로 본다
    turn_gain=1.5,              # 좌우로 벗어난 각도에 곱해 회전 속도를 만든다
    scan_ang_vel=0.5,           # 제자리에서 둘러볼 때의 회전 속도 (rad/s)
    grow_eps_px=2.0,            # 평균 높이가 이전 최고보다 2 px 이상 커져야 더 가까워졌다고 본다
    near_ratio=3.0,             # 따라가는 중에는 직전 각반 주변(높이의 3배 여유)에서만 찾는다
    match_gate=1.5,             # 같은 각반으로 볼 중심 이동 거리 한도 (직전 높이의 1.5배)
    match_gate_min_px=40.0,     # 각반이 작게 보여도 최소 40 px 이동까지는 같은 각반으로 허용한다
    match_size_ratio=0.6,       # 높이가 직전의 60%~1/0.6배 범위여야 같은 각반으로 본다
    first_frame_wait_s=3.0,     # 시작 후 3초 동안 영상이 한 장도 안 오면 카메라 고장으로 보고 중단한다
    scan_max_s=30.0,            # 한 바퀴 둘러보기의 최대 시간 (초)
    odom_wait_s=2.0,            # 도는 중 방향 정보가 끊기면 멈춰서 기다리는 최대 시간 (초)
    capture_max_s=3.0,          # 3초 안에 사진 5장을 다 못 찍으면 다시 찍는다
    # 각반은 보이는데 두 번 찍어도 마커가 없을 때(NOT_FOUND) 사람 주위를 돌아 다른 면에서 다시 찍는다
    orbit_enabled=True,         # False 면 예전처럼 바로 탈락
    orbit_stages_rad=[math.pi / 2, math.pi],  # 먼저 90° 돌아 찍고, 없으면 180° 까지 돌아 찍는다
    orbit_vel=0.12,             # 사람 주위를 도는 전진 속도 (m/s)
    orbit_min_r_m=0.9,          # 도는 반지름 하한 (m). 정지했을 때 라이다 거리를 이 범위로 자른다
    orbit_max_r_m=1.4,          # 도는 반지름 상한 (m)
    orbit_radial_gain=1.5,      # 반지름이 벗어난 만큼(m) 안·밖으로 방향을 트는 비율 (rad/m, 최대 ±0.6 rad)
    orbit_turn_first_rad=0.35,  # 가야 할 방향과 이보다 많이 어긋나면 전진하지 않고 제자리에서 먼저 돈다 (rad)
    orbit_path_clear_m=0.35,    # 돌 경로(원호)에서 라이다 점까지 이보다 가까우면 그쪽으로는 돌지 않는다 (m)
    orbit_person_m=0.45,        # 경로 검사에서 빼는 사람 다리 주변 반경 (m)
    orbit_clear_m=0.35,         # 도는 중 정면 ±orbit_front_rad 안에 이보다 가까운 점이 생기면 즉시 멈추고 탈락 (m, 로봇 중심 기준)
    orbit_front_rad=0.52,       # 도는 중 장애물을 보는 정면 폭 (±30°)
    orbit_plan_wait_s=1.5,      # 돌 방향을 정할 라이다를 기다리는 최대 시간 (초). 없으면 돌지 않는다
    orbit_max_s=45.0,           # 한 단계(90°) 도는 최대 시간 (초)
)

# 3-1 검출 노드 및 카메라·인코딩 기본 파라미터 (실제 구동 시 config/params.yaml 이 덮어쓴다)
DETECTOR_DEFAULTS = dict(
    method='hsv',
    hsv_lower=[30, 80, 80],
    hsv_upper=[50, 255, 255],
    lab_lower=[0, 0, 150],
    lab_upper=[255, 115, 255],
    morph_kernel=3,
    yolo_weights='',
    yolo_conf=0.25,
    yolo_iou=0.5,
    min_area=120,
    max_area=60000,
    aspect_min=0.15,
    aspect_max=4.5,
    pose_weights='',
    pose_conf=0.4,
    pose_kpt_conf=0.4,
    roi_margin_ratio=0.2,
    fx_640=935.0,
    cx_640=323.0,
)

CAPTURE_DEFAULTS = dict(
    jpeg_quality=95,
    fx_640=935.0,
    cx_640=323.0,
    # 터틀봇4 2D 라이다 토픽('scan' -> 네임스페이스 적용 시 /robot4/scan)을 한시 구독한다.
    scan_topic='scan',
    scan_yaw_offset_rad=1.5708,  # tf_static 미수신 시 폴백용 라이다 장착 회전각 (터틀봇4 기본 rplidar_link = +90° = 1.5708 rad)
    scan_camera_x_m=-0.06,       # base_link 기준 OAK-D 카메라 전후 위치(m, 방위각 시차 보정용)
    scan_margin_rad=0.0175,      # 각반 박스 좌우 폭 밖으로 더 보는 레이저 각도 (rad, 약 1°)
    lidar_box_ratio_min=0.6,     # 라이다 거리가 박스 높이 어림 거리의 0.6배~1.6배를 벗어나면 엉뚱한 물체로 보고 버린다
    lidar_box_ratio_max=1.6,
    scan_min_m=0.20,             # 로봇 본체 반경 밖 유효 최소 거리 (m)
    scan_max_m=6.0,              # 유효 최대 거리 (m)
    scan_cluster_m=0.20,         # 배경 벽면 레이저를 분리하기 위한 발목 앞면 클러스터 폭 (m)
)
