# ==============================================================================
# ArucoShotArray.msg
# ------------------------------------------------------------------------------
# 역할:
#   로봇이 정지한 뒤 0.2초 간격으로 촬영한 5장의 사진 × 각 사진의 모든 각반 ROI를
#   "한 번에 묶어" ArUco 판독 노드로 보내는 요청 메시지입니다.
#
# 통신 규격:
#   - 토픽명: /robot{4,5}/aruco/shots
#   - QoS  : RELIABLE, KEEP_LAST(1)
#   - 송신 : band_detector (김용수)
#   - 수신 : amr_aruco_tracker_node (장태원)
# ==============================================================================

# 메시지 발행 시각 및 프레임 정보
std_msgs/Header header

# 현재 수행 중인 임무(미션) 고유 번호 (김태호님 follow_and_verify 기준 string)
# ArUco 노드는 응답(ArucoResult)에 이 값을 그대로 복사(에코)해 돌려줍니다.
string mission_id

# 촬영 회차 구분
#   - 1: 첫 번째 촬영 세트 (5장)
#   - 2: NOT_FOUND(3) 이후 1회 재촬영 세트 (5장)
# ArUco 노드는 응답(ArucoResult)에 이 값을 그대로 복사(에코)해 돌려줍니다.
uint8 shot_set

# 이번에 찾아야 할 호출자(작업자)의 ArUco 마커 ID
# ※ 이 값을 메시지로 직접 받기 때문에 ArUco 노드는 DB에서 worker 테이블을
#    따로 조회하지 않습니다.
int32 target_marker_id

# 이전 검사에서 이미 "다른 사람"으로 판명되어 탈락 처리된 마커 ID 목록
# 추종 중인 작업자(is_target_person=true) ROI에서 이 목록의 ID가 읽히면
# OTHER_ID(2)로 판정합니다.
int32[] rejected_marker_ids

# 정지 후 0.2초 간격으로 촬영된 프레임 배열 (보통 5장)
# ※ 빈 배열(shots=[])이 들어와도 에러를 내지 않고 NOT_FOUND(3)를 응답합니다.
ArucoShot[] shots
