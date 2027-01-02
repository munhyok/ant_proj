# ==============================================================================
# ArucoResult.msg
# ------------------------------------------------------------------------------
# 역할:
#   amr_aruco_tracker_node가 ArucoShotArray(5장 × ROI)를 판독한 결과를
#   band_detector(김용수)로 1회 돌려주는 응답 메시지입니다.
#
# 통신 규격:
#   - 토픽명: /robot{4,5}/aruco/result
#   - QoS  : RELIABLE, KEEP_LAST(1)
#   - 송신 : amr_aruco_tracker_node (장태원)
#   - 수신 : band_detector (김용수) — 2초 타임아웃 적용
#
# 판정 우선순위 (중요):
#   1순위: TARGET_FOUND (1) — target_marker_id가 어느 ROI에서든 1번이라도 검출
#   2순위: OTHER_ID     (2) — 추종 대상(is_target_person=true)에서 타/탈락 ID 검출
#   3순위: NOT_FOUND    (3) — 위 두 조건 모두 해당 없음 (빈 배열 포함)
# ==============================================================================

# ------------------------------------------------------------------------------
# status 필드에 들어가는 상수 정의
# 코드에서는 숫자(1, 2, 3) 대신 ArucoResult.TARGET_FOUND 처럼 상수로 사용하세요.
# ------------------------------------------------------------------------------
uint8 TARGET_FOUND = 1  # 목표 작업자 ID 확인 성공 (Early Exit로 즉시 종료)
uint8 OTHER_ID = 2      # 추종 대상 각반에서 타인/탈락 ID 검출
uint8 NOT_FOUND = 3     # 모든 shot × ROI에서 목표 ID 및 추종 대상 타 ID 미검출

# 응답 메시지 발행 시각 및 프레임 정보
std_msgs/Header header

# 요청(ArucoShotArray)에서 받은 mission_id(string)를 그대로 복사(에코)한 값
# 수신 측(김용수님)에서 보낸 요청에 대한 응답이 맞는지 검증할 때 사용합니다.
string mission_id

# 요청(ArucoShotArray)에서 받은 shot_set(1 또는 2)을 그대로 복사(에코)한 값
uint8 shot_set

# 최종 판정 상태 코드 (TARGET_FOUND=1 / OTHER_ID=2 / NOT_FOUND=3)
uint8 status

# 추종 대상 ROI(is_target_person=true)에서 읽힌 유효 ArUco 마커 ID 목록
# (단, 옆 사람 ROI에서 target_marker_id가 읽혀 Early Exit 성공하면 해당 target_marker_id 포함)
# 옆 사람(is_target_person=false) ROI의 타 ID는 오탈락 방지를 위해 제외하고 노드 로그에만 남깁니다.
# 중복을 제거하고 오름차순으로 정렬해 반환합니다. (예: [7, 7, 7] -> [7])
# 해당하는 마커가 없으면 빈 배열([])입니다.
int32[] read_ids

# 목표 ID 일치 횟수
#   - TARGET_FOUND(1)일 때: 1 (1번 찾으면 즉시 중단하므로 최대 1)
#   - OTHER_ID(2) / NOT_FOUND(3)일 때: 0
uint8 matched_count
