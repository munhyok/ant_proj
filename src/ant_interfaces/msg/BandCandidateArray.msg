# 파일 역할: 영상 한 장의 각반 검출 결과와 처리 시간을 모아 내보내는 진단용 형식.
# 영상 한 장에서 검출된 각반 후보를 확인하기 위한 출력이다. ArUco 판독에 쓰는 사진 묶음은 별도로 전송한다.
std_msgs/Header header # 원본 RGB 프레임의 header
uint16 image_width     # 640
uint16 image_height    # 640
string method          # hsv, lab, yolo
uint8 count  # 이 메시지에 담긴 후보 수. 후보가 0개면 빈 목록이다.
BandCandidate[] candidates
# 영상 작업을 시작해 각반 후보를 얻기까지 걸린 시간이다. 촬영부터 후보 메시지 발행까지의 전체 지연은 따로 측정해야 한다.
float32 proc_time_ms
