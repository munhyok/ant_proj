"""
amr_aruco_tracker_node.py
================================================================================
역할:
    장태원 담당 ArUco ID 판독 ROS 2 노드입니다.
    김용수님(band_detector)이 로봇 정지 후 보내주는 /robot{4,5}/aruco/shots
    (5장 × 각반 ROI 묶음) 메시지를 수신해 ArUco 마커 ID를 판독하고,
    /robot{4,5}/aruco/result 로 최종 판정 결과를 1회 응답합니다.

통신 규격 (팀 확정):
    - IN : /robot{4,5}/aruco/shots   (ant_interfaces/msg/ArucoShotArray)
    - OUT: /robot{4,5}/aruco/result  (ant_interfaces/msg/ArucoResult)
    - QoS: RELIABLE, KEEP_LAST(1)
    - 이미지 인코딩: JPEG 품질 95 (원본 픽셀 Crop, 추가 Crop 없음)

실행 예시:
    # 방법 1 (권장 — launch 파일로 네임스페이스·파라미터 일괄 지정)
    ros2 launch ant_detection aruco_tracker.launch.py robot:=robot4
    ros2 launch ant_detection aruco_tracker.launch.py robot:=robot5

    # 방법 2 (ROS 2 표준 네임스페이스 리매핑 지정)
    ros2 run ant_detection amr_aruco_tracker_node --ros-args -r __ns:=/robot5

    # 방법 3 (파라미터로 직접 지정, 기본값: robot4)
    ros2 run ant_detection amr_aruco_tracker_node --ros-args -p robot_ns:=robot5
================================================================================
"""

import signal
import threading
import time

import rclpy
import rclpy.signals
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from ant_interfaces.msg import ArucoResult, ArucoShotArray

from ant_detection.aruco_evaluator import ArucoRoiEvaluator

# 사람이 읽기 쉬운 상태 이름 매핑 (로그 출력용)
STATUS_NAME_MAP = {
    ArucoResult.TARGET_FOUND: "TARGET_FOUND",
    ArucoResult.OTHER_ID: "OTHER_ID",
    ArucoResult.NOT_FOUND: "NOT_FOUND",
}


class AmrArucoTrackerNode(Node):
    """
    aruco/shots 구독 -> ArucoRoiEvaluator로 판독 -> aruco/result 1회 발행
    ※ DB(mission, event) 기록은 중복/충돌 방지를 위해 김태호님 임무 노드에서 단일 처리합니다.
    """

    def __init__(self) -> None:
        super().__init__("amr_aruco_tracker_node")

        # ------------------------------------------------------------------
        # 1. 로봇 네임스페이스 결정
        #    - 우선순위 1: ROS 2 표준 네임스페이스 (self.get_namespace())
        #                  예) --ros-args -r __ns:=/robot5 또는 launch의 namespace='robot5'
        #    - 우선순위 2: robot_ns 파라미터 (네임스페이스가 '/'일 때 사용, 기본값: robot4)
        # ------------------------------------------------------------------
        self.declare_parameter("robot_ns", "robot4")
        ros_ns = self.get_namespace().strip("/")
        if ros_ns:
            robot_ns = ros_ns
        else:
            robot_ns = str(self.get_parameter("robot_ns").value).strip("/")

        # 토픽명 조합: /robot4/aruco/shots, /robot4/aruco/result
        self.shots_topic = f"/{robot_ns}/aruco/shots"
        self.result_topic = f"/{robot_ns}/aruco/result"

        # ------------------------------------------------------------------
        # 2. QoS 설정 (팀 확정 규격: RELIABLE + KEEP_LAST(1))
        #    - RELIABLE    : 요청/응답이 유실되지 않도록 신뢰성 전송 보장
        #    - KEEP_LAST(1): 오래된 요청을 쌓아두지 않고 가장 최신 1개만 유지
        # ------------------------------------------------------------------
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ------------------------------------------------------------------
        # 3. 순수 ArUco 판독기 초기화 (DICT_4X4_50 검출기 1회 생성 후 재사용)
        # ------------------------------------------------------------------
        self.evaluator = ArucoRoiEvaluator()

        # ------------------------------------------------------------------
        # 4. Publisher / Subscriber 생성
        # ------------------------------------------------------------------
        self.result_pub = self.create_publisher(
            ArucoResult,
            self.result_topic,
            qos_profile,
        )
        self.shots_sub = self.create_subscription(
            ArucoShotArray,
            self.shots_topic,
            self.on_shots_received,
            qos_profile,
        )

        self.get_logger().info(
            f"[준비 완료] 구독: {self.shots_topic} | 발행: {self.result_topic} | "
            f"QoS: RELIABLE · KEEP_LAST(1) | 사전: DICT_4X4_50 | "
            f"min_marker_px={self.evaluator.min_marker_px}"
        )

    def on_shots_received(self, msg: ArucoShotArray) -> None:
        """
        /robot{4,5}/aruco/shots 메시지가 도착할 때마다 실행되는 콜백 함수입니다.

        입력:
            msg: ArucoShotArray (mission_id, shot_set, target_marker_id, rejected_marker_ids, shots[])
        처리:
            ArucoRoiEvaluator.evaluate_shots()로 전체 shot × ROI를 판독합니다.
            옆 사람(is_target_person=False) ROI의 타 ID는 응답에서 제외하고 로그(bystander_ids)에만 남깁니다.
        출력:
            mission_id·shot_set을 에코한 ArucoResult를 /robot{4,5}/aruco/result로 1회 발행합니다.
        """
        t_start = time.perf_counter()

        # 디버깅용 입력 요약 계산
        total_shots = len(msg.shots)
        total_rois = sum(len(s.rois) for s in msg.shots)

        self.get_logger().info(
            f"[요청 수신] mission_id={msg.mission_id}, shot_set={msg.shot_set}, "
            f"target={msg.target_marker_id}, rejected={list(msg.rejected_marker_ids)}, "
            f"shots={total_shots}, total_rois={total_rois}"
        )

        # ------------------------------------------------------------------
        # 핵심 판독 실행 (내부 상태 초기화는 evaluate_shots 안에서 매번 수행)
        # ------------------------------------------------------------------
        eval_res = self.evaluator.evaluate_shots(
            shots=msg.shots,
            target_marker_id=msg.target_marker_id,
            rejected_marker_ids=msg.rejected_marker_ids,
            warn_fn=self.get_logger().warning,
        )

        # ------------------------------------------------------------------
        # 응답 메시지(ArucoResult) 생성
        # 중요: mission_id와 shot_set은 요청에서 받은 값을 그대로 복사(에코)합니다.
        # ------------------------------------------------------------------
        result_msg = ArucoResult()
        result_msg.header.stamp = self.get_clock().now().to_msg()
        result_msg.header.frame_id = msg.header.frame_id
        result_msg.mission_id = str(msg.mission_id)
        result_msg.shot_set = int(msg.shot_set)
        result_msg.status = int(eval_res.status)
        result_msg.read_ids = [int(mid) for mid in eval_res.read_ids]
        result_msg.matched_count = int(eval_res.matched_count)

        # 1회 응답 발행
        self.result_pub.publish(result_msg)

        elapsed_ms = (time.perf_counter() - t_start) * 1000.0
        status_name = STATUS_NAME_MAP.get(result_msg.status, "UNKNOWN")

        self.get_logger().info(
            f"[응답 발행] mission_id={result_msg.mission_id}, shot_set={result_msg.shot_set}, "
            f"status={result_msg.status}({status_name}), read_ids={list(result_msg.read_ids)}, "
            f"bystander_ids={eval_res.bystander_ids}, "
            f"matched_count={result_msg.matched_count}, "
            f"검사ROI={eval_res.inspected_rois}/{total_rois}, 처리시간={elapsed_ms:.1f}ms"
        )


def main(args=None) -> None:
    """ROS 2 노드 진입점"""
    rclpy.init(args=args, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    node = None
    try:
        node = AmrArucoTrackerNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
