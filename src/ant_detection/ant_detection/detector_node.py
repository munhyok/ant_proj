# 파일 역할: 플로우차트 3-1(발목 영역 추출 및 각반 후보 검출)을 전담하는 ROS 2 검출 노드.
"""3-1 각반 검출 노드 (gaiter_detector_node).

추종 노드(gaiter_follower_node)의 활성 요청(detector/request)을 받아 호출 중인 동안에만
카메라 영상과 보정값을 구독하고, 발목·각반 추론 결과를 band_candidates 토픽으로 발행한다.
단독 디버깅 시 always_active:=true 파라미터로 상시 검출 모드를 켤 수도 있다.
"""
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
import rclpy.signals
from ant_interfaces.msg import BandCandidate, BandCandidateArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Int32MultiArray

from .defaults import DETECTOR_DEFAULTS, DETECTOR_REQ_TOPIC, LATCHED, RELIABLE, SIZE, STREAM
from .detectors import AnkleFinder, GaiterDetector
from .geometry import bearing, center, clip_box, make_roi, to_square


class GaiterDetectorNode(Node):
    """카메라 수신 및 딥러닝/색 기반 각반 검출 전용 노드 (추종 제어 루프와 프로세스 분리)."""

    def __init__(self, *, ankle_finder=None, gaiter_detector=None):
        super().__init__('gaiter_detector_node')
        defaults = {**DETECTOR_DEFAULTS, 'always_active': False}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in defaults}

        self.gaiter = gaiter_detector if gaiter_detector is not None else GaiterDetector(self.p)
        self.ankles = ankle_finder if ankle_finder is not None else AnkleFinder(self.p)

        # 첫 호출 지연을 막기 위한 모델 워밍업
        blank = np.zeros((SIZE, SIZE, 3), np.uint8)
        self.gaiter.detect(blank)
        self.ankles.regions(blank)

        self.lock = threading.Lock()
        self.cond = threading.Condition()
        self.stopping = False
        self.latest = None
        self.k = None

        self.active = bool(self.p['always_active'])
        self.session = 1 if self.active else 0
        self.use_pose = True
        self.region = (0, 0, SIZE, SIZE)
        self.camera_subs = []

        self.band_pub = self.create_publisher(BandCandidateArray, 'band_candidates', RELIABLE)
        self.create_subscription(Int32MultiArray, DETECTOR_REQ_TOPIC, self.on_request, LATCHED)

        if self.active:
            self._set_camera_subs(True)

        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()
        self.get_logger().info(f'검출 노드 준비됨. 검출={self.gaiter.name}')

    # ------------------------------------------------ 추종 노드로부터의 제어 상태 동기화
    def _set_camera_subs(self, on: bool):
        if on and not self.camera_subs:
            self.camera_subs = [
                self.create_subscription(CompressedImage, 'oakd/rgb/image_raw/compressed', self.on_image, STREAM),
                self.create_subscription(CameraInfo, 'oakd/rgb/camera_info', self.on_info, STREAM),
            ]
        elif not on and self.camera_subs:
            for s in self.camera_subs:
                self.destroy_subscription(s)
            self.camera_subs = []

    def on_request(self, msg: Int32MultiArray):
        if len(msg.data) < 7:
            return
        active = bool(msg.data[0])
        session = int(msg.data[1])
        use_pose = bool(msg.data[2])
        region = clip_box(msg.data[3], msg.data[4], msg.data[3] + msg.data[5], msg.data[4] + msg.data[6])

        with self.lock:
            was_active = self.active
            was_pose = self.use_pose
            new_session = session != self.session
            self.active = active or bool(self.p['always_active'])
            self.session = session
            self.use_pose = use_pose
            self.region = region
            now_active = self.active
            now_pose = self.use_pose
            if not self.active or (new_session and not was_active):
                self.k = None

        if not self.active or new_session:
            with self.cond:
                self.latest = None

        self._set_camera_subs(self.active)

        if (was_active, was_pose) != (now_active, now_pose):
            if not was_active and now_active:
                if now_pose:
                    self.get_logger().info('YOLO Pose 시작 | 각반 YOLO 시작 (사람·발목 탐색)')
                else:
                    self.get_logger().info('각반 YOLO 시작 (Pose 미사용)')
            elif was_active and not now_active:
                self.get_logger().info('각반 YOLO 종료 (카메라 구독 해제 · 대기)')
            elif now_active and was_pose and not now_pose:
                self.get_logger().info('YOLO Pose 종료 -> 각반 YOLO 단독 추종/촬영')
            elif now_active and not was_pose and now_pose:
                self.get_logger().info('YOLO Pose 재시작 (다음 대상 탐색)')

    # ------------------------------------------------ 카메라 입력
    def on_info(self, m: CameraInfo):
        if m.k[0] > 0 and m.width > 0:
            with self.lock:
                self.k = (m.k[0], m.k[2], m.width)

    def on_image(self, m: CompressedImage):
        with self.cond:
            self.latest = m
            self.cond.notify()

    # ------------------------------------------------ 비동기 영상 추론 스레드
    def _work(self):
        while True:
            with self.cond:
                self.cond.wait_for(lambda: self.latest is not None or self.stopping)
                if self.stopping:
                    return
                msg, self.latest = self.latest, None
            try:
                self._process(msg)
            except Exception as e:
                with self.lock:
                    if not self.stopping:
                        self.get_logger().error(f'영상 처리 오류: {type(e).__name__}: {e}', throttle_duration_sec=2.0)

    def _process(self, msg: CompressedImage):
        t0 = time.perf_counter()
        with self.lock:
            if self.stopping or not self.active:
                return
            if self.k is None:
                self.get_logger().warn('camera_info 를 기다리는 중입니다', throttle_duration_sec=2.0)
                return
            session, use_pose, region = self.session, self.use_pose, self.region

        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise ValueError('영상을 풀 수 없음')
        sq_img, _ = to_square(img)
        regions = self.ankles.regions(sq_img) if use_pose else [region]
        dets = self.gaiter.detect_regions(sq_img, regions)
        fx, cx = self.p['fx_640'], self.p['cx_640']
        ms = (time.perf_counter() - t0) * 1e3

        with self.lock:
            if self.stopping or not self.active or session != self.session:
                return
            self.band_pub.publish(self._make_bands(msg, dets, fx, cx, ms))

    def _make_bands(self, msg: CompressedImage, dets, fx: float, cx: float, ms: float) -> BandCandidateArray:
        dets = dets[:255]
        out = BandCandidateArray(
            header=msg.header,
            image_width=SIZE,
            image_height=SIZE,
            method=self.gaiter.name,
            count=len(dets),
            proc_time_ms=ms,
        )
        for i, d in enumerate(dets):
            out.candidates.append(
                BandCandidate(
                    index=i,
                    bbox=list(d.box),
                    roi=list(make_roi(d.box, self.p['roi_margin_ratio'])),
                    confidence=d.score,
                    bearing_rad=bearing(center(d.box)[0], fx, cx),
                )
            )
        return out

    def shutdown(self):
        self._set_camera_subs(False)
        with self.lock, self.cond:
            self.stopping = True
            self.active = False
            self.cond.notify_all()
        self.worker.join(3.0)


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    node = None
    try:
        node = GaiterDetectorNode()
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        while not stop.is_set():
            ex.spin_once(timeout_sec=0.1)
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
