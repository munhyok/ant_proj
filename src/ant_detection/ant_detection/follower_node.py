# 파일 역할: 플로우차트 3-2(추종 제어, 정지 판단, 원본 ROI 5장 촬영, ArUco 판독 연동)를 전담하는 ROS 2 액션 노드.
"""3-2 추종·정지·ArUco 촬영 노드 (gaiter_follower_node).

follow_and_verify 액션 서버를 제공하고, 검출 노드(gaiter_detector_node)가 발행하는
band_candidates 토픽을 받아 20 Hz 속도 명령(cmd_vel_nav)과 정지 후 5장 원본 크롭(aruco/shots)을 발행한다.
무거운 YOLO 추론 프로세스와 분리되어 20 Hz 제어·정지 안전 루프가 독립적으로 동작한다.
"""
from collections import deque
import math
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
import rclpy.signals
from ant_interfaces.action import FollowAndVerify
from ant_interfaces.msg import ArucoResult, ArucoRoi, ArucoShot, ArucoShotArray, BandCandidateArray
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, LaserScan
from std_msgs.msg import Int32MultiArray
from tf2_msgs.msg import TFMessage

from .defaults import CAPTURE_DEFAULTS, DETECTOR_REQ_TOPIC, FOLLOW_DEFAULTS, LATCHED, RATE_HZ, RELIABLE, SIZE, STREAM
from .follower import ARRIVED, CANCELED, Follower
from .geometry import Det, box_dist, crop_original, match_box_lidar_dist, project_scan_to_base, square_meta, tf_matrix

RAW_BUF_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


class GaiterFollowerNode(Node):
    """액션 처리, 20 Hz 속도 제어 및 정지 시 5장 원본 크롭 촬영을 담당하는 추종 노드."""

    def __init__(self):
        super().__init__('gaiter_follower_node')
        both = {**FOLLOW_DEFAULTS, **CAPTURE_DEFAULTS}
        for k, v in both.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in both}
        self.f = Follower({k: self.p[k] for k in FOLLOW_DEFAULTS})

        self.lock = threading.Lock()
        self.stopping = False
        self.session = 0
        self.goal = None
        self.mission_id = ''
        # 판독 노드에 보내는 mission_id 뒤에 호출 순번을 붙여, 같은 mission_id 재호출 때 앞 호출의 늦은 판독 답을 거른다.
        self.shot_mission_id = ''
        self.shots = []
        self.n_log = 0
        self.odom = None
        self.odom_sub = None
        self.scan_sub = None
        self.scan_pts = None
        self._static_tf = {}
        self._scan_tf_cache = {}
        self._warned_scan_tf = set()
        self.raw_sub = None
        self.raw_frames = deque(maxlen=25)
        self._last_req = None

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_nav', RELIABLE)
        self.shot_pub = self.create_publisher(ArucoShotArray, 'aruco/shots', RELIABLE)
        self.req_pub = self.create_publisher(Int32MultiArray, DETECTOR_REQ_TOPIC, LATCHED)

        self.create_subscription(BandCandidateArray, 'band_candidates', self.on_bands, RELIABLE)
        self.create_subscription(ArucoResult, 'aruco/result', self.on_result, RELIABLE)
        self.create_subscription(TFMessage, 'tf_static', self.on_tf_static, LATCHED)
        if self.get_namespace().strip('/'):
            self.create_subscription(TFMessage, '/tf_static', self.on_tf_static, LATCHED)

        self.timer = self.create_timer(1.0 / RATE_HZ, self.on_timer, autostart=False)
        self.server = ActionServer(
            self,
            FollowAndVerify,
            'follow_and_verify',
            goal_callback=self.on_goal,
            handle_accepted_callback=self.on_accepted,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self._sync_detector(force=True)
        self.get_logger().info('추종·촬영 노드 준비됨.')

    # ------------------------------------------------ 검출 노드에 현재 탐색 모드·영역 동기화
    def _sync_detector(self, force: bool = False):
        with self.lock:
            active = int(bool(self.goal is not None and self.f.active and not self.stopping))
            pose = int(self.f.wants_pose) if active else 0
            rx, ry, rw, rh = self.f.region if active else (0, 0, SIZE, SIZE)
            payload = (active, int(self.session), pose, int(rx), int(ry), int(rw), int(rh))
            if not force and payload == self._last_req:
                return
            self._last_req = payload
        m = Int32MultiArray()
        m.data = list(payload)
        self.req_pub.publish(m)

    # ------------------------------------------------ 액션 수락 · 20 Hz 타이머 · 종료
    def on_goal(self, _goal):
        if self.goal is not None:
            self.get_logger().warn('처리 중이라 새 호출을 거절합니다')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_accepted(self, handle):
        self.goal = handle
        handle.executing()
        with self.lock:
            self.session += 1
            self.mission_id = handle.request.mission_id
            self.shot_mission_id = f'{self.mission_id}#{self.session}'
            self.shots = []
            self.n_log = 0
            self.raw_frames.clear()
            self.f.start(time.monotonic(), handle.request.marker_id, self.mission_id)
        if self.raw_sub is None:
            self.raw_sub = self.create_subscription(
                CompressedImage, 'oakd/rgb/image_raw/compressed', self.on_raw_image, RAW_BUF_QOS
            )
        self._set_odom(True)
        self._set_scan(True)
        self._sync_detector(force=True)
        self.timer.reset()
        self.get_logger().info(f'시작: mission={self.mission_id}, 호출자 {handle.request.marker_id}번')

    def on_timer(self):
        if self.goal is None:
            return
        try:
            if self.goal.is_cancel_requested:
                self._end(CANCELED)
                return
            now = time.monotonic()
            with self.lock:
                self.f.scan = self.scan_pts     # 사람 주위를 돌 때(ORBIT) 경로·정면 장애물 검사용
                v, w = self.f.tick(now, self._pose(now))
                active, odom_on, scan_on, reason = (
                    self.f.active, self.f.wants_odom, self.f.wants_scan, self.f.reason
                )
                logs, self.n_log = self.f.log[self.n_log:], len(self.f.log)
            for _, a, b, why in logs:
                self.get_logger().info(f'{a} -> {b} ({why})')
            if active:
                self._send(v, w)
                self._set_odom(odom_on)
                self._set_scan(scan_on)
                self._sync_detector()
            else:
                self._end(reason)
        except Exception as e:
            self.get_logger().error(f'처리 중 오류: {type(e).__name__}: {e}')
            if self.goal is not None:
                self._end('')

    def _end(self, reason: str):
        self.timer.cancel()
        with self.lock:
            handle, self.goal = self.goal, None
            self.session += 1
            self.raw_frames.clear()
            if self.f.active:
                self.f.finish(time.monotonic(), reason)
        self._sync_detector(force=True)
        for i in range(3):
            self._send(0.0, 0.0)
            if i < 2:
                time.sleep(0.02)
        self._set_odom(False)
        self._set_scan(False)
        if self.raw_sub is not None:
            self.destroy_subscription(self.raw_sub)
            self.raw_sub = None
        res = FollowAndVerify.Result(success=reason == ARRIVED, reason=reason)
        if reason == CANCELED:
            handle.canceled(res)
        elif reason:
            handle.succeed(res)
        else:
            handle.abort(res)
        self.get_logger().info(f'결과: success={res.success}, reason={res.reason}')

    def _send(self, v: float, w: float):
        v, w = float(v), float(w)
        if not (math.isfinite(v) and math.isfinite(w)):
            v, w = 0.0, 0.0
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x, m.twist.angular.z = v, w
        self.cmd_pub.publish(m)

    # ------------------------------------------------ 센서 · 검출 후보 · 판독 결과 입력
    def _set_odom(self, on: bool):
        if on and self.odom_sub is None:
            self.odom_sub = self.create_subscription(Odometry, 'odom', self.on_odom, STREAM)
        elif not on and self.odom_sub is not None:
            self.destroy_subscription(self.odom_sub)
            self.odom_sub, self.odom = None, None

    def on_odom(self, m: Odometry):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            self.odom = (time.monotonic(), (p.x, p.y, yaw))

    def _pose(self, now: float):
        """최근 odom (x, y, yaw). unseen_s 넘게 안 왔으면 None."""
        return self.odom[1] if self.odom is not None and now - self.odom[0] <= self.p['unseen_s'] else None

    # ------------------------------------------------ 2D 라이다(scan) 한시 구독 · TF 정면 보정 · 각반 거리 매칭
    # 거리 측정(둘러보기 바닥 좌표 + 1.3m 감속 / 1.0~1.2m 정지 + 1.5m 초과 뒷사람 촬영 제외)은
    # 터틀봇4 2D 라이다 토픽(config/params.yaml 의 scan_topic: 'scan' -> /robot4/scan)을 사용한다.
    # 레이저는 박스 좌우 폭 + 약 1° 안만 보고, 박스 높이로 어림한 거리와 크게 다르면 버린다(박스 어림 거리로 대체).
    def _set_scan(self, on: bool):
        if on and self.scan_sub is None:
            self.scan_sub = self.create_subscription(
                LaserScan, str(self.p['scan_topic']), self.on_scan, STREAM
            )
        elif not on and self.scan_sub is not None:
            self.destroy_subscription(self.scan_sub)
            with self.lock:
                self.scan_pts = None
            self.scan_sub = None

    def _norm_frame(self, fid: str) -> str:
        s = (fid or '').strip().lstrip('/')
        ns = self.get_namespace().strip('/')
        if ns and s.startswith(ns + '/'):
            s = s[len(ns) + 1:]
        return s

    def on_tf_static(self, m: TFMessage):
        with self.lock:
            for t in m.transforms:
                parent = self._norm_frame(t.header.frame_id)
                child = self._norm_frame(t.child_frame_id)
                if not parent or not child:
                    continue
                tr, q = t.transform.translation, t.transform.rotation
                self._static_tf[child] = (
                    parent,
                    tf_matrix(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w),
                )
            self._scan_tf_cache.clear()

    def _get_scan_tf2d(self, frame_id: str) -> tuple:
        """scan 프레임에서 base_link 로의 평면 변환 계수 (tx, ty, r00, r01, r10, r11)을 조회한다."""
        child = self._norm_frame(frame_id)
        if child in ('', 'base_link', 'base_footprint'):
            return (0.0, 0.0, 1.0, 0.0, 0.0, 1.0)
        cached = self._scan_tf_cache.get(child)
        if cached is not None:
            return cached
        cur = child
        mat = np.eye(4, dtype=np.float64)
        for _ in range(16):
            if cur in ('base_link', 'base_footprint'):
                tf2d = (
                    float(mat[0, 3]), float(mat[1, 3]),
                    float(mat[0, 0]), float(mat[0, 1]),
                    float(mat[1, 0]), float(mat[1, 1]),
                )
                self._scan_tf_cache[child] = tf2d
                return tf2d
            step = self._static_tf.get(cur)
            if step is None:
                break
            parent, p_mat = step
            mat = p_mat @ mat
            cur = parent
        yaw = float(self.p['scan_yaw_offset_rad'])
        if child not in self._warned_scan_tf:
            self._warned_scan_tf.add(child)
            self.get_logger().info(
                f'tf_static 미수신 상태라 scan_yaw_offset_rad={yaw:.4f} rad 폴백을 사용합니다 (frame={child})'
            )
        c, s = math.cos(yaw), math.sin(yaw)
        return (0.0, 0.0, c, -s, s, c)

    def on_scan(self, m: LaserScan):
        now = time.monotonic()
        with self.lock:
            tf2d = self._get_scan_tf2d(m.header.frame_id)
        bearings, dists = project_scan_to_base(
            m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max,
            min_m=self.p['scan_min_m'], max_m=self.p['scan_max_m'],
            tf2d=tf2d, cam_x=self.p['scan_camera_x_m'],
        )
        with self.lock:
            self.scan_pts = (now, bearings, dists)

    def _build_dets(self, candidates, now: float):
        scan_b, scan_d = None, None
        if self.scan_pts is not None and (now - self.scan_pts[0]) <= self.p['unseen_s']:
            _, scan_b, scan_d = self.scan_pts
        dets = []
        for c in candidates:
            box = tuple(int(v) for v in c.bbox)
            dist_m = match_box_lidar_dist(
                box, self.p['fx_640'], self.p['cx_640'],
                scan_b, scan_d,
                margin_rad=self.p['scan_margin_rad'],
                cluster_m=self.p['scan_cluster_m'],
            )
            if dist_m is not None:
                est = box_dist(box[3], self.p['box_dist_k'], self.p['box_dist_c'])
                if est is None or not (self.p['lidar_box_ratio_min'] * est <= dist_m
                                       <= self.p['lidar_box_ratio_max'] * est):
                    dist_m = None
            dets.append(Det(box, float(c.confidence), dist_m))
        return dets

    def on_raw_image(self, m: CompressedImage):
        """평소에는 압축 바이트 참조만 가볍게 보관하고, CAPTURE 5장 촬영 순간에만 디코딩한다."""
        key = (m.header.stamp.sec, m.header.stamp.nanosec)
        with self.lock:
            self.raw_frames.append((key, time.monotonic(), m))

    def _find_raw_frame(self, stamp_msg, fallback_now: float):
        key = (stamp_msg.sec, stamp_msg.nanosec)
        for k, t_recv, raw in reversed(self.raw_frames):
            if k == key:
                return t_recv, raw
        if self.raw_frames:
            _, t_recv, raw = self.raw_frames[-1]
            if fallback_now - t_recv <= self.p['unseen_s']:
                return t_recv, raw
        return fallback_now, None

    def on_bands(self, msg: BandCandidateArray):
        now = time.monotonic()
        shots_msg = None
        scan_on = False
        with self.lock:
            if (self.stopping or not self.f.active or self.goal is None
                    or self.goal.is_cancel_requested):
                return
            t_frame, raw_msg = self._find_raw_frame(msg.header.stamp, now)
            dets = self._build_dets(msg.candidates, now)
            out = self.f.on_frame(now, dets, self.p['fx_640'], self.p['cx_640'], t_frame)
            scan_on = self.f.wants_scan
            if out.rois is not None and raw_msg is not None:
                shot = self._make_shot(raw_msg, out.rois)
                if shot is not None:
                    self.shots = ([] if out.first else self.shots) + [shot]
            if out.last and len(self.shots) >= self.p['shot_count']:
                shots_msg = self._make_shots()
        self._set_scan(scan_on)
        self._sync_detector()
        if shots_msg is not None:
            self.shot_pub.publish(shots_msg)

    def on_result(self, m: ArucoResult):
        changed = False
        scan_on = False
        with self.lock:
            if self.f.active and m.mission_id == self.shot_mission_id:
                changed = self.f.on_result(time.monotonic(), m.shot_set, m.status, list(m.read_ids))
                scan_on = self.f.wants_scan
        self.get_logger().info(f'판독 결과 set={m.shot_set} status={m.status} ids={list(m.read_ids)}')
        if changed:
            self._set_scan(scan_on)
            self._sync_detector()

    # ------------------------------------------------ 원본 해상도 무손실 크롭 촬영 메시지 생성
    def _make_shot(self, raw_msg: CompressedImage, rois):
        img = cv2.imdecode(np.frombuffer(raw_msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return None
        h, w = img.shape[:2]
        sq = square_meta(w, h)
        s = ArucoShot(stamp=raw_msg.header.stamp)
        for i, roi, is_target in rois:
            if i >= 256:
                break
            crop = crop_original(img, roi, sq)
            if crop is None:
                continue
            ok, buf = cv2.imencode('.jpg', crop, [cv2.IMWRITE_JPEG_QUALITY, self.p['jpeg_quality']])
            if not ok:
                continue
            r = ArucoRoi(candidate_index=i, roi=list(roi), is_target_person=is_target)
            r.image.header, r.image.format, r.image.data = raw_msg.header, 'jpeg', buf.tobytes()
            s.rois.append(r)
        return s

    def _make_shots(self) -> ArucoShotArray:
        m = ArucoShotArray(
            mission_id=self.shot_mission_id,
            shot_set=self.f.person.shot_set,
            target_marker_id=self.f.marker_id,
            rejected_marker_ids=list(self.f.rejected_ids),
            shots=self.shots,
        )
        m.header.stamp = self.get_clock().now().to_msg()
        return m

    def shutdown(self):
        with self.lock:
            self.stopping = True
        if self.goal is not None:
            self._end('')
            self.cmd_pub.wait_for_all_acked(Duration(seconds=0.5))
        else:
            self._sync_detector(force=True)
        if self.raw_sub is not None:
            self.destroy_subscription(self.raw_sub)
            self.raw_sub = None
        self._set_scan(False)


def main():
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stop = threading.Event()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.set())
    node = None
    try:
        node = GaiterFollowerNode()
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
