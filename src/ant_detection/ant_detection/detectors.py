# 파일 역할: 플로우차트 3-1의 발목 영역 추출(Pose)과 각반 후보 검출(YOLO / HSV / LAB) 알고리즘 모듈.
"""3-1 발목 탐색 영역 추출기(AnkleFinder) 및 각반 검출기(GaiterDetector) (ROS 비의존)."""
import cv2
import numpy as np

from .defaults import SIZE
from .geometry import Det, center_in, clip_box


class ColorDetector:
    """M1 HSV / M2 LAB 색 기반 각반 검출기 (비교·백업용): 임계값 -> 열기 -> 닫기 -> 8-연결영역."""

    def __init__(self, p):
        self.p, m = p, p['method']
        self.code = cv2.COLOR_BGR2HSV if m == 'hsv' else cv2.COLOR_BGR2LAB
        self.lo, self.hi = np.array(p[f'{m}_lower'], np.uint8), np.array(p[f'{m}_upper'], np.uint8)
        self.kernel = np.ones((p['morph_kernel'], p['morph_kernel']), np.uint8)

    def detect(self, img):
        mask = cv2.inRange(cv2.cvtColor(img, self.code), self.lo, self.hi)
        opened = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, self.kernel)
        n, _, st, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
        out = []
        for i in range(1, n):
            x, y, w, h = (int(v) for v in st[i][:4])
            out.append(Det((x, y, w, h), float(opened[y:y + h, x:x + w].mean() / 255.0)))
        return out


class YoloDetector:
    """M5 YOLO 객체 검출기 (운영 기본값). 640x640 화면 전체로 학습한 가중치를 사용한다."""

    def __init__(self, p):
        from ultralytics import YOLO
        if not p['yolo_weights']:
            raise ValueError('method=yolo 이면 yolo_weights 경로가 필요합니다')
        self.model, self.p = YOLO(p['yolo_weights']), p

    def detect(self, img):
        r = self.model.predict(img, imgsz=SIZE, conf=self.p['yolo_conf'], iou=self.p['yolo_iou'], verbose=False)[0]
        return [Det(clip_box(*b), float(c))
                for b, c in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy())]


class GaiterDetector:
    """선정한 검출 방식 1개 + 640 좌표 환산 + 공통 면적·가로세로 비율 필터.

    - 색 방식(HSV, LAB)은 영역마다 잘라서 검사한 뒤 640 좌표로 환산한다.
    - YOLO 는 640 전체 화면에서 1회 추론한 뒤, 중심이 탐색 영역 안인 검출만 남긴다 [합의 12-31].
    """

    def __init__(self, p):
        if p['method'] not in ('hsv', 'lab', 'yolo'):
            raise ValueError(f"method 는 hsv, lab, yolo 중 하나: {p['method']}")
        self.p, self.name = p, p['method']
        self.core = YoloDetector(p) if self.name == 'yolo' else ColorDetector(p)

    def _ok(self, box) -> bool:
        _, _, w, h = box
        return (h > 0
                and self.p['min_area'] <= w * h <= self.p['max_area']
                and self.p['aspect_min'] <= w / h <= self.p['aspect_max'])

    def detect(self, img, region=(0, 0, SIZE, SIZE)):
        return self.detect_regions(img, [region])

    def detect_regions(self, img, regions):
        """주어진 영역 목록 안의 각반 후보를 640 좌표로 반환한다. 영역이 비면 추론하지 않는다."""
        regions = [r for r in regions if r[2] > 0 and r[3] > 0]
        if not regions:
            return []
        if self.name == 'yolo':
            return [d for d in self.core.detect(img)
                    if self._ok(d.box) and any(center_in(d.box, r) for r in regions)]
        out = []
        for ox, oy, rw, rh in regions:
            crop = img[oy:oy + rh, ox:ox + rw]
            if crop.size == 0:
                continue
            for d in self.core.detect(crop):
                x, y, w, h = d.box
                box = (x + ox, y + oy, w, h)
                if self._ok(box):
                    out.append(Det(box, d.score))
        return out


class AnkleFinder:
    """경량 Pose 기반 발목 영역 추출기. 첫 대상 선택(SELECT)과 회전 탐색(SCAN) 때만 사용한다."""
    KNEE, ANKLE = (13, 14), (15, 16)

    def __init__(self, p):
        from ultralytics import YOLO
        if not p['pose_weights']:
            raise ValueError('pose_weights 경로가 필요합니다 (선정 모델: weights/ant_pose_11n.pt)')
        self.model, self.p = YOLO(p['pose_weights']), p

    def regions(self, img):
        r = self.model.predict(img, imgsz=SIZE, conf=self.p['pose_conf'], verbose=False)[0]
        if r.keypoints is None or r.keypoints.conf is None:
            return []
        out, th = [], self.p['pose_kpt_conf']
        for xy, conf, b in zip(r.keypoints.xy.cpu().numpy(), r.keypoints.conf.cpu().numpy(),
                               r.boxes.xywh.cpu().numpy()):
            for k, a in zip(self.KNEE, self.ANKLE):
                if conf[a] < th:
                    continue
                ax, ay = xy[a]
                shin = float(np.hypot(*(xy[k] - xy[a]))) if conf[k] >= th else 0.25 * float(b[3])
                box = clip_box(ax - 0.6 * shin, ay - 0.9 * shin, ax + 0.6 * shin, ay + 0.4 * shin)
                if box[2] > 0 and box[3] > 0:
                    out.append(box)
        return out
