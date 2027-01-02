# 파일 역할: 640x640 레터박스 정규화, 원본 해상도 무손실 역환산 크롭, ROI 여백 확장 및 방위각·겹침 계산 유틸.
"""영상 좌표 변환 및 박스 기하 계산 함수 모음 (ROS 비의존)."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .defaults import SIZE


@dataclass(frozen=True)
class Square:
    """원본 -> 640x640 변환 정보: u640 = u * s + ox."""
    s: float     # 축소 비율 (704 원본이면 640/704 ≈ 0.91)
    ox: float    # 640 화면 왼쪽에 넣은 여백 (정사각형 원본이면 0)
    oy: float    # 640 화면 위쪽에 넣은 여백
    w: int       # 원본 영상의 가로 픽셀
    h: int       # 원본 영상의 세로 픽셀


@dataclass(frozen=True)
class Det:
    """640x640 좌표계의 각반 검출 후보 1개."""
    box: tuple            # (x, y, w, h), 640 화면 픽셀
    score: float          # 검출 점수 (YOLO 신뢰도 또는 색 채움 비율, 0~1)
    dist_m: float = None  # 2D 라이다(scan)로 측정한 실제 거리(m). 미수신·무효 시 None (픽셀 폴백용)


def to_square(img):
    """영상을 640x640 레터박스로 변환한다. 이미 640x640 이면 그대로 돌려준다."""
    h, w = img.shape[:2]
    if (w, h) == (SIZE, SIZE):
        return img, Square(1.0, 0.0, 0.0, w, h)
    s = SIZE / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    ox, oy = (SIZE - nw) // 2, (SIZE - nh) // 2
    out = np.full((SIZE, SIZE, 3), 114, np.uint8)
    out[oy:oy + nh, ox:ox + nw] = cv2.resize(img, (nw, nh))
    return out, Square(s, ox, oy, w, h)


def square_meta(w: int, h: int) -> Square:
    """영상 리사이즈 없이 원본 가로·세로만으로 Square 변환 계수를 구한다."""
    if (w, h) == (SIZE, SIZE):
        return Square(1.0, 0.0, 0.0, w, h)
    s = SIZE / max(h, w)
    nw, nh = int(round(w * s)), int(round(h * s))
    return Square(s, (SIZE - nw) // 2, (SIZE - nh) // 2, w, h)


def crop_original(img, box, sq: Square):
    """640 좌표의 박스를 원본 픽셀에서 그대로 잘라 낸다. 유효 영역이 없으면 None."""
    x, y, w, h = box
    x0, y0 = max(0, math.floor((x - sq.ox) / sq.s)), max(0, math.floor((y - sq.oy) / sq.s))
    x1, y1 = min(sq.w, math.ceil((x + w - sq.ox) / sq.s)), min(sq.h, math.ceil((y + h - sq.oy) / sq.s))
    return img[y0:y1, x0:x1] if x1 > x0 and y1 > y0 else None


def clip_box(x0, y0, x1, y1):
    """실수 좌표를 정수로 반올림하고 640x640 화면 안으로 잘라 (x, y, w, h)로 돌려준다."""
    x0, y0 = max(0, int(round(x0))), max(0, int(round(y0)))
    x1, y1 = min(SIZE, int(round(x1))), min(SIZE, int(round(y1)))
    return x0, y0, max(0, x1 - x0), max(0, y1 - y0)


def make_roi(box, margin: float):
    """ArUco 판독용 ROI: 사방으로 margin(기본 20%) 넓히고 화면 경계로 제한한다."""
    x, y, w, h = box
    return clip_box(x - w * margin, y - h * margin, x + w + w * margin, y + h + h * margin)


def center(b):
    """박스 (x, y, w, h)의 중심 좌표 (cx, cy)."""
    return b[0] + b[2] / 2, b[1] + b[3] / 2


def area(d: Det):
    """검출 후보 박스의 면적."""
    return d.box[2] * d.box[3]


def iou(a, b) -> float:
    """두 박스 (x, y, w, h)의 IoU(교집합 ÷ 합집합)."""
    iw = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    ih = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    union = a[2] * a[3] + b[2] * b[3] - iw * ih
    return iw * ih / union if union > 0 else 0.0


def center_in(box, region) -> bool:
    """검출 박스의 중심점이 탐색 영역 안에 들어오는지 확인한다."""
    cx, cy = center(box)
    rx, ry, rw, rh = region
    return rx <= cx <= rx + rw and ry <= cy <= ry + rh


def bearing(u: float, fx: float, cx: float) -> float:
    """화면 가로 위치 u 를 로봇 정면 기준 좌우 각도(rad, 왼쪽 +)로 변환한다."""
    return math.atan2(cx - u, fx)


def box_dist(h: float, k: float, c: float):
    """각반 박스 높이(640 화면 px)로 어림한 거리(m) = k / h + c. 높이가 0 이하면 None.

    k=102, c=0.16 은 robot4 거리별 rosbag(1.0/1.2/1.5/1.9/3.0 m) 라벨 박스 높이 중앙값으로 맞춘 값이다 (오차 최대 약 7%).
    """
    return k / h + c if h > 0 else None


def wrap(a: float) -> float:
    """각도를 [-pi, pi] 범위로 정규화한다."""
    return math.atan2(math.sin(a), math.cos(a))


def tf_matrix(tx: float, ty: float, tz: float, qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """3차원 평행이동·쿼터니언 회전을 4x4 동차 변환 행렬로 만든다 (tf_static 체인 합성용)."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n > 0.0:
        qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    else:
        qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
    m = np.eye(4, dtype=np.float64)
    m[0, 0] = 1.0 - 2.0 * (qy * qy + qz * qz)
    m[0, 1] = 2.0 * (qx * qy - qz * qw)
    m[0, 2] = 2.0 * (qx * qz + qy * qw)
    m[1, 0] = 2.0 * (qx * qy + qz * qw)
    m[1, 1] = 1.0 - 2.0 * (qx * qx + qz * qz)
    m[1, 2] = 2.0 * (qy * qz - qx * qw)
    m[2, 0] = 2.0 * (qx * qz - qy * qw)
    m[2, 1] = 2.0 * (qy * qz + qx * qw)
    m[2, 2] = 1.0 - 2.0 * (qx * qx + qy * qy)
    m[0, 3], m[1, 3], m[2, 3] = float(tx), float(ty), float(tz)
    return m


def project_scan_to_base(
    ranges,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    min_m: float = 0.20,
    max_m: float = 6.0,
    tf2d: tuple = (0.0, 0.0, 1.0, 0.0, 0.0, 1.0),
    cam_x: float = -0.06,
):
    """LaserScan 유효 광선을 base_link 평면으로 변환해 (카메라 기준 방위각 배열, 로봇 중심 거리 배열)을 반환한다."""
    arr = np.asarray(ranges, dtype=np.float64)
    if arr.size == 0 or not math.isfinite(angle_min) or not math.isfinite(angle_increment):
        return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64)
    lo = max(float(range_min) if math.isfinite(range_min) else 0.0, float(min_m))
    hi = min(float(range_max) if math.isfinite(range_max) and range_max > 0 else float(max_m), float(max_m))
    valid = np.isfinite(arr) & (arr >= lo) & (arr <= hi)
    if not np.any(valid):
        return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64)
    idx = np.nonzero(valid)[0].astype(np.float64)
    ang = float(angle_min) + idx * float(angle_increment)
    rv = arr[valid]
    xs, ys = rv * np.cos(ang), rv * np.sin(ang)
    tx, ty, r00, r01, r10, r11 = tf2d
    xb = tx + r00 * xs + r01 * ys
    yb = ty + r10 * xs + r11 * ys
    # 카메라 렌즈 위치(cam_x, 0)에서 바라본 수평 방위각과 base_link 기준 실제 수평 거리(m)
    bearings = np.arctan2(yb, xb - float(cam_x))
    dists = np.hypot(xb, yb)
    return bearings, dists


def match_box_lidar_dist(
    box: tuple,
    fx: float,
    cx: float,
    scan_bearings: np.ndarray,
    scan_dists: np.ndarray,
    margin_rad: float = 0.0175,
    cluster_m: float = 0.20,
):
    """각반 박스 좌우 폭 + 양옆 margin_rad(약 1°) 안의 레이저 점들 중 배경을 제외한 앞쪽 발목 클러스터 거리(m)를 반환한다."""
    if scan_bearings is None or scan_dists is None or len(scan_bearings) == 0:
        return None
    x, _, w, _ = box
    b_c = bearing(x + w / 2.0, fx, cx)
    b_half = 0.5 * abs(bearing(x, fx, cx) - bearing(x + w, fx, cx))
    win = b_half + float(margin_rad)
    diff = np.abs((scan_bearings - b_c + math.pi) % (2.0 * math.pi) - math.pi)
    hits = np.sort(scan_dists[diff <= win])
    if hits.size == 0:
        return None
    # 좁은 발목 옆을 스쳐 뒤쪽 벽에 맞은 먼 레이저를 걸러내기 위해 가장 가까운 표면 클러스터만 중앙값 산출
    fg = hits[hits <= hits[0] + float(cluster_m)]
    val = float(np.median(fg))
    return val if math.isfinite(val) and val > 0.0 else None
