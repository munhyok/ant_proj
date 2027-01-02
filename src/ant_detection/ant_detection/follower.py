# 파일 역할: 플로우차트 3-2의 360° 둘러보기·거리순 방문, 접근·감속·정지, 양쪽 ±30° 재탐색, 5장 촬영 및 판독 결과 처리 상태기계.
"""3-2 추종·정지·ArUco 촬영 상태기계(Follower) 도메인 모듈 (ROS 통신과 분리된 순수 로직).

기본 흐름 (odom 있음):
  SELECT -> SURVEY(제자리 360°, 30°씩 멈춰 보며 사람 바닥 좌표 기록) -> SEEK(가장 가까운 사람 방향으로 돌고 ±30° 확인)
  -> FOLLOW -> STOP -> CAPTURE -> WAIT_RESULT -> (다른 번호면) 현재 위치에서 가장 가까운 남은 사람으로 SEEK ...
각반은 보이는데 두 번 찍어도 마커가 없으면(NOT_FOUND) 사람 주위를 90° 돌아 다시 찍고(두 번), 그래도 없으면 180° 까지 돈다
  (ORBIT -> SEEK -> FOLLOW -> STOP -> CAPTURE). 라이다로 길이 막혔으면 돌지 않고 탈락시킨다.
odom 이 없으면 예전 방향 기준 방식(SELECT/SCAN, 탈락 방향 ±15°)으로 동작한다.
"""
from collections import deque
from dataclasses import dataclass, field
import math

from ant_interfaces.msg import ArucoResult

from .defaults import FOLLOW_DEFAULTS, SIZE
from .geometry import area, bearing, box_dist, center, clip_box, iou, make_roi, wrap

# 상태 정의 (SURVEY·SEEK 는 odom 기반 거리순 방문, SCAN 은 odom 없을 때의 예전 한 바퀴 탐색)
IDLE, SELECT, SURVEY, SEEK, SCAN, FOLLOW, LOST_WAIT, LOST_SEARCH, STOP, CAPTURE, WAIT_RESULT, DONE, ORBIT = (
    'IDLE', 'SELECT', 'SURVEY', 'SEEK', 'SCAN', 'FOLLOW', 'LOST_WAIT', 'LOST_SEARCH', 'STOP', 'CAPTURE',
    'WAIT_RESULT', 'DONE', 'ORBIT')

# 액션 종료 사유 (빈 문자열은 카메라 고장·예외·노드 종료에 따른 ABORTED)
ARRIVED, WRONG_MARKER, NO_MARKER, MARKER_LOST, CANCELED = (
    'ARRIVED', 'WRONG_MARKER', 'NO_MARKER', 'MARKER_LOST', 'CANCELED')

# ArUco 판독 응답 상태
TARGET_FOUND, OTHER_ID, NOT_FOUND = ArucoResult.TARGET_FOUND, ArucoResult.OTHER_ID, ArucoResult.NOT_FOUND


@dataclass
class FrameOut:
    """한 프레임 처리 결과로 촬영할 ROI 목록 및 묶음 경계 여부."""
    rois: list = None          # [(candidate_index, roi, is_target_person)] 또는 None
    first: bool = False        # 5장 묶음 중 첫 장
    last: bool = False         # 5장 묶음 중 마지막 장


@dataclass
class Rotation:
    """제자리 회전 탐색(SCAN / LOST_SEARCH) 진행 상태."""
    direction: int       # +1 = 왼쪽(반시계), -1 = 오른쪽
    goal: float          # 목표 회전각 (rad)
    t0: float            # 회전 시작 시각 (초)
    time_limit: float    # 최대 허용 시간 (초)
    done: float = 0.0    # 누적 회전량 (rad)


@dataclass
class Person:
    """현재 추종 중인 대상 1명의 관측·이력 정보."""
    box: tuple
    bearing: float
    heading_at_seen: float
    t_start: float
    t_seen: float
    t_best: float
    heights: deque
    dists: deque = None
    best: float = 0.0
    best_dist: float = math.inf
    last_dist: float = None
    t_dist: float = None
    t_near: float = None
    lost_fail: int = 0
    shot_set: int = 1
    xy: tuple = None           # 마지막으로 본 바닥 좌표 (odom, m). 탈락 시 반경 제외 기준
    spot: object = None        # 둘러보기에서 고른 Spot (없으면 None)


@dataclass
class Spot:
    """둘러보기에서 찾은 사람 1명: 두 발 관측점을 묶은 odom 바닥 좌표."""
    pts: list = field(default_factory=list)   # [(x, y, 라이다 거리 여부)]
    state: str = ''                           # '' 방문 후보, 'missed' 방향을 돌아도 다시 못 찾음

    def _use(self):
        return [p for p in self.pts if p[2]] or self.pts

    @property
    def x(self):
        u = self._use()
        return sum(p[0] for p in u) / len(u)

    @property
    def y(self):
        u = self._use()
        return sum(p[1] for p in u) / len(u)

    @property
    def lidar(self):
        """관측점 절반 이상이 라이다 거리면 True. 박스 크기로만 잰 사람은 목록 뒤로 보낸다."""
        return 2 * sum(1 for p in self.pts if p[2]) >= len(self.pts)


@dataclass
class Survey:
    """제자리 360° 둘러보기 진행 상태: 30°씩 돌고 멈춰서 영상 몇 장을 본다."""
    t0: float
    turned: float = 0.0        # 누적 회전량 (rad)
    goal: float = 0.0          # 이번 단계 목표 누적 회전량 (rad)
    looking: bool = True       # True = 멈춰서 보는 중, False = 다음 방향으로 도는 중
    t_look: float = 0.0
    frames: int = 0


@dataclass
class Seek:
    """다음 방문 대상 방향으로 돌고 ±seek_rad 안에서 다시 찾는 상태."""
    spot: Spot
    goals: list                # 차례로 맞출 odom 방향 (정면 -> +30° -> -30°)
    t0: float
    i: int = 0
    t_hold: float = None


@dataclass
class Orbit:
    """마커가 안 보이는 사람 주위를 반지름 r 로 돌아 반대쪽에서 다시 찍기 위한 진행 상태 (odom 바닥 좌표)."""
    cx: float                  # 사람(각반) 바닥 좌표
    cy: float
    r: float                   # 도는 반지름 (m): 정지했을 때의 라이다 거리
    stages: list               # 차례로 멈춰 찍을 누적 회전각 (rad), 기본 [90°, 180°]
    t0: float                  # 이번 단계 시작 시각
    direction: int = 0         # +1 = 사람 기준 반시계, -1 = 시계, 0 = 아직 안 정함
    i: int = 0                 # 지금 가는 단계
    done: float = 0.0          # 사람 기준 누적 회전각 (rad)
    phi: float = None          # 직전 틱의 사람 -> 로봇 방향 (rad)
    checked: bool = False      # 이번 단계 경로(지금 자리 -> 이번 단계 자리)를 라이다로 확인했는지


class Follower:
    """추종·정지·촬영 판단기. 외부 노드는 start / on_frame / on_result / tick 만 호출한다."""

    def __init__(self, params=None):
        self.p = {**FOLLOW_DEFAULTS, **(params or {})}
        self.state, self.reason, self.log = IDLE, '', []
        # 같은 mission_id + marker_id 로 다시 호출될 때 이어 쓸 탈락 정보 (ARRIVED 또는 memory_s 경과 시 지움)
        self.mem = None

    def start(self, now, marker_id, mission_id=''):
        self.marker_id, self.reason, self.log = marker_id, '', []
        self.heading, self._cmd, self._t_tick = 0.0, (0.0, 0.0), now
        self._yaw, self._yaw_t, self.t_frame = None, None, None
        self.fx, self.cx = 1.0, 0.0
        self.person, self.rot, self.sv, self.seek, self.orb = None, None, None, None, None
        self.scan = None                       # 노드가 넣어 주는 최근 라이다 (시각, 방위각들, 거리들), 로봇 기준
        self.t_call, self.legacy = now, not self.p['survey_enabled']
        self.poses = deque(maxlen=40)          # 최근 2초 odom (t, x, y, yaw): 영상 시각의 로봇 자세 조회용
        self.spots, self.surveys = [], 0
        self.key = (str(mission_id), int(marker_id))
        m = self.mem
        if m is None or m['key'] != self.key or now - m['t'] > self.p['memory_s']:
            m = self.mem = None
        # 이전 호출에서 탈락한 번호는 판독 쪽에 계속 넘기고, 그 위치는 방문 순서만 맨 뒤로 미룬다 (금지 아님).
        self.rejected_ids = list(m['ids']) if m else []
        self.prior_xy = list(m['xy']) if m else []
        self.checked, self.read_other = 0, False
        self.rejected_xy = []                  # 이번 호출 탈락자 바닥 좌표: reject_radius_m 안은 다시 고르지 않는다
        # odom 이 없을 때 쓰는 방향 기준 제외. rejected_dirs 와 같은 순서로, 탈락 순간 라이다 거리(m).
        # 가장 최근 탈락자만 값을 유지하고 예전 탈락자는 None(방향만으로 제외)으로 바꾼다.
        self.rejected_dirs, self.rejected_dists = [], []
        self._go(SELECT, now, 'start' + (', remembered ids %s' % self.rejected_ids if m else ''))

    def finish(self, now, reason, why=''):
        self.reason = reason
        self.orb = None
        if self.active:
            self._remember(now, reason)
        self._go(DONE, now, why or reason)

    def _remember(self, now, reason):
        if reason == ARRIVED:
            self.mem = None
        else:
            self.mem = dict(key=self.key, ids=list(self.rejected_ids), xy=self.prior_xy + self.rejected_xy, t=now)

    @property
    def active(self):
        return self.state not in (IDLE, DONE)

    def _go(self, state, now, why=''):
        self.log.append((now, self.state, state, why))
        self.state, self.t_state, self.t_empty = state, now, None

    @property
    def wants_pose(self):
        return self.state in (SELECT, SURVEY, SEEK, SCAN)

    @property
    def wants_odom(self):
        """바닥 좌표(x, y)와 방향을 쓰므로 액션 수행 중에는 계속 odom 을 구독한다."""
        return self.active

    @property
    def wants_scan(self):
        """판독 답을 기다리는 동안만 라이다(scan)를 끄고, 나머지 액션 구간에서는 구독한다."""
        return self.active and self.state != WAIT_RESULT

    @property
    def region(self):
        """FOLLOW 상태에서는 직전 각반 주변 범위만, 그 외 상태에서는 640 전체 화면."""
        if self.state != FOLLOW:
            return 0, 0, SIZE, SIZE
        x, y, w, h = self.person.box
        g = self.p['near_ratio'] * h
        return clip_box(x - g, y - g, x + w + g, y + h + g)

    # ------------------------------------------------ 영상(검출 후보) 1장 수신
    def on_frame(self, now, dets, fx, cx, t_frame=None):
        t_frame = now if t_frame is None else t_frame
        self.fx, self.cx, self.t_frame = fx, cx, t_frame
        if (self.state == SELECT and self.legacy) or self.state == SCAN:
            ok = self._allowed(dets, t_frame)
            if ok:
                self._follow_new(now, self._pick_closest(ok), t_frame)
            elif self.state == SELECT:
                self.t_empty = now if self.t_empty is None else self.t_empty
                if now - self.t_empty >= self.p['unseen_s']:
                    self._start_scan(now)
        elif self.state == SURVEY:
            sv = self.sv
            if sv.looking and t_frame >= sv.t_look + self.p['survey_settle_s']:
                sv.frames += 1
                for d in dets:
                    self._add_obs(d, t_frame)
        elif self.state == SEEK:
            d = self._seek_match(dets, t_frame)
            if d is not None:
                self._follow_new(now, d, t_frame, self.seek.spot)
                if self.orb is not None:
                    self.person.shot_set = 3 + 2 * self.orb.i  # 90° 자리 = 3(재촬영 4), 180° 자리 = 5(재촬영 6)
        elif self.state == FOLLOW:
            d = self._match(dets, self.person.box)
            if d is not None:
                self._seen(d, t_frame)
                self._judge_stop(now)
        elif self.state == LOST_WAIT:
            d = self._match(dets, self._box_after_turn())
            if d is not None:
                self._resume(now, d, t_frame)
        elif self.state == LOST_SEARCH:
            d = self._match_after_turn(dets, t_frame)
            if d is not None:
                self._resume(now, d, t_frame)
        elif self.state in (STOP, CAPTURE, WAIT_RESULT):
            d = self._match(dets, self.person.box)
            if d is not None:
                self._seen(d, t_frame)
            if self.state == CAPTURE and t_frame >= self.t_next_shot:
                return self._capture(now, dets, d, t_frame)
        return FrameOut()

    # ------------------------------------------------ ArUco 판독 결과 수신
    def on_result(self, now, shot_set, status, read_ids):
        if self.state != WAIT_RESULT or shot_set != self.person.shot_set:
            return False
        if status == TARGET_FOUND:
            self.finish(now, ARRIVED)
            return True
        if status == NOT_FOUND:
            self._not_found(now, 'NOT_FOUND')
        else:
            self.read_other = True
            new, old = [], []
            for i in (int(i) for i in read_ids):
                if i == self.marker_id:
                    continue
                if i in self.rejected_ids:
                    old.append(i)
                elif i not in new:
                    new.append(i)
            self.rejected_ids.extend(new)
            # 이미 탈락한 번호만 다시 읽힌 사람(재방문)은 3명 상한에 세지 않는다.
            count = bool(new) or not old
            self._reject(now, 'OTHER_ID' if count else f'OTHER_ID {old} already rejected', count)
        return True

    def _not_found(self, now, why):
        q = self.person
        if q.shot_set == 1:
            q.shot_set = 2
            self._begin_capture(now, why + ', retake')
        elif q.shot_set == 2:
            if not self._start_orbit(now, why + ' twice'):
                self._reject(now, why + ' twice')
        elif self.orb is not None and (q.shot_set - 3) % 2 == 0:
            q.shot_set += 1                    # 돈 자리에서도 처음처럼 한 번 더 찍는다
            self._begin_capture(now, why + ', retake')
        elif self.orb is not None and self.orb.i + 1 < len(self.orb.stages):
            self._orbit_next(now, why)
        else:
            self._reject(now, why + ' after orbit')

    # ------------------------------------------------ 20 Hz 주기 점검 및 속도 산출
    def tick(self, now, pose=None):
        """pose = odom (x, y, yaw) 또는 None. 회전량은 odom 방향 변화로, 없으면 직전 회전 명령으로 적분한다."""
        yaw = pose[2] if pose is not None else None
        turned = self._cmd[1] * (now - self._t_tick)
        self._t_tick = now
        if pose is not None:
            last = self.poses[-1] if self.poses else None
            if (last is not None and now - last[0] <= 1.0
                    and math.hypot(pose[0] - last[1], pose[1] - last[2]) > self.p['odom_jump_m']):
                self._odom_jump(now)
            elif self._yaw is not None:
                turned = wrap(yaw - self._yaw)
            self._yaw_t = now
            self.poses.append((now, float(pose[0]), float(pose[1]), float(yaw)))
        self._yaw = yaw
        self.heading += turned
        v, w = 0.0, 0.0
        if self.active and now - self.t_call >= self.p['call_max_s']:
            self._finish_empty(now, 'call time over')
        if self.state == SELECT:
            waited = now - self.t_state
            if self.t_frame is None:
                if waited > self.p['first_frame_wait_s']:
                    self.finish(now, '', 'no camera image')
            elif not self.legacy:
                if self._pose_now(now) is not None:
                    self._start_survey(now)
                elif waited > self.p['odom_wait_s']:
                    self._to_legacy(now, 'no odom')
            elif waited > self.p['first_frame_wait_s']:
                self._start_scan(now)
        elif self.state == SURVEY:
            w = self._survey_tick(now, turned, yaw is not None)
        elif self.state == SEEK:
            w = self._seek_tick(now)
        elif self.state == ORBIT:
            v, w = self._orbit_tick(now)
        elif self.state == SCAN:
            w, over = self._rotate(now, turned, yaw is not None)
            if over:
                self._finish_empty(now)
        elif self.state == FOLLOW:
            v, w = self._follow(now)
        elif self.state == LOST_WAIT:
            if now - self.t_state >= self.p['lost_wait_s']:
                self._start_lost_search(now)
        elif self.state == LOST_SEARCH:
            w, over = self._rotate(now, turned, yaw is not None)
            if over:
                self._lost_failed(now)
        elif self.state == STOP:
            if now - self.t_state >= self.p['follow_settle_s']:
                self._begin_capture(now, 'settled')
        elif self.state == CAPTURE:
            if now - self.t_state > self.p['capture_max_s']:
                self._not_found(now, 'capture timeout')
        elif self.state == WAIT_RESULT:
            if now - self.t_state > self.p['result_wait_s']:
                self._not_found(now, 'result timeout')
        wmax = max(0.0, self.p['max_ang_vel'])
        vmax = max(0.0, self.p['follow_max_vel'])
        if not (math.isfinite(v) and math.isfinite(w)):
            v, w = 0.0, 0.0
        self._cmd = (min(max(v, 0.0), vmax), min(max(w, -wmax), wmax))
        return self._cmd

    # ------------------------------------------------ 대상 선택, 회전 탐색
    def _bearing(self, box):
        return bearing(center(box)[0], self.fx, self.cx)

    def _allowed(self, dets, t=None):
        """탈락한 사람은 다시 고르지 않는다. odom 이 있으면 바닥 좌표 반경(reject_radius_m), 없으면 방향으로 판단한다."""
        out = []
        for d in dets:
            xy = None if self.legacy else self._world(d, self.t_frame if t is None else t)
            if xy is not None:
                if not self._near(self.rejected_xy, xy[0], xy[1]):
                    out.append(d)
            elif not any(self._blocked(d, r, rd) for r, rd in zip(self.rejected_dirs, self.rejected_dists)):
                out.append(d)
        return out

    def _blocked(self, d, r, rd):
        """[odom 없을 때] 탈락한 사람 방향(±reject_half_rad) 안의 후보는 제외한다.
        단, 방금 탈락한 사람과 라이다 거리가 reject_dist_gap_m 넘게 다르면 그 뒤(또는 앞)에 선 다른 작업자로 보고 허용한다.
        (앞사람 바로 뒤에 목표 작업자가 서 있어 화면상 방향이 거의 겹치는 경우 대비)
        """
        if abs(wrap(self.heading + self._bearing(d.box) - r)) > self.p['reject_half_rad']:
            return False
        if rd is not None and d.dist_m is not None and abs(d.dist_m - rd) > self.p['reject_dist_gap_m']:
            return False
        return True

    def _pick_closest(self, dets):
        """유효 라이다 거리(dist_m)가 있는 후보를 최우선으로 가까운 순 선택하고, 없으면 박스 면적 큰 순으로 폴백한다."""
        return min(
            dets,
            key=lambda d: (0, d.dist_m, -area(d)) if d.dist_m is not None else (1, 0.0, -area(d)),
        )

    def _follow_new(self, now, d, t_frame, spot=None):
        dists = deque(maxlen=self.p['avg_frames'])
        t_dist = None
        if d.dist_m is not None:
            dists.append(d.dist_m)
            t_dist = t_frame
        self.person = Person(
            d.box, self._bearing(d.box), self.heading, now, t_frame, now,
            deque([d.box[3]], maxlen=self.p['avg_frames']),
            dists=dists, last_dist=d.dist_m, t_dist=t_dist, xy=self._world(d, t_frame), spot=spot,
        )
        dist_tag = f', {d.dist_m:.2f}m' if d.dist_m is not None else ''
        self._go(FOLLOW, now, f'person {self.checked + 1}{dist_tag}')

    def _start_scan(self, now):
        self.rot = Rotation(1, self.p['scan_rad'], now, self.p['scan_max_s'])
        self._go(SCAN, now)

    def _rotate(self, now, turned, has_yaw):
        r = self.rot
        if has_yaw:
            r.done += turned * r.direction
        if r.done >= r.goal or now - r.t0 > r.time_limit:
            return 0.0, True
        if not has_yaw:
            return 0.0, now - max(r.t0, self._yaw_t or r.t0) > self.p['odom_wait_s']
        if self.t_frame is None or now - self.t_frame > self.p['unseen_s']:
            return 0.0, False
        return r.direction * self.p['scan_ang_vel'], False

    # ------------------------------------------------ FOLLOW
    def _same_size(self, d):
        q = self.person
        if d.dist_m is not None and q.last_dist is not None:
            return abs(d.dist_m - q.last_dist) <= self.p['match_dist_gate_m']
        a, b = d.box[3], q.box[3]
        return min(a, b) >= self.p['match_size_ratio'] * max(a, b)

    def _box_after_turn(self):
        q = self.person
        x, y, w, h = q.box
        b = q.bearing - (self.heading - q.heading_at_seen)
        if abs(b) >= math.pi / 2:
            return None
        u = self.cx - self.fx * math.tan(b)
        return (u - w / 2, y, w, h) if 0 <= u <= SIZE else None

    def _match(self, dets, pb):
        if pb is None:
            return None
        gate = max(self.p['match_gate'] * pb[3], self.p['match_gate_min_px'])
        near = []
        for d in dets:
            dist = math.dist(center(d.box), center(pb))
            if self._same_size(d) and (dist <= gate or iou(d.box, pb) > 0):
                near.append((dist, d))
        return min(near, key=lambda n: n[0])[1] if near else None

    def _match_after_turn(self, dets, t=None):
        q = self.person
        last = q.heading_at_seen + q.bearing
        near = [(abs(wrap(self.heading + self._bearing(d.box) - last)), d)
                for d in self._allowed(dets, t) if self._same_size(d)]
        near = [n for n in near if n[0] <= self.p['lost_match_rad']]
        return min(near, key=lambda n: n[0])[1] if near else None

    def _seen(self, d, t):
        q = self.person
        q.box, q.bearing, q.heading_at_seen, q.t_seen = d.box, self._bearing(d.box), self.heading, t
        q.heights.append(d.box[3])
        xy = self._world(d, t)
        if xy is not None:
            q.xy = xy
        if d.dist_m is not None:
            q.dists.append(d.dist_m)
            q.last_dist = d.dist_m
            q.t_dist = t
        elif q.t_dist is not None and (t - q.t_dist) > 1.5:
            q.last_dist = None

    def _resume(self, now, d, t):
        self.person.heights.clear()
        if self.person.dists is not None:
            self.person.dists.clear()
        self.person.t_near = None
        self._seen(d, t)
        self._go(FOLLOW, now, 'found again')

    def _has_fresh_dist(self, now):
        q = self.person
        return bool(q.dists) and q.t_dist is not None and (now - q.t_dist) <= self.p['unseen_s']

    def _judge_stop(self, now):
        q = self.person
        if self._has_fresh_dist(now):
            if len(q.dists) < q.dists.maxlen:
                return
            avg_d = sum(q.dists) / len(q.dists)
            if avg_d <= q.best_dist - self.p['approach_eps_m']:
                q.best_dist, q.t_best = avg_d, now
            if avg_d > self.p['follow_slow_m']:
                q.t_near = None
            elif q.t_near is None:
                q.t_near = now
            if avg_d <= self.p['follow_stop_m']:
                self._go(STOP, now, f'dist {avg_d:.2f} m')
            elif q.t_near is not None and now - max(q.t_near, q.t_best) >= self.p['stall_s']:
                self._go(STOP, now, f'stalled at {avg_d:.2f} m')
            return

        if len(q.heights) < q.heights.maxlen:
            return
        avg = sum(q.heights) / len(q.heights)
        if avg >= q.best + self.p['grow_eps_px']:
            q.best, q.t_best = avg, now
        if avg < self.p['follow_slow_px']:
            q.t_near = None
        elif q.t_near is None:
            q.t_near = now
        if avg >= self.p['follow_stop_px']:
            self._go(STOP, now, f'height {avg:.0f} px')
        elif q.t_near is not None and now - max(q.t_near, q.t_best) >= self.p['stall_s']:
            self._go(STOP, now, f'stalled at {avg:.0f} px')

    def _follow(self, now):
        q = self.person
        if now - q.t_seen > self.p['unseen_s']:
            self._go(LOST_WAIT, now, 'unseen')
            return 0.0, 0.0
        if now - q.t_best >= self.p['follow_no_progress_s'] or now - q.t_start >= self.p['follow_person_s']:
            self._reject(now, 'no progress or person time over')
            return 0.0, 0.0
        if self._has_fresh_dist(now):
            avg_d = sum(q.dists) / len(q.dists)
            if avg_d <= self.p['follow_stop_m']:
                v = 0.0
            elif avg_d <= self.p['follow_slow_m']:
                v = self.p['follow_slow_vel']
            else:
                v = self.p['follow_max_vel']
        else:
            slow = sum(q.heights) / len(q.heights) >= self.p['follow_slow_px']
            v = self.p['follow_slow_vel'] if slow else self.p['follow_max_vel']
        return v, self.p['turn_gain'] * (q.bearing - (self.heading - q.heading_at_seen))

    # ------------------------------------------------ LOST
    def _start_lost_search(self, now):
        q = self.person
        side = 1 if q.bearing >= 0 else -1
        direction = side if q.lost_fail % 2 == 0 else -side
        offset = wrap(self.heading - q.heading_at_seen) * direction
        goal = max(0.0, self.p['lost_search_rad'] - offset)
        limit = 2 * goal / self.p['scan_ang_vel'] + self.p['odom_wait_s']
        self.rot = Rotation(direction, goal, now, limit)
        self._go(LOST_SEARCH, now)

    def _lost_failed(self, now):
        self.person.lost_fail += 1
        if self.person.lost_fail >= self.p['lost_max_fail']:
            self.finish(now, MARKER_LOST)
        else:
            self._go(LOST_WAIT, now, 'search failed')

    # ------------------------------------------------ CAPTURE
    def _begin_capture(self, now, why):
        self.shots, self.t_next_shot = 0, now
        self._go(CAPTURE, now, f'set {self.person.shot_set}, {why}')

    def _near_for_capture(self, d, target):
        """현재 정지 위치 근처(capture_max_m 이내) 각반만 남겨 원거리 뒷사람 마커 조기 종료를 막는다."""
        if d is target:
            return True
        if d.dist_m is not None and d.dist_m > self.p['capture_max_m']:
            return False
        ref_h = target.box[3] if target is not None else self.person.box[3]
        if ref_h > 0 and d.box[3] < self.p['capture_min_height_ratio'] * ref_h:
            return False
        return True

    def _capture(self, now, dets, target, t_frame):
        kept = [(i, d) for i, d in enumerate(dets) if self._near_for_capture(d, target)]
        if not kept:
            return FrameOut()
        rep = target if target is not None else self._pick_closest([d for _, d in kept])
        rois = [(i, make_roi(d.box, self.p['roi_margin_ratio']), d is rep) for i, d in kept]
        self.shots += 1
        self.t_next_shot = t_frame + self.p['shot_interval_s'] * 0.9
        last = self.shots >= self.p['shot_count']
        if last:
            self._go(WAIT_RESULT, now)
        return FrameOut(rois, self.shots == 1, last)

    # ------------------------------------------------ 탈락, 다음 사람, 종료
    def _reject(self, now, why, count=True):
        q = self.person
        self.orb = None
        self.rejected_dirs.append(wrap(q.heading_at_seen + q.bearing))
        self.rejected_dists = [None] * len(self.rejected_dists) + [q.last_dist]
        if q.xy is not None:
            self.rejected_xy.append(q.xy)
        self.checked += int(count)
        if self.checked >= self.p['follow_max_people']:
            self._finish_empty(now, 'reject: ' + why)
        elif self.legacy:
            self._go(SELECT, now, 'reject: ' + why)
        else:
            self._next_target(now, 'reject: ' + why)

    def _finish_empty(self, now, why=''):
        """이번 호출에서 다른 번호가 하나라도 읽혔으면 WRONG_MARKER, 아니면 NO_MARKER."""
        self.finish(now, WRONG_MARKER if self.read_other else NO_MARKER, why)

    # ------------------------------------------------ odom 자세 · 바닥 좌표
    def _pose_now(self, now):
        if self.poses and now - self.poses[-1][0] <= self.p['unseen_s']:
            return self.poses[-1][1:]
        return None

    def _pose_at(self, t):
        """영상 시각 t 의 로봇 자세 (x, y, yaw). 최근 odom 이 없으면 None."""
        if not self.poses or t is None or t - self.poses[-1][0] > self.p['unseen_s']:
            return None
        for p in reversed(self.poses):
            if p[0] <= t:
                return p[1:]
        p = self.poses[0]
        return p[1:] if p[0] - t <= self.p['unseen_s'] else None

    def _range(self, d):
        """(거리 m, 라이다 여부). 라이다 거리가 없으면 박스 높이로 어림한다."""
        if d.dist_m is not None:
            return d.dist_m, True
        return box_dist(d.box[3], self.p['box_dist_k'], self.p['box_dist_c']), False

    def _world(self, d, t):
        pose = self._pose_at(t)
        r, _ = self._range(d)
        if pose is None or r is None:
            return None
        x, y, yaw = pose
        a = yaw + self._bearing(d.box)
        return x + r * math.cos(a), y + r * math.sin(a)

    def _near(self, pts, x, y):
        return any(math.hypot(x - px, y - py) <= self.p['reject_radius_m'] for px, py in pts)

    def _odom_jump(self, now):
        """odom 이 갑자기 튀면(재시작 등) 저장한 바닥 좌표를 모두 버린다. 탈락 번호는 유지한다."""
        self.poses.clear()
        self.spots, self.rejected_xy, self.prior_xy = [], [], []
        if self.person is not None:
            self.person.xy = None
        self.log.append((now, self.state, self.state, 'odom jump: positions cleared'))
        if self.state in (SURVEY, SEEK):
            self._start_survey(now, 'odom jump')

    def _to_legacy(self, now, why):
        self.legacy = True
        self._go(SELECT, now, why + ' -> direction mode')

    # ------------------------------------------------ SURVEY: 제자리 360° 둘러보기
    def _start_survey(self, now, why=''):
        self.surveys += 1
        self.spots = []
        self.sv = Survey(now, t_look=now)
        self._go(SURVEY, now, why or f'survey {self.surveys}')

    def _add_obs(self, d, t):
        r, lidar = self._range(d)
        if r is None or r > self.p['survey_max_m']:
            return
        xy = self._world(d, t)
        if xy is None:
            return
        g = self.p['person_group_m']
        near = [(math.hypot(xy[0] - s.x, xy[1] - s.y), s) for s in self.spots]
        near = [n for n in near if n[0] <= g]
        if near:
            min(near, key=lambda n: n[0])[1].pts.append((xy[0], xy[1], lidar))
        else:
            self.spots.append(Spot([(xy[0], xy[1], lidar)]))

    def _survey_tick(self, now, turned, has_yaw):
        sv, step = self.sv, self.p['survey_step_rad']
        if now - sv.t0 > self.p['scan_max_s']:
            self._end_survey(now, 'survey time over')
            return 0.0
        if sv.looking:
            if sv.frames >= self.p['survey_look_frames'] or now - sv.t_look > self.p['survey_look_max_s']:
                if sv.turned + step >= self.p['scan_rad'] - step / 2:
                    self._end_survey(now)
                else:
                    sv.looking, sv.goal = False, sv.turned + step
            return 0.0
        if has_yaw:
            sv.turned += turned
        left = sv.goal - sv.turned
        if left <= self.p['seek_tol_rad'] / 2:
            sv.looking, sv.t_look, sv.frames = True, now, 0
            return 0.0
        if not has_yaw:
            if now - (self._yaw_t or sv.t0) > self.p['odom_wait_s']:
                self._end_survey(now, 'odom lost')
            return 0.0
        if self.t_frame is None or now - self.t_frame > self.p['unseen_s']:
            return 0.0
        # 다음 목표는 실제 누적 회전량 기준이라 조금 더 돌아도 괜찮으므로 감속 없이 돈다.
        return self.p['scan_ang_vel']

    def _end_survey(self, now, why='survey done'):
        spots = list(self.spots)
        merged = True
        while merged:                          # 둘러보는 동안 따로 생긴 같은 사람 묶음을 합친다
            merged = False
            for i, a in enumerate(spots):
                for b in spots[i + 1:]:
                    if math.hypot(a.x - b.x, a.y - b.y) <= self.p['person_group_m']:
                        a.pts.extend(b.pts)
                        spots.remove(b)
                        merged = True
                        break
                if merged:
                    break
        self.spots = [s for s in spots if len(s.pts) >= self.p['survey_min_hits']]
        self._next_target(now, f'{why}, {len(self.spots)} people')

    # ------------------------------------------------ SEEK: 다음 사람 방향으로 돌아 ±30° 안에서 찾기
    def _next_target(self, now, why):
        """현재 위치에서 가장 가까운 남은 사람을 고른다. 박스로만 잰 사람, 이전 호출 탈락 위치는 뒤로 미룬다."""
        pose = self._pose_now(now)
        if pose is None:
            self._to_legacy(now, why + ', no odom')
            return
        x, y, _ = pose
        cands = [s for s in self.spots if not s.state and not self._near(self.rejected_xy, s.x, s.y)]
        if not cands:
            self._finish_empty(now, why + ', nobody left')
            return

        def key(s):
            return 2 * self._near(self.prior_xy, s.x, s.y) + (not s.lidar), math.hypot(s.x - x, s.y - y)

        s = min(cands, key=key)
        th, r = math.atan2(s.y - y, s.x - x), self.p['seek_rad']
        self.seek = Seek(s, [th, th + r, th - r], now)
        self._go(SEEK, now, f'{why} -> {math.hypot(s.x - x, s.y - y):.2f} m')

    def _seek_tick(self, now):
        s = self.seek
        pose = self._pose_now(now)
        if pose is None:
            if now - (self._yaw_t or s.t0) > self.p['odom_wait_s']:
                self._to_legacy(now, 'odom lost')
            return 0.0
        if now - s.t0 > self.p['seek_max_s']:
            self._seek_failed(now)
            return 0.0
        err = wrap(s.goals[s.i] - pose[2])
        if abs(err) <= self.p['seek_tol_rad']:
            s.t_hold = now if s.t_hold is None else s.t_hold
            if now - s.t_hold >= self.p['seek_hold_s']:
                s.i, s.t_hold = s.i + 1, None
                if s.i >= len(s.goals):
                    self._seek_failed(now)
            return 0.0
        s.t_hold = None
        if self.t_frame is None or now - self.t_frame > self.p['unseen_s']:
            return 0.0
        w = self.p['turn_gain'] * err
        return math.copysign(min(self.p['scan_ang_vel'], max(0.15, abs(w))), w)

    def _seek_match(self, dets, t):
        pose = self._pose_at(t)
        if pose is None:
            return None
        x, y, yaw = pose
        sp = self.seek.spot
        th, r0 = math.atan2(sp.y - y, sp.x - x), math.hypot(sp.x - x, sp.y - y)
        best = None
        for d in self._allowed(dets, t):
            r, _ = self._range(d)
            a = yaw + self._bearing(d.box)
            if r is None or abs(r - r0) > self.p['seek_dist_gate_m'] or abs(wrap(a - th)) > self.p['seek_rad']:
                continue
            e = math.hypot(x + r * math.cos(a) - sp.x, y + r * math.sin(a) - sp.y)
            if best is None or e < best[0]:
                best = (e, d)
        return best[1] if best else None

    def _seek_failed(self, now):
        if self.orb is not None:               # 돌고 난 자리에서 그 사람을 다시 못 찾으면 그 사람은 탈락
            self._reject(now, 'not found after orbit')
            return
        self.seek.spot.state = 'missed'
        if self.surveys < self.p['survey_max']:
            self._start_survey(now, 'seek failed, survey again')
        else:
            self._next_target(now, 'seek failed')

    # ------------------------------------------------ ORBIT: 마커가 안 보이는 사람 주위를 90° -> 180° 돌아 다시 찍기
    def _start_orbit(self, now, why):
        """돌 수 있으면 ORBIT 로 들어가고 True. 설정이 꺼졌거나 odom·사람 좌표가 없으면 False (바로 탈락)."""
        q = self.person
        pose = self._pose_now(now)
        if not self.p['orbit_enabled'] or self.legacy or pose is None or q.xy is None or not self.p['orbit_stages_rad']:
            return False
        cx, cy = q.xy
        r = q.last_dist if q.last_dist is not None else math.hypot(cx - pose[0], cy - pose[1])
        r = min(max(r, self.p['orbit_min_r_m']), self.p['orbit_max_r_m'])
        self.orb = Orbit(cx, cy, r, sorted(float(a) for a in self.p['orbit_stages_rad']), now)
        self._go(ORBIT, now, f'{why}, plan r={r:.2f} m')
        return True

    def _orbit_next(self, now, why):
        o = self.orb
        if self.person.xy is not None:         # 돌고 나서 다시 잰 사람 좌표로 중심을 고친다
            o.cx, o.cy = self.person.xy
        o.i, o.t0, o.phi, o.checked = o.i + 1, now, None, False
        self._go(ORBIT, now, f'{why}, next {math.degrees(o.stages[o.i]):.0f} deg')

    def _orbit_abort(self, now, why):
        self._reject(now, 'NOT_FOUND, no orbit: ' + why)
        return 0.0, 0.0

    def _scan_pts(self, now):
        """최근 라이다 점들 [(방위각, 거리)] (로봇 기준). 오래됐으면 None."""
        sc = self.scan
        if sc is None or now - sc[0] > self.p['unseen_s']:
            return None
        return list(zip(sc[1], sc[2]))

    def _arc_gap(self, pose, pts, direction):
        """지금 자리에서 이번 단계 자리까지의 원호 경로와 라이다 점 사이의 최소 거리 (m). 사람 다리 주변 점은 뺀다.
        단계마다 따로 본다: 90° 까지만 비어 있으면 90° 는 돌아서 찍고, 180° 로 가기 전에 남은 길을 다시 본다."""
        o, (x, y, yaw) = self.orb, pose
        phi0 = math.atan2(y - o.cy, x - o.cx)
        world = [(x + d * math.cos(yaw + b), y + d * math.sin(yaw + b)) for b, d in pts]
        world = [p for p in world if math.hypot(p[0] - o.cx, p[1] - o.cy) > self.p['orbit_person_m']]
        end, step, gap = o.stages[o.i] - o.done, math.radians(10), math.inf
        a = step
        while a <= end + 1e-6:
            ax = o.cx + o.r * math.cos(phi0 + direction * a)
            ay = o.cy + o.r * math.sin(phi0 + direction * a)
            for px, py in world:
                gap = min(gap, math.hypot(px - ax, py - ay))
            a += step
        return gap

    def _orbit_tick(self, now):
        o = self.orb
        pose = self._pose_now(now)
        if pose is None:
            if now - (self._yaw_t or o.t0) > self.p['odom_wait_s']:
                return self._orbit_abort(now, 'odom lost')
            return 0.0, 0.0
        if now - o.t0 > self.p['orbit_max_s']:
            return self._orbit_abort(now, 'time over')
        pts = self._scan_pts(now)
        if not o.checked:                      # 이번 단계 길 확인. 첫 단계면 라이다로 더 비어 있는 쪽을 고른다
            if pts is None:
                if now - o.t0 > self.p['orbit_plan_wait_s']:
                    return self._orbit_abort(now, 'no lidar')
                return 0.0, 0.0
            dirs = (1, -1) if o.direction == 0 else (o.direction,)
            gaps = {d: self._arc_gap(pose, pts, d) for d in dirs}
            best = max(dirs, key=lambda d: gaps[d])
            deg = math.degrees(o.stages[o.i])
            if gaps[best] < self.p['orbit_path_clear_m']:
                return self._orbit_abort(now, f'path to {deg:.0f} deg blocked (gap {min(gaps[best], 9.99):.2f} m)')
            o.direction, o.checked = best, True
            self.log.append((now, ORBIT, ORBIT, f'to {deg:.0f} deg, direction {"+" if best > 0 else "-"}, '
                                                f'gap {min(gaps[best], 9.99):.2f} m'))
        x, y, yaw = pose
        phi, rr = math.atan2(y - o.cy, x - o.cx), math.hypot(x - o.cx, y - o.cy)
        if o.phi is not None:
            o.done += o.direction * wrap(phi - o.phi)
        o.phi = phi
        if o.done >= o.stages[o.i] - self.p['seek_tol_rad'] / 2:
            th, sr = math.atan2(o.cy - y, o.cx - x), self.p['seek_rad']
            self.seek = Seek(Spot([(o.cx, o.cy, True)]), [th, th + sr, th - sr], now)
            self._go(SEEK, now, f'orbit {math.degrees(o.done):.0f} deg done')
            return 0.0, 0.0
        corr = min(max(self.p['orbit_radial_gain'] * (rr - o.r), -0.6), 0.6)
        err = wrap(phi + o.direction * (math.pi / 2 + corr) - yaw)
        if abs(err) > self.p['orbit_turn_first_rad']:     # 먼저 제자리에서 돌아 원의 접선 방향을 본다
            w = self.p['turn_gain'] * err
            return 0.0, math.copysign(min(self.p['scan_ang_vel'], max(0.15, abs(w))), w)
        if pts is None:                        # 라이다가 끊기면 전진하지 않는다
            return 0.0, 0.0
        half = self.p['orbit_front_rad']
        if any(abs(b) <= half and d < self.p['orbit_clear_m'] for b, d in pts):
            return self._orbit_abort(now, 'obstacle ahead')
        v = self.p['orbit_vel']
        return v, o.direction * v / o.r + self.p['turn_gain'] * err
