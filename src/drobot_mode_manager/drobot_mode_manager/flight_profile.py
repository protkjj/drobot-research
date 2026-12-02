"""비행 구간의 시간·자세 프로파일 — ROS 도 Gazebo 도 모른다.

무엇을 계산하나
    이륙점과 착륙점, 목표 고도가 주어지면 "언제 어디에 있어야 하는가"를 낸다.
        1) 이륙  제자리에서 고도 alt 까지        takeoff_time 초
        2) 순항  고도를 유지한 채 수평 이동      거리 / speed 초
        3) 착륙  제자리에서 지면까지             landing_time 초

왜 떼어냈나
    백엔드(Gazebo / PX4)가 달라져도 "언제 어디" 는 같다. 섞어두면
    백엔드를 바꿀 때마다 타이밍을 다시 검증해야 한다.
    그리고 이렇게 두면 시뮬 없이 맥북에서 검산된다.

주의 — 이것은 비행 역학이 아니다
    가속·바람·추력 한계를 전혀 모형화하지 않은 등속 보간이다.
    "로봇을 이 시각에 이 자리에 놓는다" 는 운동학 재생이다.
    에너지 수치는 여기서 나오지 않고 energy_params 의 모델에서 나온다.
    실제 비행 역학이 필요해지면 PX4 백엔드로 가야 한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    """프로파일 위의 한 점. t 는 구간 시작으로부터의 초."""
    t: float
    x: float
    y: float
    z: float
    yaw: float

    @property
    def quat_zw(self) -> tuple[float, float]:
        """yaw 만 있는 쿼터니언의 (z, w). x=y=0 이다."""
        return math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0)


@dataclass(frozen=True)
class FlightSegment:
    """한 비행 구간의 입력.

    waypoints — (x0, y0) 와 (x1, y1) 사이 공중 경유점. 비어 있으면 직선.
        2026-11-29 hard_corridor: 플래너의 공중 경로는 문을 지나 벽 모서리를 돌아가는데,
        이착륙점만 직선으로 이으면 그 직선이 3 m 벽 모서리를 지났다 (air_route_from_path).
    landing_yaw — 착륙할 때 볼 방향. None 이면 yaw 그대로. 이륙 때 방향 그대로 내려앉아
        착륙 직후 크게 돌거나, 상자 쪽을 보고 구석에 갇혔다.
    """
    x0: float
    y0: float
    x1: float
    y1: float
    altitude: float
    yaw: float = 0.0
    takeoff_time: float = 5.0
    landing_time: float = 4.0
    speed: float = 0.5           # m/s, 수평 순항
    waypoints: tuple = ()
    landing_yaw: float | None = None

    @property
    def route(self) -> list[tuple[float, float]]:
        return [(self.x0, self.y0), *self.waypoints, (self.x1, self.y1)]

    @property
    def distance(self) -> float:
        r = self.route
        return sum(math.dist(a, b) for a, b in zip(r, r[1:]))

    @property
    def final_yaw(self) -> float:
        return self.yaw if self.landing_yaw is None else self.landing_yaw

    @property
    def cruise_time(self) -> float:
        # speed 가 0 이면 영원히 안 끝난다. 설정 실수를 여기서 막는다.
        return self.distance / self.speed if self.speed > 1e-6 else 0.0

    @property
    def total_time(self) -> float:
        return self.takeoff_time + self.cruise_time + self.landing_time


def _along(route: list[tuple[float, float]], d: float) -> tuple[float, float]:
    """경로를 따라 d 만큼 간 자리."""
    for a, b in zip(route, route[1:]):
        seg = math.dist(a, b)
        if d <= seg or b == route[-1]:
            f = d / seg if seg > 1e-9 else 1.0
            f = max(0.0, min(f, 1.0))
            return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
        d -= seg
    return route[-1]


def pose_at(seg: FlightSegment, t: float) -> Pose:
    """구간 시작 후 t 초일 때 있어야 할 자리.

    t 가 범위를 벗어나면 양 끝으로 잘라낸다 — 호출자가 시계를 조금
    넘기더라도 엉뚱한 외삽이 나오지 않게.
    """
    t = max(0.0, min(t, seg.total_time))
    t_up, t_cr = seg.takeoff_time, seg.cruise_time

    if t <= t_up:                                   # 1) 이륙
        f = t / t_up if t_up > 1e-6 else 1.0
        return Pose(t, seg.x0, seg.y0, seg.altitude * f, seg.yaw)

    if t <= t_up + t_cr:                            # 2) 순항 — 경유점을 따라
        f = (t - t_up) / t_cr if t_cr > 1e-6 else 1.0
        x, y = _along(seg.route, f * seg.distance)
        return Pose(t, x, y, seg.altitude, seg.yaw)

    f = (t - t_up - t_cr) / seg.landing_time if seg.landing_time > 1e-6 else 1.0
    return Pose(t, seg.x1, seg.y1, seg.altitude * (1.0 - f), seg.final_yaw)   # 3) 착륙


def join_route(waypoints, start_xy, max_ahead: float = 1.5, min_tol: float = 0.05) -> tuple:
    """실제로 선 자리(start_xy)에서 공중 경로에 합류할 곳부터의 경유점.

    왜 (2026-12-02): 로봇은 이륙점 반경 안에서 서므로 계획 이륙점에서 조금 떨어져 뜬다 (그날 배치들의
    비행 192 회: 중앙값 0.09 m, 최대 0.31 m). 복도를 따라 오다 서서 그 어긋남이 대개 비행 방향의 옆이다.
    경유점을 처음부터 따르면 공중에서 계획 이륙점으로 먼저 옆걸음했다가 돌아서 가고, 제어기가 그 옆걸음을
    조금 지나쳐 — 짧은 비행에서는 S 자로 보였다. 가까운 점(0.4 m 앞)에 합류하게 했더니 옆걸음은 없어졌지만
    합류하며 꺾을 때 6 cm 를 지나쳤다 (확인 실행). 그래서 곧게 갈 수 있는 데까지 멀리 겨냥한다.
    어떻게: 출발점을 경로에 투영한 자리에서 max_ahead 안의 경유점 가운데, 출발점에서 그 점까지의 직선이
    그 사이의 경유점 모두로부터 tol 안에 있는 가장 먼 점을 고르고, 그 점부터 남긴다. tol = 출발점이 경로에서
    떨어진 거리 (적어도 min_tol). 그래서 질러 가는 직선은 경로에서 많아야 '이미 어긋난 만큼' 만 벗어난다 —
    경로가 꺾이는 곳에서는 그 앞에서 멈춘다. 짧은 비행(경로가 곧은 1~1.5 m)은 선 자리에서 착륙점까지 곧장 간다.
    """
    pts = [tuple(p) for p in waypoints]
    if not pts:
        return ()
    cum = [0.0]
    for a, b in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.dist(a, b))
    best_d, best_s = math.dist(start_xy, pts[0]), 0.0
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        seg = cum[i + 1] - cum[i]
        f = 0.0
        if seg > 1e-9:
            f = ((start_xy[0] - a[0]) * (b[0] - a[0]) + (start_xy[1] - a[1]) * (b[1] - a[1])) / seg ** 2
            f = max(0.0, min(f, 1.0))
        d = math.dist(start_xy, (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
        if d < best_d - 1e-12:
            best_d, best_s = d, cum[i] + f * seg
    tol = max(best_d, min_tol)
    first = next((i for i, c in enumerate(cum) if c >= best_s - 1e-9), len(pts) - 1)
    keep = first
    for k in range(first, len(pts)):
        if cum[k] - best_s > max_ahead + 1e-9:
            break
        if all(_dist_to_segment(pts[j], start_xy, pts[k]) <= tol + 1e-9 for j in range(first, k + 1)):
            keep = k
        else:
            break
    return tuple(pts[keep:])


def _dist_to_segment(p, a, b) -> float:
    """점 p 에서 선분 ab 까지의 거리."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    f = 0.0 if n < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.dist(p, (a[0] + dx * f, a[1] + dy * f))


def air_route_from_path(poses, up_xy, down_xy, min_heading_dist: float = 0.3):
    """플래너 경로에서 이 비행의 공중 경유점과 착륙 방향을 뽑는다.

    poses: [(x, y, z), ...] — /plan 의 점. 공중 점은 z > 0 이다.
    up_xy, down_xy: 계획상의 이륙점·착륙점.
    돌려주는 것: (waypoints, landing_yaw) — 공중 구간을 못 찾으면 ((), None).
    """
    runs, cur = [], []
    for i, (_, _, z) in enumerate(poses):
        if z > 1e-3:
            cur.append(i)
        elif cur:
            runs.append(cur)
            cur = []
    if cur:
        runs.append(cur)
    if not runs:
        return (), None

    def score(run):
        a, b = poses[run[0]], poses[run[-1]]
        return math.dist(a[:2], up_xy) + math.dist(b[:2], down_xy)
    run = min(runs, key=score)
    if score(run) > 1.0:        # 다른 비행 구간이다
        return (), None
    waypoints = tuple((poses[i][0], poses[i][1]) for i in run)

    landing_yaw = None
    end = poses[run[-1]][:2]
    for x, y, z in poses[run[-1] + 1:]:
        if z > 1e-3:
            break
        if math.dist((x, y), end) >= min_heading_dist:
            landing_yaw = math.atan2(y - end[1], x - end[0])
            break
    return waypoints, landing_yaw


def sample(seg: FlightSegment, dt: float = 0.05) -> list[Pose]:
    """dt 간격으로 전 구간을 떠낸다 (animate 백엔드용)."""
    n = max(1, int(round(seg.total_time / dt)))
    poses = [pose_at(seg, i * dt) for i in range(n)]
    poses.append(pose_at(seg, seg.total_time))      # 끝점은 반드시 포함
    return poses


def landing_reset_pose(plan_xy, plan_yaw, measured, max_dist: float = 0.5):
    """착륙 뒤 위치추정(EKF)을 다시 잡을 자세 — (x, y, yaw, 출처).

    measured 는 재설정 시점의 /odom 측정 (x, y, yaw) 또는 None(없거나 낡음).
    계획 착륙점에서 max_dist 안이면 측정값을, 아니면 계획값을 쓴다.

    왜 측정값인가 — 2026-11-29 hard_corridor
        착륙 뒤 로버로 변신하며 팔이 펴질 때 몸체가 42.5° → 36.2° 로 돌았다.
        그런데 계획 방향(43°)으로 EKF 를 덮어써, 다시 켜진 카메라 점군이 6° 돌아간 채
        찍혀 마지막 방의 벽이 지도에 비스듬히 하나 더 생겼다.
    왜 거리 검사인가
        시뮬의 /odom 은 Gazebo 정답이라 착륙점과 같다. 실기체의 바퀴 odom 은 비행을
        모르니 이륙점에 그대로 있다 — 그때는 계획값이 낫다.
    """
    if measured is not None:
        mx, my, myaw = measured
        if math.hypot(mx - plan_xy[0], my - plan_xy[1]) <= max_dist:
            return mx, my, myaw, "측정"
    return plan_xy[0], plan_xy[1], plan_yaw, "계획"
