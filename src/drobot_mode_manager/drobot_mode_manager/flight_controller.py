"""물리 비행의 위치 제어 — ROS 도 Gazebo 도 모른다 (documents/FLIGHT_SIM_PLAN.md F-2).

무엇을 하나
    가상 로터(drobot_description/urdf/rotors.xacro)는 Gazebo 내장 속도 제어기
    MulticopterVelocityControl 로 난다. 그 제어기는 '속도' 만 맞추고 적분항이 없다.
    여기가 바깥 루프다 — 실제 자세(/odom)를 보고 속도 명령을 낸다.

        기준 궤적   flight_profile 의 경로(공중 경유점) 위를 사다리꼴 속도로 — "t 초에 있을 자리"
        수평·수직   PI + 기준 궤적 속도 feedforward + 속도 오차 감쇠(kd), 속도 제한
        요          각도 P -> yaw rate (이륙 방향 유지, 착륙 전에 landing_yaw 로)

단계
    TAKEOFF   이륙점에서 현재 높이 -> seg.altitude (takeoff_time 동안 기준을 올린다)
    CRUISE    공중 경유점을 따라 착륙점 위까지 (사다리꼴 속도, _cruise_profile)
    SETTLE    착륙점 위 호버. 수평 오차·속도가 작아지고 착륙 방향을 보면 내려간다
    DESCEND   수평은 붙잡고 내려간다. 바닥 근처에서는 느리게
    DONE      착지 확인 — 하강 명령 중인데 더 안 내려간다 (|vz| 작음, 높이 변화 없음)
    ABORT     추종 오차·기울기·시간 초과 -> 그 자리에서 수직 하강 -> 착지하면 실패로 끝

왜 착지를 '높이' 로 판정하지 않나
    flight_altitude 는 map 의 절대 높이다 (플래너 airOkAt: 지형 + 여유 <= z).
    그런데 바닥 높이는 자세마다 다르다 — 드론 자세(팔 편)에서는 base_footprint 가
    바닥에서도 z -0.11 이다. 착륙점이 상자 윗면일 수도 있다. 그래서 '내려가라고 했는데
    안 내려간다' 로 본다.

모터는 착지 확인 뒤에만 끈다. 공중에서 끄면 그대로 떨어진다 (2026-11-29 시험).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from drobot_mode_manager.flight_profile import FlightSegment, _along

TAKEOFF, CRUISE, SETTLE, DESCEND, DONE, ABORT = (
    "TAKEOFF", "CRUISE", "SETTLE", "DESCEND", "DONE", "ABORT")


@dataclass
class State:
    """실제 상태 (map 프레임). 속도도 map 프레임이다."""
    t: float
    x: float
    y: float
    z: float
    yaw: float
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    tilt: float = 0.0          # rad, roll·pitch 중 큰 쪽


@dataclass
class Command:
    """몸체 프레임 속도 명령 (gz MulticopterVelocityControl 이 받는 그대로)."""
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    yaw_rate: float = 0.0
    enable: bool = True


@dataclass
class Gains:
    kp_xy: float = 1.2         # 1/s
    ki_xy: float = 0.4         # 1/s²
    kp_z: float = 1.5
    ki_z: float = 0.4
    kd_xy: float = 0.3         # 기준 속도와 실제 속도 차이 — 기체 응답 지연을 메운다
    kd_z: float = 0.3
    kp_yaw: float = 1.5
    i_limit: float = 0.3       # m/s — 적분항이 낼 수 있는 최대 속도
    i_zone: float = 0.4        # m — 오차가 이보다 작을 때만 적분한다 (아래 _Axis 주석)
    v_xy_max: float = 1.0      # m/s
    v_z_max: float = 0.6
    yaw_rate_max: float = 1.0  # rad/s


@dataclass
class Limits:
    settle_pos: float = 0.10       # m — 착륙점 위 이 안에 들어야 내려간다
    settle_speed: float = 0.10     # m/s
    settle_yaw: float = 0.15       # rad
    settle_hold: float = 0.5       # s — 위 조건이 이만큼 이어지면
    settle_timeout: float = 8.0    # s — 넘으면 경고하고 그냥 내려간다
    cruise_accel: float = 0.3      # m/s² — 순항 가감속 (_cruise_profile)
    descend_speed: float = 0.3     # m/s
    descend_slow: float = 0.15     # m/s — 이륙 높이 + slow_zone 아래에서
    slow_zone: float = 0.3         # m
    touchdown_vz: float = 0.05     # m/s
    touchdown_hold: float = 0.5    # s
    max_track_err: float = 0.6     # m — 순항 중 기준에서 이만큼 벗어나면 중단
    max_tilt: float = math.radians(30.0)
    time_margin: float = 20.0      # s — 계획 시간 + 이만큼 넘으면 중단


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


@dataclass
class _Axis:
    """한 축의 PI — 적분 상한과 적분 구역(anti-windup)이 있다.

    적분항이 할 일은 gz 제어기의 정상상태 드리프트(일정한 외란)를 없애는 것뿐이다.
    2026-11-29 nogap 시뮬: 순항 중 경로를 따라 0.3 m 뒤처진 것까지 쌓았다가, 기준이 멈춘
    뒤에도 밀어내 착륙점을 0.33 m 지나쳤고, 이륙 때는 0.80 m 목표를 0.93 m 까지 넘었다.
    그래서
      - 적분할 오차를 따로 받는다 (ierr). 순항 중에는 경로 옆 성분만 넘긴다 (_track).
      - 오차가 i_zone 보다 클 때(큰 기동 중)는 쌓지 않는다.
    """
    kp: float
    ki: float
    i_limit: float
    i_zone: float = 0.15
    i: float = 0.0

    def step(self, err: float, dt: float, integrate: bool, ierr: float | None = None) -> float:
        ie = err if ierr is None else ierr
        if integrate and self.ki > 0.0 and abs(err) < self.i_zone:
            self.i = _clamp(self.i + self.ki * ie * dt, self.i_limit)
        return self.kp * err + self.i


class FlightController:
    """한 비행 구간의 위치 제어기. step(state) 를 주기적으로 부른다."""

    def __init__(self, seg: FlightSegment, start: State,
                 gains: Gains | None = None, limits: Limits | None = None):
        self.seg = seg
        self.g = gains or Gains()
        self.lim = limits or Limits()
        self.t0 = start.t
        self.z0 = start.z                       # 이륙 전 높이 (드론 자세 바닥 ≈ -0.11)
        self.phase = TAKEOFF
        self.reason = ""                        # ABORT 이유
        self.notes: list[str] = []              # 단계 전환 기록 (로그·테스트용)
        self.ok: bool | None = None             # DONE 에서 True, ABORT 끝에서 False
        g = self.g
        self.ax = _Axis(g.kp_xy, g.ki_xy, g.i_limit, g.i_zone)
        self.ay = _Axis(g.kp_xy, g.ki_xy, g.i_limit, g.i_zone)
        self.az = _Axis(g.kp_z, g.ki_z, g.i_limit, g.i_zone)
        self._hold_since: float | None = None   # SETTLE·착지 판정 유지 시작 시각
        self._phase_t = start.t
        self._last_t = start.t
        self._hold_xy = (start.x, start.y)      # ABORT 때 붙잡을 자리
        self.max_err = 0.0                      # 순항 중 최대 추종 오차 (기록용)
        self.max_cross = 0.0                    # 그중 경로 옆으로 벗어난 양
        self.max_cross_at = (0.0, start.x, start.y)
        self.max_along = 0.0                    # 경로를 따라 뒤처진 양
        self.ref_dir: tuple[float, float] | None = None   # 순항 기준점에서 경로 방향

    # ---------- 기준 ----------
    def _cruise_profile(self) -> tuple[float, float, float]:
        """순항의 사다리꼴 속도 — (가속 시간, 등속 시간, 최고 속도).

        flight_profile 은 순항을 등속으로 둔다 (속도가 0 -> 0.5 m/s 로 뚝 바뀐다).
        기체는 응답이 늦어 끝에서 기준이 멈춰도 밀려 나간다 — 가짜 동역학(지연 0.5 s)에서
        착륙점을 0.15 m 지나쳤다. 그래서 cruise_accel 로 가감속한다. 거리·착륙점은 같고
        순항 시간만 v/a (0.5 / 0.3 ≈ 1.7 s) 늘어난다.
        """
        d, v, a = self.seg.distance, self.seg.speed, self.lim.cruise_accel
        if d <= 1e-6 or v <= 1e-6:
            return 0.0, 0.0, 0.0
        if a <= 0.0:
            return 0.0, d / v, v
        if d < v * v / a:                       # 최고 속도에 못 닿는다 (삼각형)
            v = math.sqrt(d * a)
            return v / a, 0.0, v
        return v / a, d / v - v / a, v

    @property
    def cruise_duration(self) -> float:
        ta, tc, _ = self._cruise_profile()
        return 2 * ta + tc

    @property
    def t_cruise_end(self) -> float:
        return self.seg.takeoff_time + self.cruise_duration

    def _cruise_progress(self, tc_: float) -> tuple[float, float]:
        """순항 시작 후 tc_ 초에 경로를 따라 간 거리와 그때 속력."""
        ta, tc, v = self._cruise_profile()
        a = v / ta if ta > 1e-9 else 0.0
        if tc_ <= 0.0:
            return 0.0, 0.0
        if tc_ < ta:
            return 0.5 * a * tc_ * tc_, a * tc_
        d1 = 0.5 * a * ta * ta
        if tc_ < ta + tc:
            return d1 + v * (tc_ - ta), v
        t3 = min(tc_ - ta - tc, ta)
        return d1 + v * tc + v * t3 - 0.5 * a * t3 * t3, max(0.0, v - a * t3)

    def reference(self, tau: float) -> tuple[float, float, float, float, float, float, float]:
        """구간 시작 후 tau 초의 (x, y, z, vx, vy, vz, yaw) 기준 (TAKEOFF·CRUISE)."""
        seg = self.seg
        tau = max(0.0, min(tau, self.t_cruise_end))
        if tau < seg.takeoff_time:
            # smoothstep — 시작과 끝에서 상승 속도가 0 이다. 직선으로 올리면 끝에서 기준 속도가
            # 뚝 끊겨 목표 고도를 넘었다 (0.80 m 목표에 0.89~0.93 m, nogap 시뮬).
            T = seg.takeoff_time
            u = tau / T if T > 1e-6 else 1.0
            h = seg.altitude - self.z0
            z = self.z0 + h * (3 * u * u - 2 * u ** 3)
            vz = h * 6 * u * (1 - u) / T if T > 1e-6 else 0.0
            return seg.x0, seg.y0, z, 0.0, 0.0, vz, seg.yaw
        dist, speed = self._cruise_progress(tau - seg.takeoff_time)
        route = seg.route
        x, y = _along(route, min(dist, seg.distance))
        # 진행 방향 — 조금 앞의 점으로 (경유점 꺾임에서도 매끈하게)
        nx, ny = _along(route, min(dist + 0.05, seg.distance))
        dx, dy = nx - x, ny - y
        n = math.hypot(dx, dy)
        if n < 1e-9:                             # 경로 끝 — 마지막 구간의 방향을 쓴다
            (px, py), (qx, qy) = route[-2], route[-1]
            dx, dy, n = qx - px, qy - py, math.hypot(qx - px, qy - py)
        self.ref_dir = (dx / n, dy / n) if n > 1e-9 else None
        vx, vy = (speed * dx / n, speed * dy / n) if n > 1e-9 else (0.0, 0.0)
        return x, y, seg.altitude, vx, vy, 0.0, seg.yaw

    # ---------- 한 주기 ----------
    def step(self, s: State) -> Command:
        dt = max(1e-3, min(0.2, s.t - self._last_t))
        self._last_t = s.t
        tau = s.t - self.t0
        seg, lim = self.seg, self.lim

        if self.phase in (DONE,) or (self.phase == ABORT and self.ok is not None):
            return Command(enable=False)

        # 안전 검사 — 착지 판정 중이 아니면
        if self.phase not in (ABORT,):
            if s.tilt > lim.max_tilt:
                self._abort(s, f"기울기 {math.degrees(s.tilt):.0f}° > {math.degrees(lim.max_tilt):.0f}°")
            elif tau > self.t_cruise_end + lim.settle_timeout + 15.0 + lim.time_margin:
                self._abort(s, f"시간 초과 ({tau:.0f} s)")

        if self.phase in (TAKEOFF, CRUISE):
            if self.phase == TAKEOFF and tau >= seg.takeoff_time:
                self._enter(CRUISE, s)
            if self.phase == CRUISE and tau >= self.t_cruise_end:
                self._enter(SETTLE, s)

        if self.phase in (TAKEOFF, CRUISE):
            rx, ry, rz, fvx, fvy, fvz, ryaw = self.reference(tau)
            ex, ey = rx - s.x, ry - s.y
            err = math.hypot(ex, ey)
            # 경로 방향으로 뒤처진 양(along)과 옆으로 벗어난 양(cross)을 나눈다.
            # 벽·장애물과의 거리에 걸리는 것은 cross 다 — 시간 기준 궤적이라 조금만 늦어도
            # along 이 커지는데, 그건 경로 위에 있으니 위험하지 않다.
            # 방향은 경로 모양에서 (ref_dir) — 속도에서 구하면 순항 끝(속도 0)에 무너져
            # 앞으로 지나친 양이 전부 '옆' 으로 잡혔다.
            d = self.ref_dir if self.phase == CRUISE else None
            if d is not None:
                along, cross = ex * d[0] + ey * d[1], abs(ex * d[1] - ey * d[0])
            else:
                along, cross = 0.0, err
            if self.phase == CRUISE:
                if err > self.max_err:
                    self.max_err = err
                if cross > self.max_cross:
                    self.max_cross = cross
                    self.max_cross_at = (tau, s.x, s.y)
                self.max_along = max(self.max_along, along)
                if cross > lim.max_track_err:
                    self._abort(s, f"추종 오차(옆) {cross:.2f} m > {lim.max_track_err} m")
                elif err > 2 * lim.max_track_err:
                    self._abort(s, f"추종 오차 {err:.2f} m > {2 * lim.max_track_err} m")
            if self.phase in (TAKEOFF, CRUISE):
                return self._track(s, dt, rx, ry, rz, fvx, fvy, ryaw, fvz=fvz)

        if self.phase == SETTLE:
            yaw_t = seg.final_yaw
            e = math.hypot(seg.x1 - s.x, seg.y1 - s.y)
            v = math.hypot(s.vx, s.vy)
            ok = (e < lim.settle_pos and v < lim.settle_speed
                  and abs(wrap(yaw_t - s.yaw)) < lim.settle_yaw)
            if ok:
                self._hold_since = s.t if self._hold_since is None else self._hold_since
                if s.t - self._hold_since >= lim.settle_hold:
                    self._enter(DESCEND, s)
            else:
                self._hold_since = None
                if s.t - self._phase_t > lim.settle_timeout:
                    self.notes.append(f"SETTLE 시간 초과 — 오차 {e:.2f} m 로 내려간다")
                    self._enter(DESCEND, s)
            if self.phase == SETTLE:
                return self._track(s, dt, seg.x1, seg.y1, seg.altitude, 0.0, 0.0, yaw_t)

        if self.phase in (DESCEND, ABORT):
            hx, hy = (seg.x1, seg.y1) if self.phase == DESCEND else self._hold_xy
            yaw_t = seg.final_yaw if self.phase == DESCEND else s.yaw
            slow = s.z < self.z0 + lim.slow_zone
            vz_cmd = -(lim.descend_slow if slow else lim.descend_speed)
            cmd = self._track(s, dt, hx, hy, None, 0.0, 0.0, yaw_t, vz_override=vz_cmd)
            # 착지: 내려가라고 했는데 안 내려간다
            if abs(s.vz) < lim.touchdown_vz and s.t - self._phase_t > 1.0:
                self._hold_since = s.t if self._hold_since is None else self._hold_since
                if s.t - self._hold_since >= lim.touchdown_hold:
                    if self.phase == DESCEND:
                        self._enter(DONE, s)
                        self.ok = True
                    else:
                        self.ok = False
                        self.notes.append("ABORT 착지")
                    return Command(enable=False)
            else:
                self._hold_since = None
            return cmd

        return Command(enable=False)

    # ---------- 내부 ----------
    def _track(self, s: State, dt: float, rx: float, ry: float, rz: float | None,
               fvx: float, fvy: float, ryaw: float, vz_override: float | None = None,
               fvz: float = 0.0) -> Command:
        g = self.g
        airborne = s.z > self.z0 + 0.10          # 바닥에서는 적분하지 않는다 (windup)
        ex, ey = rx - s.x, ry - s.y
        d = self.ref_dir if self.phase == CRUISE else None
        if d is not None:                         # 순항 중: 경로 옆 성분만 적분한다
            ux, uy = d
            a = ex * ux + ey * uy
            iex, iey = ex - a * ux, ey - a * uy
        else:
            iex, iey = ex, ey
        vx = fvx + self.ax.step(ex, dt, airborne, iex) + g.kd_xy * (fvx - s.vx)
        vy = fvy + self.ay.step(ey, dt, airborne, iey) + g.kd_xy * (fvy - s.vy)
        n = math.hypot(vx, vy)
        if n > g.v_xy_max:
            vx, vy = vx * g.v_xy_max / n, vy * g.v_xy_max / n
        if vz_override is None:
            # 기준 고도가 움직이는 동안(이륙)은 적분하지 않는다 — 뒤처짐을 쌓았다가 이륙이 끝난 뒤
            # 고도를 넘겼다 (0.80 m 목표에 0.94 m). 수평의 '순항 중 옆 성분만' 과 같은 이유다.
            vz = _clamp(fvz + self.az.step(rz - s.z, dt, airborne and abs(fvz) < 1e-6)
                        + g.kd_z * (fvz - s.vz), g.v_z_max)
        else:
            vz = vz_override
        yr = _clamp(g.kp_yaw * wrap(ryaw - s.yaw), g.yaw_rate_max)
        c, sn = math.cos(s.yaw), math.sin(s.yaw)
        return Command(vx=c * vx + sn * vy, vy=-sn * vx + c * vy, vz=vz, yaw_rate=yr)

    def _enter(self, phase: str, s: State):
        self.notes.append(f"{self.phase} -> {phase} (t={s.t - self.t0:.1f} s, "
                          f"({s.x:.2f}, {s.y:.2f}, {s.z:.2f}))")
        self.phase = phase
        self._phase_t = s.t
        self._hold_since = None

    def _abort(self, s: State, why: str):
        self.reason = why
        self._hold_xy = (s.x, s.y)
        self._enter(ABORT, s)
