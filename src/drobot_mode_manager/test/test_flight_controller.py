#!/usr/bin/env python3
"""물리 비행 위치 제어기·백엔드 단위 테스트 — ROS 도 Gazebo 도 없이 돈다.

가짜 동역학: 몸체 속도 명령을 1차 지연(0.3 s)으로 따라가고, 일정한 외란 속도를 더한다.
외란은 F-1 시험에서 본 '적분항 없는 gz 제어기의 정상상태 드리프트' 를 흉내 낸다
(track-b 기준점에서 0.12~0.45 m/s 까지 봤다). 바닥은 z -0.11 (드론 자세 base_footprint).
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from drobot_mode_manager.backends import GzMulticopterBackend, make_backend  # noqa: E402
from drobot_mode_manager.flight_controller import (                         # noqa: E402
    ABORT, DONE, Command, FlightController, State)
from drobot_mode_manager.flight_profile import FlightSegment               # noqa: E402

GROUND = -0.11


class FakeLog:
    def __init__(self): self.lines = []
    def info(self, m): self.lines.append(("info", m))
    def warn(self, m): self.lines.append(("warn", m))
    def error(self, m): self.lines.append(("error", m))


class FakeDrone:
    """가상 로터 기체의 아주 단순한 모형."""

    def __init__(self, x, y, yaw=0.0, drift=(0.0, 0.0), tau=0.3, ground=GROUND):
        self.t, self.x, self.y, self.z, self.yaw = 0.0, x, y, ground, yaw
        self.vx = self.vy = self.vz = 0.0
        self.drift, self.tau, self.ground = drift, tau, ground
        self.enabled = False
        self.cmd = Command(enable=False)
        self.max_z = ground
        self.off_in_air = False         # 공중에서 모터를 껐나
        self.path = []

    # 주입할 함수들
    def get_state(self):
        return State(self.t, self.x, self.y, self.z, self.yaw, self.vx, self.vy, self.vz)

    def send(self, c: Command):
        self.cmd = c

    def set_enable(self, on: bool):
        if not on and self.z > self.ground + 0.05:
            self.off_in_air = True
        self.enabled = on

    def now(self):
        return self.t

    def wall_sleep(self, s):
        self.advance(s)

    def advance(self, dt):
        c = self.cmd if self.enabled else Command(enable=False)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        wx, wy = cy * c.vx - sy * c.vy, sy * c.vx + cy * c.vy   # 몸체 -> map
        a = min(1.0, dt / self.tau)
        if self.enabled:
            self.vx += (wx + self.drift[0] - self.vx) * a
            self.vy += (wy + self.drift[1] - self.vy) * a
            self.vz += (c.vz - self.vz) * a
            self.yaw += c.yaw_rate * dt
        else:                                       # 모터 꺼짐: 바닥이면 정지, 공중이면 떨어진다
            self.vx = self.vy = 0.0
            self.vz -= 9.81 * dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z += self.vz * dt
        if self.z <= self.ground:                   # 바닥에 닿음
            self.z, self.vz = self.ground, 0.0
            if not self.enabled or abs(self.vx) + abs(self.vy) < 1.0:
                self.vx *= 0.5
                self.vy *= 0.5
        self.t += dt
        self.max_z = max(self.max_z, self.z)
        self.path.append((self.t, self.x, self.y, self.z))


def _backend(d: FakeDrone) -> GzMulticopterBackend:
    return make_backend("gz_multicopter", get_state=d.get_state, send=d.send,
                        set_enable=d.set_enable, now=d.now, wall_sleep=d.wall_sleep)


SEG = FlightSegment(x0=2.0, y0=3.3, x1=2.0, y1=7.6, altitude=0.8, yaw=math.pi / 2,
                    takeoff_time=5.0, landing_time=4.0, speed=0.5)


def test_flies_and_lands_on_target_despite_drift():
    """외란 드리프트 0.3 m/s 가 있어도 착륙점 0.1 m 안에 내리고 성공을 돌려준다."""
    d = FakeDrone(2.0, 3.3, yaw=math.pi / 2, drift=(0.3, -0.1))
    log = FakeLog()
    assert _backend(d).execute(SEG, log, None) is True
    assert math.hypot(d.x - SEG.x1, d.y - SEG.y1) < 0.10
    assert abs(d.z - GROUND) < 1e-6
    assert not d.enabled and not d.off_in_air
    assert abs(d.max_z - SEG.altitude) < 0.1            # 계획 고도까지 갔다 (넘치지 않음)


def test_holds_altitude_reference_during_cruise():
    """순항 중 고도 오차 < 0.1 m, 수평 추종 오차 < 0.15 m (F-5 기준)."""
    d = FakeDrone(2.0, 3.3, yaw=math.pi / 2, drift=(0.2, 0.0))
    be = _backend(d)
    assert be.execute(SEG, FakeLog(), None)
    c = be.last
    cruise = [p for p in d.path if SEG.takeoff_time + 2 < p[0] < c.t_cruise_end]
    assert cruise and max(abs(p[3] - SEG.altitude) for p in cruise) < 0.1
    assert c.max_err < 0.15


def test_no_overshoot_at_cruise_end_or_climb():
    """순항 끝에 착륙점을 지나치지 않고, 이륙 때 고도를 넘지 않는다.

    2026-11-29 nogap 시뮬: 적분항이 순항 중 뒤처짐을 쌓아 착륙점을 0.33 m 지나쳤고,
    이륙 때 0.80 m 목표를 0.93 m 까지 넘었다. 응답 지연은 시뮬과 비슷하게 0.5 s.
    """
    d = FakeDrone(2.0, 3.3, yaw=math.pi / 2, tau=0.5)
    be = _backend(d)
    assert be.execute(SEG, FakeLog(), None)
    assert max(p[2] for p in d.path) < SEG.y1 + 0.15          # +y 로 날아간다 (예전 0.33 m)
    assert d.max_z < SEG.altitude + 0.08                      # 예전 0.13 m 넘침
    assert be.last.max_cross < 0.05


def test_follows_waypoints():
    """꺾인 공중 경로를 따라간다 — 직선으로 질러가지 않는다."""
    seg = FlightSegment(x0=1.0, y0=1.0, x1=3.0, y1=3.0, altitude=1.0, yaw=0.0,
                        waypoints=((1.0, 3.0),), speed=0.5)
    d = FakeDrone(1.0, 1.0)
    assert _backend(d).execute(seg, FakeLog(), None)
    # 경유점 (1, 3) 근처를 지났다
    assert min(math.hypot(x - 1.0, y - 3.0) for _, x, y, _ in d.path) < 0.15
    # 직선 경로의 중간 (2, 2) 근처는 지나지 않았다
    assert min(math.hypot(x - 2.0, y - 2.0) for _, x, y, _ in d.path) > 0.5


def test_turns_to_landing_yaw_before_descending():
    seg = FlightSegment(x0=0, y0=0, x1=2, y1=0, altitude=0.8, yaw=0.0, landing_yaw=math.pi / 2)
    d = FakeDrone(0.0, 0.0)
    be = _backend(d)
    assert be.execute(seg, FakeLog(), None)
    assert abs(math.atan2(math.sin(d.yaw - math.pi / 2), math.cos(d.yaw - math.pi / 2))) < 0.15


def test_lands_on_raised_surface():
    """착륙점이 바닥보다 높아도(상자 윗면) '안 내려간다' 로 착지를 판정한다."""
    d = FakeDrone(0.0, 0.0)
    be = _backend(d)
    seg = FlightSegment(x0=0, y0=0, x1=1.5, y1=0, altitude=1.2, yaw=0.0)

    real_advance = d.advance

    def advance(dt):
        d.ground = 0.5 if d.x > 1.0 else GROUND   # x > 1 은 0.5 m 높이 상자 윗면
        real_advance(dt)
    d.advance = advance
    assert be.execute(seg, FakeLog(), None)
    assert abs(d.z - 0.5) < 1e-6 and not d.off_in_air


def test_large_disturbance_aborts_and_lands_in_place():
    """따라갈 수 없을 만큼 밀리면 중단 — 그 자리에 내리고 실패. 공중에서 끄지 않는다."""
    d = FakeDrone(2.0, 3.3, yaw=math.pi / 2, drift=(2.0, 0.0))
    be = _backend(d)
    log = FakeLog()
    assert be.execute(SEG, log, None) is False
    assert be.last.phase == ABORT and "추종 오차" in be.last.reason
    assert not d.off_in_air and abs(d.z - GROUND) < 1e-6
    assert any("중단" in m for k, m in log.lines if k == "error")


def test_lost_state_lands_blind():
    """/odom 이 끊기면 제자리에서 천천히 내린 뒤 끈다."""
    d = FakeDrone(2.0, 3.3, yaw=math.pi / 2)
    be = _backend(d)
    frozen = {}
    real_get = d.get_state

    def get_state():
        s = real_get()
        if s.t > 6.0:                              # 이륙 뒤 상태가 멈춘다
            frozen.setdefault("s", s)
            return frozen["s"]
        return s
    be.get_state = get_state
    log = FakeLog()
    assert be.execute(SEG, log, None) is False
    assert any("잃었다" in m for _, m in log.lines)
    assert abs(d.z - GROUND) < 1e-6 and not d.off_in_air


def test_no_state_does_not_take_off():
    d = FakeDrone(0, 0)
    be = _backend(d)
    be.get_state = lambda: None
    assert be.execute(SEG, FakeLog(), None) is False
    assert not d.enabled and d.max_z == GROUND


def test_tilt_aborts():
    d = FakeDrone(0, 0)
    c = FlightController(SEG, d.get_state())
    s = d.get_state()
    s.t, s.tilt = 1.0, math.radians(45)
    c.step(s)
    assert c.phase == ABORT and "기울기" in c.reason


def test_command_is_body_frame():
    """map +y 로 가야 할 때 요가 +90° 면 몸체 +x 명령이 나온다."""
    seg = FlightSegment(x0=0, y0=0, x1=0, y1=2, altitude=0.8, yaw=math.pi / 2)
    c = FlightController(seg, State(0, 0, 0, 0.8, math.pi / 2))
    c.phase = "CRUISE"
    cmd = c.step(State(seg.takeoff_time + 1.0, 0, 0, 0.8, math.pi / 2))
    assert cmd.vx > 0.3 and abs(cmd.vy) < 0.05


def test_done_phase_turns_motors_off():
    d = FakeDrone(0, 0)
    be = _backend(d)
    assert be.execute(FlightSegment(x0=0, y0=0, x1=0.5, y1=0, altitude=0.6), FakeLog(), None)
    assert be.last.phase == DONE and be.last.ok is True and not d.enabled


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    fail = 0
    for f in fns:
        try:
            f()
            print(f"PASS {f.__name__}")
        except AssertionError as e:
            fail += 1
            print(f"FAIL {f.__name__}: {e}")
    sys.exit(1 if fail else 0)
