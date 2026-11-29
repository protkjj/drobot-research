#!/usr/bin/env python3
"""rotor_power 단위 테스트 — ROS 없이 돈다."""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from drobot_energy_model.rotor_power import (   # noqa: E402
    MOMENT_CONSTANT, MOTOR_CONSTANT, SLOWDOWN, EnergyIntegrator, rotor_power, rotor_velocities)

MASS = 2.723 + 4 * 0.005 + 0.001      # URDF 합 + 가상 로터 4개 + flight_com


def _hover_joint_velocity() -> float:
    """호버 추력(무게/4)을 내는 관절 속도 — gz 는 관절을 ω/slowdown 으로 돌린다."""
    w = math.sqrt(MASS * 9.81 / 4 / MOTOR_CONSTANT)
    return w / SLOWDOWN


def test_hover_thrust_equals_weight():
    p = rotor_power([_hover_joint_velocity()] * 4)
    assert abs(p.thrust_n - MASS * 9.81) < 1e-6
    assert p.n_rotors == 4


def test_hover_power_matches_formula():
    """P_shaft = momentConstant · motorConstant · ω³ (gz 모터 모델과 같은 식)."""
    wj = _hover_joint_velocity()
    p = rotor_power([wj] * 4, efficiency=0.8)
    w = wj * SLOWDOWN
    assert abs(p.shaft_w - 4 * MOMENT_CONSTANT * MOTOR_CONSTANT * w ** 3) < 1e-6
    assert abs(p.electric_w - p.shaft_w / 0.8) < 1e-9
    # 2.74 kg 기체 호버: 축 약 380 W — energy_params 의 hover_power 50 W 와 크게 다르다
    assert 350 < p.shaft_w < 420


def test_direction_does_not_matter():
    a = rotor_power([100.0, -100.0, 100.0, -100.0])
    b = rotor_power([100.0] * 4)
    assert abs(a.shaft_w - b.shaft_w) < 1e-9


def test_motors_off_is_zero():
    p = rotor_power([0.0] * 4)
    assert p.shaft_w == 0.0 and p.electric_w == 0.0


def test_picks_only_rotor_joints():
    names = ["lf_wheel_con", "rotor_0_joint", "lf_arm_rev", "rotor_3_joint", "rotor_x"]
    vel = [5.0, 88.0, 1.0, -89.0, 7.0]
    assert rotor_velocities(names, vel) == [88.0, -89.0]


def test_integrator_trapezoid_and_gaps():
    e = EnergyIntegrator(max_gap=1.0)
    for k in range(0, 21):                 # 0..10 s (0.5 s 간격), 360 W 일정 -> 1 Wh
        e.add(0.5 * k, 360.0)
    assert abs(e.wh - 1.0) < 1e-9
    e2 = EnergyIntegrator(max_gap=1.0)
    e2.add(0.0, 100.0)
    e2.add(5.0, 100.0)                     # 5 s 공백 — 건너뛴다
    e2.add(5.5, 100.0)
    assert abs(e2.joules - 50.0) < 1e-9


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
