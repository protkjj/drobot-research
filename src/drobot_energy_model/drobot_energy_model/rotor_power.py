"""가상 로터의 회전 속도로 비행 전력을 낸다 — ROS 를 모른다 (FLIGHT_SIM_PLAN.md F-4).

왜 필요한가
    지금까지 비행 에너지는 전부 모델에서 나왔다 — energy_params 의 hover_power 50 W,
    energy_per_meter, reference_power.yaml 의 air_active 50 W. 물리 비행(F-2)이 생겼으니
    시뮬 안에서 실제로 돈 로터로 전력을 잴 수 있다.

계산 — Gazebo MulticopterMotorModel 과 같은 식 (drobot_description/urdf/rotors.xacro)
    ω     = 관절 속도 × rotorVelocitySlowdownSim     (gz 는 관절을 ω/10 로 돌린다)
    추력  T = motorConstant · ω²
    반토크 Q = momentConstant · T                    (모터 모델이 몸체에 거는 회전 저항)
    축 전력 P_shaft = Q · ω = momentConstant · motorConstant · ω³
    전기 전력 P_elec = P_shaft / η                    (η: 모터·ESC 효율, 기본 0.8)

    P_shaft 는 시뮬이 실제로 로터에 쓴 일률이다 (프롭의 공력 손실은 momentConstant 에 들어 있다).
    η 는 시뮬 밖의 가정이다 — 전기 쪽으로 옮기는 데만 쓴다.

한계 — 반드시 같이 적을 것
    값은 rotors.xacro 의 상수(같은 급 쿼드 x500 일반값)만큼만 맞다. 실물 모터·프롭 사양이
    오면 상수를 바꾸고 다시 재야 한다. 그래도 '고정 50 W' 와 달리 고도·속도·자세 제어에 따라
    실제로 달라지는 전력이다.
"""
from __future__ import annotations

import re
from dataclasses import dataclass

# rotors.xacro 와 같아야 한다 (energy_logger 파라미터로도 덮어쓸 수 있다)
MOTOR_CONSTANT = 8.54858e-06      # N/(rad/s)²
MOMENT_CONSTANT = 0.016           # m
SLOWDOWN = 10.0                   # rotorVelocitySlowdownSim
DRIVE_EFFICIENCY = 0.8            # 모터 + ESC (가정)
ROTOR_JOINT = re.compile(r"^rotor_\d+_joint$")


@dataclass(frozen=True)
class RotorPower:
    shaft_w: float        # 로터 축 전력 합 (시뮬이 쓴 일률)
    electric_w: float     # 전기 전력 합 (shaft / η)
    thrust_n: float       # 추력 합
    n_rotors: int


def rotor_power(joint_velocities, motor_constant: float = MOTOR_CONSTANT,
                moment_constant: float = MOMENT_CONSTANT, slowdown: float = SLOWDOWN,
                efficiency: float = DRIVE_EFFICIENCY) -> RotorPower:
    """로터 관절 속도들 [rad/s] -> 전력. 방향(부호)은 상관없다."""
    shaft = thrust = 0.0
    n = 0
    for v in joint_velocities:
        w = abs(float(v)) * slowdown
        t = motor_constant * w * w
        thrust += t
        shaft += moment_constant * t * w
        n += 1
    eff = efficiency if efficiency > 1e-6 else 1.0
    return RotorPower(shaft, shaft / eff, thrust, n)


def rotor_velocities(names, velocities, pattern=ROTOR_JOINT) -> list[float]:
    """sensor_msgs/JointState 의 name·velocity 에서 로터 관절 속도만 고른다."""
    vel = list(velocities)
    return [vel[i] for i, nm in enumerate(names) if pattern.match(nm) and i < len(vel)]


class EnergyIntegrator:
    """전력 시계열을 사다리꼴로 적분한다. 시각이 뒤로 가거나 크게 튀면 그 구간은 건너뛴다."""

    def __init__(self, max_gap: float = 1.0):
        self.max_gap = max_gap
        self.joules = 0.0
        self._t: float | None = None
        self._p = 0.0

    def add(self, t: float, p_w: float) -> None:
        if self._t is not None:
            dt = t - self._t
            if 0.0 < dt < self.max_gap:
                self.joules += 0.5 * (self._p + p_w) * dt
        self._t, self._p = t, p_w

    @property
    def wh(self) -> float:
        return self.joules / 3600.0
