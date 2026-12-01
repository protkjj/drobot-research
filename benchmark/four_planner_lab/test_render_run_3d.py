"""render_run_3d.py 의 계산 부분 — 로봇 모델(URDF), 팔 각도 되짚기, 궤적의 종류, 시선 가림. 그림은 그리지 않는다.

PyVista 가 있는 환경에서만 돈다 (없으면 건너뛴다). ROS 를 불러 둔 셸에서는 ROS 의 pytest 플러그인이 딸려 오지 않게 한다:
    env -u PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ~/.venvs/drobot-viz/bin/python -m pytest \
        benchmark/four_planner_lab/test_render_run_3d.py -q
(그 환경에 pytest 가 없으면 ~/.venvs/drobot-viz/bin/pip install pytest)
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario_defs import SCENARIOS  # noqa: E402

# 가져오다가 건너뛰면(importorskip) 안 된다 — ROS 의 launch_testing 플러그인이 테스트 파일을 먼저 가져와 보는데, 그때 난 건너뛰기가
# 다른 파일의 수집까지 멈춘다 (같이 준 테스트가 0 개가 된다). 표시로 건너뛴다
try:
    import render_run_3d as r  # noqa: E402
except ImportError:
    r = None
pytestmark = pytest.mark.skipif(r is None, reason='PyVista 가 없다 (그리는 환경 ~/.venvs/drobot-viz 에서 돌릴 것)')


@pytest.fixture(scope='module')
def model():
    return r.RobotModel()


def test_model_reads_the_gazebo_robot(model):
    # 메시가 달린 링크 열셋, 팔 관절 넷 · 바퀴 관절 넷이 URDF 에 있다
    assert len(model.links) == 13
    names = {v[0] for v in model.joints.values()}
    assert set(r.ARM_JOINTS) <= names and set(r.WHEEL_JOINTS) <= names


def test_wheels_touch_the_ground_in_rover_shape(model):
    # 로버 모양(팔 0 도)에서 가장 낮은 점은 바퀴 밑이고 높이 0 이다 — base_footprint 가 바닥이라는 URDF 의 약속
    low = min(float((mesh.points @ m[2, :3] + m[2, 3]).min())
              for (mesh, _, _), m in zip(model.links.values(), model.matrices(0, 0, 0, 0, 0.0, 0.0).values()))
    assert abs(low) < 1e-3


def test_body_sinks_until_the_belly_touches(model):
    # 팔을 접으면 바퀴 밑이 올라가 몸체가 내려앉고, 몸체 밑(0.1055 m)에 닿으면 멈춘다 — Gazebo 기록의 내려앉은 깊이와 같은 값
    assert model.belly == pytest.approx(0.1055, abs=2e-3)
    assert 28.0 < math.degrees(model.touch_angle) < 36.0
    assert model.arm_from_sink(0.0) == pytest.approx(0.0, abs=1e-3)
    assert model.arm_from_sink(model.belly) == pytest.approx(model.touch_angle, abs=1e-3)
    assert model.arm_from_sink(1.0) == pytest.approx(model.touch_angle, abs=1e-3)       # 더 깊이 내려앉을 수는 없다
    mid = float(model.arm_from_sink(model.belly / 2))
    assert 0.0 < mid < model.touch_angle


def _hop_track(model, dt=0.02):
    """달리다가 서서 내려앉고(1.5 s) 기다렸다가 뜨고(0.85 m) 내려와 다시 서는 기록 [t, x, y, yaw, z]."""
    rows, t, x = [], 0.0, 0.0

    def add(n, z_of, vx=0.0):
        nonlocal t, x
        for k in range(n):
            rows.append([t, x, 0.0, 0.0, z_of(k / max(n - 1, 1))])
            t += dt
            x += vx * dt
    add(100, lambda u: 0.0, vx=0.3)                              # 주행
    add(75, lambda u: -model.belly * u)                          # 내려앉는다 (팔 0 -> 배가 닿는 각)
    add(150, lambda u: -model.belly)                             # 배가 닿은 채 팔을 마저 접는다
    add(50, lambda u: -model.belly + (model.belly + 0.06) * u)   # 떠오르기 시작
    add(100, lambda u: 0.06 + 0.79 * u)
    add(100, lambda u: 0.85, vx=0.3)                             # 비행
    add(100, lambda u: 0.85 - 0.79 * u)
    add(50, lambda u: 0.06 - (model.belly + 0.06) * u)           # 닿아서 내려앉는다
    add(150, lambda u: -model.belly)                             # 배가 닿은 채 팔을 펴기 시작
    add(75, lambda u: -model.belly * (1.0 - u))                  # 일어선다
    add(100, lambda u: 0.0, vx=0.3)                              # 주행
    return np.array(rows)


def test_arm_angle_is_recovered_from_the_base_height(model):
    od = _hop_track(model)
    flights = r.flight_spans(od)
    assert len(flights) == 1
    arm, source = r.arm_over_time(od, {}, flights, model)
    a, b = flights[0]
    assert '높이' in source
    assert np.all(arm[:100] == 0.0) and np.all(arm[-100:] < 1e-6)             # 달리는 동안은 로버 모양
    assert np.all(arm[a:b + 1] == pytest.approx(r.ARM_DRONE_RAD))               # 떠 있는 동안은 드론 모양
    assert np.all(np.diff(arm[100:a]) >= -1e-9)                                 # 뜨기 전에는 접히기만 한다
    assert np.all(np.diff(arm[b + 1:]) <= 1e-9)                                 # 내린 뒤에는 펴지기만 한다
    # 내려앉기의 끝(표본 174)에서 배가 닿는 각이다. 닿았다는 판정이 3 mm 일찍 나므로 서보 속도로 두세 표본만큼 앞서 있다
    assert arm[174] == pytest.approx(model.touch_angle, abs=0.05)
    # 배가 닿은 뒤로는 서보 속도로: 1 s 뒤에 0.5 rad 더
    assert arm[174 + 50] - arm[174] == pytest.approx(r.ARM_SPEED * 1.0, abs=0.01)


def test_recorded_joint_angles_win_over_the_reconstruction(model):
    od = _hop_track(model)
    rec = {'arm_joints': {'names': list(r.ARM_JOINTS), 'samples': [[0.0, 0, 0, 0, 0], [5.0, 1.0, 1.0, 1.0, 1.0], [30.0, 1.0, 1.0, 1.0, 1.0]]}}
    arm, source = r.arm_over_time(od, rec, r.flight_spans(od), model)
    assert '기록' in source
    assert float(np.interp(2.5, od[:, 0], arm)) == pytest.approx(0.5, abs=0.01)


def test_step_over_segment_is_the_sill_plus_a_margin():
    # scn_sill 의 문턱(4 cm)을 곧장 넘는 궤적: 문턱 위와 그 앞뒤 0.3 m 만 '밟고 지나가는 구간' 이다
    sill = next(b for b in SCENARIOS['scn_sill']['boxes'] if b[4] <= r.STEP_MAX_H)
    y = (sill[2] + sill[3]) / 2
    xs = np.arange(sill[0] - 3.0, sill[1] + 3.0, 0.01)
    od = np.column_stack([np.arange(len(xs)) * 0.03, xs, np.full(len(xs), y), np.zeros(len(xs)), np.zeros(len(xs))])
    kinds = r.sample_kinds('scn_sill', od, [])
    stepping = xs[kinds == r.STEPPING]
    assert stepping.min() == pytest.approx(sill[0] - r.STEP_MARGIN_M, abs=0.03)
    assert stepping.max() == pytest.approx(sill[1] + r.STEP_MARGIN_M, abs=0.03)
    assert set(np.unique(kinds)) == {r.DRIVE, r.STEPPING}
    # 문턱 옆(통로)을 지나가면 밟은 것이 아니다
    od[:, 2] = sill[3] + 0.5 if sill[3] + 0.5 < SCENARIOS['scn_sill']['size'][1] else sill[2] - 0.5
    assert not (r.sample_kinds('scn_sill', od, []) == r.STEPPING).any()


def test_flying_over_a_low_box_is_not_stepping():
    sill = next(b for b in SCENARIOS['scn_sill']['boxes'] if b[4] <= r.STEP_MAX_H)
    xs = np.arange(sill[0] - 1.0, sill[1] + 1.0, 0.01)
    od = np.column_stack([np.arange(len(xs)) * 0.03, xs, np.full(len(xs), (sill[2] + sill[3]) / 2), np.zeros(len(xs)),
                          np.full(len(xs), 0.8)])
    flights = r.flight_spans(od)
    kinds = r.sample_kinds('scn_sill', od, flights)
    assert len(flights) == 1 and set(np.unique(kinds)) == {r.FLYING}


def test_sight_is_blocked_only_by_boxes_on_the_line():
    wall = np.array([[4.0, 4.2, -5.0, 5.0, 0.0, 2.0]])
    cam, target = np.array([0.0, 0.0, 1.0]), np.array([8.0, 0.0, 0.2])
    assert r.sight_blocked(cam, target, wall)                                   # 벽 너머
    assert not r.sight_blocked(np.array([0.0, 0.0, 9.0]), target, wall)         # 높이 올라가면 벽 위로 보인다
    assert not r.sight_blocked(cam, np.array([3.0, 0.0, 0.2]), wall)            # 벽 앞의 표적
    low = np.array([[7.9, 8.1, -1.0, 1.0, 0.0, 0.04]])                           # 표적 바로 밑의 턱은 가리지 않는다
    assert not r.sight_blocked(np.array([4.0, 0.0, 3.0]), target, low)
