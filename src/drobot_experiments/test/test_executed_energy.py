#!/usr/bin/env python3
"""실행 에너지 계산(executed_energy)과 요약(trial_summary) 단위 테스트 — ROS 없이 돈다.

여기서 확인하는 것
    - 지상만 간 실행, 비행 한 번, 계획만 하고 실행하지 않은 비행, 세트 이름이 없는 기록
    - 이륙 실패·기록이 중간에 끝난 경우·animate 백엔드 같은 가장자리
    - 물리 비행(높이가 있는 기록): 실제로 난 경로의 길이, 제자리 떨림, 꺾인 공중 경로
    - 세트 이름 -> energy_params*.yaml 대응과 저장소의 실제 파일
    - trial_summary.csv 의 열이 logging_config.yaml 과 같은지
    - 저장소에 있는 Gazebo 기록 두 건이 플래너의 첫 계획값(4.17 · 0.57 Wh) 근처인지

실행
    python3 -m pytest src/drobot_experiments/test -q
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from drobot_experiments import executed_energy as ee   # noqa: E402
from drobot_experiments import trial_summary           # noqa: E402

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]
RESULTS = REPO / "benchmark" / "results"

# 시험용 계수 — 손으로 검산하기 쉬운 값. 저장소의 세트와 무관하다.
G, A, UP, DN, ALT = 0.03, 0.5, 1.4, 1.1, 0.04


def write_set(folder: Path, name: str, **override) -> Path:
    """energy_params*.yaml 한 장을 만든다 (저장소 파일과 같은 구조)."""
    p = {
        "ground_mode": {"energy_per_meter": G, "speed": 0.3},
        "air_mode": {"energy_per_meter": A, "hover_power": 900.0, "speed": 0.5},
        "mode_switch": {"takeoff_energy": UP, "takeoff_time": 5.0,
                        "landing_energy": DN, "landing_time": 4.0,
                        "energy_per_altitude_meter": ALT},
        "idle_power": {"enabled": False, "ground_w": 0.0, "air_w": 0.0},
    }
    for key, value in override.items():
        if isinstance(value, dict):
            p.setdefault(key, {}).update(value)
        else:
            p[key] = value
    fname = "energy_params.yaml" if name == "default" else f"energy_params_{name}.yaml"
    path = folder / fname
    path.write_text(yaml.safe_dump({"energy_model": {"ros__parameters": p}}))
    return path


@pytest.fixture
def cfg(tmp_path) -> Path:
    write_set(tmp_path, "default")
    write_set(tmp_path, "t1")
    return tmp_path


class Track:
    """odom 기록을 손으로 만든다 — record_run 과 같은 [t, x, y, yaw], 50 Hz.

    z 를 주면 높이를 붙인 [t, x, y, yaw, z] 로 만든다 (2026-11-30 부터의 기록, 물리 비행).
    """

    def __init__(self, x=0.0, y=0.0, dt=0.02, z=None):
        self.t, self.x, self.y, self.dt, self.z = 0.0, x, y, dt, z
        self.odom = [self._row(0.0, x, y)]
        self.timeline = [[0.0, "GROUND"]]

    def _row(self, t, x, y):
        return [t, x, y, 0.0] if self.z is None else [t, x, y, 0.0, self.z]

    def _put(self, dt, x, y):
        self.t = round(self.t + dt, 6)
        self.x, self.y = x, y
        self.odom.append(self._row(self.t, x, y))

    def drive_to(self, x, y, v=0.4):
        d = math.hypot(x - self.x, y - self.y)
        n = max(1, round(d / (v * self.dt)))
        x0, y0 = self.x, self.y
        for i in range(1, n + 1):
            self._put(self.dt, x0 + (x - x0) * i / n, y0 + (y - y0) * i / n)
        return self

    def wait(self, seconds):
        for _ in range(round(seconds / self.dt)):
            self._put(self.dt, self.x, self.y)
        return self

    def jump_to(self, x, y, dt=0.12):
        """hop 백엔드가 로봇을 착륙점에 놓는 순간 — odom 한 걸음."""
        self._put(dt, x, y)
        return self

    def state(self, name):
        self.timeline.append([self.t, name])
        return self

    def fly_hop(self, x, y, wait=12.0):
        """정상 비행 한 번: STOPPING -> TAKING_OFF -> (대기) -> 점프 -> FLYING -> GROUND."""
        self.state("STOPPING").wait(0.06).state("TAKING_OFF").wait(wait)
        self.jump_to(x, y).wait(3.0).state("FLYING").wait(0.02).state("GROUND")
        return self

    def climb_to(self, z, seconds):
        """제자리에서 높이만 바꾼다 (이륙·하강)."""
        n = max(1, round(seconds / self.dt))
        z0 = self.z
        for i in range(1, n + 1):
            self.z = z0 + (z - z0) * i / n
            self._put(self.dt, self.x, self.y)
        return self

    def hover(self, seconds, jitter=0.001):
        """제자리에 떠 있는다 — 걸음마다 jitter 만큼 좌우로 떤다."""
        x0, y0 = self.x, self.y
        for i in range(round(seconds / self.dt)):
            self._put(self.dt, x0 + (jitter if i % 2 == 0 else 0.0), y0)
        self._put(self.dt, x0, y0)
        return self

    def fly_physical(self, x, y, alt=0.8, via=(), overshoot=0.0, drift=0.1):
        """물리 비행 한 번 (gz_multicopter): 변신 -> 이륙 -> 순항 -> 착륙점 위 정지 -> 하강 -> 변신.

        뛰는 걸음이 없다. 팔을 편 채 바닥에 있을 때 z 는 -0.11 이고, 착륙 뒤 로버로 변신하며
        몸체가 옆으로 drift 만큼 밀린다.
        """
        self.state("STOPPING").wait(0.06).state("TAKING_OFF")
        self.z = -0.11
        self.wait(3.4)                                   # 드론 변신
        self.climb_to(alt, 5.0)
        for wx, wy in via:
            self.drive_to(wx, wy, v=0.5)
        self.drive_to(x, y, v=0.5)
        if overshoot:
            ux, uy = (x - self.odom[-2][1], y - self.odom[-2][2])
            n = math.hypot(ux, uy)
            self.drive_to(x + overshoot * ux / n, y + overshoot * uy / n, v=0.3)
            self.drive_to(x, y, v=0.3)
        self.hover(1.0)
        self.climb_to(-0.11, 4.6)
        self.drive_to(x, y + drift, v=0.05)              # 로버 변신 — 팔이 접히며 밀린다
        self.z = 0.0
        self.wait(1.0).state("FLYING").wait(0.02).state("GROUND")
        return self

    def run(self, **extra) -> dict:
        d = {"world": "t", "result": "succeeded", "odom": self.odom,
             "mode_timeline": self.timeline, "mode_switches": [],
             "duration_s": self.t, "planner_time_s": 0.5}
        d.update(extra)
        return d


def plan(up, down, alt=0.8, pair=0, up_wh=1.45, down_wh=1.17) -> list[dict]:
    """전환 계획 한 쌍 (record_run 의 mode_switches 와 같은 모양)."""
    return [
        {"x": up[0], "y": up[1], "altitude": alt, "type": 0, "energy_wh": up_wh, "pair_id": pair},
        {"x": down[0], "y": down[1], "altitude": alt, "type": 1, "energy_wh": down_wh,
         "pair_id": pair},
    ]


def hop_wh(dist, alt=0.8) -> float:
    return (UP + ALT * alt) + A * dist + (DN + ALT * alt)


# ---------------------------------------------------------------------------
# 과제에서 요구한 네 경우
# ---------------------------------------------------------------------------
def test_ground_only_run(cfg):
    """지상만 간 실행: 지상 = 계수 x 궤적 길이, 비행 0, 합 = 지상."""
    tr = Track(1.0, 3.0).wait(2.0).drive_to(10.0, 3.0).drive_to(10.0, 5.0).drive_to(19.0, 5.0)
    e, why = ee.energy_for_run(tr.run(energy_set="t1"), config_dir=cfg)
    assert e is not None, why
    assert e.set_name == "t1"
    assert e.executed.hops == []
    assert e.executed.ground_m == pytest.approx(20.0, abs=1e-6)
    assert e.ground_wh == pytest.approx(G * 20.0)
    assert e.flight_wh == 0.0
    assert e.total_wh == pytest.approx(e.ground_wh)


def test_one_hop(cfg):
    """비행 한 번: 뛴 거리는 지상에서 빼고, 비행 = 이륙 + 고도 항 + 거리 + 착륙 + 고도 항."""
    tr = Track(1.0, 3.0).drive_to(9.0, 3.0)
    t_up = tr.t + 0.06                       # fly_hop 이 TAKING_OFF 를 찍을 시각
    tr.fly_hop(11.0, 3.0).drive_to(19.0, 3.0)
    run = tr.run(energy_set="t1",
                 takeoff_plans=[{"t": round(t_up, 6), "switches": plan((9.05, 3.0), (11.0, 3.0))}],
                 # 마지막으로 받은 계획은 다른 것 (고도도 다르다) — 쓰이면 안 된다
                 mode_switches=plan((18.8, 2.9), (19.0, 2.9), alt=1.5))
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is not None, why
    assert len(e.executed.hops) == 1
    hop = e.executed.hops[0]
    assert hop.method == "jump"
    assert hop.distance_m == pytest.approx(2.0)
    assert hop.start == pytest.approx((9.0, 3.0)) and hop.end == pytest.approx((11.0, 3.0))
    assert (hop.altitude_m, hop.altitude_from) == (0.8, "takeoff_plan")
    assert e.executed.path_m == pytest.approx(18.0)       # odom 길이에는 뛴 거리가 들어 있다
    assert e.executed.ground_m == pytest.approx(16.0)     # 지상 거리에서는 뺀다
    assert e.ground_wh == pytest.approx(G * 16.0)
    assert e.flight_wh == pytest.approx(hop_wh(2.0))
    assert e.flight_wh == pytest.approx(1.4 + 0.032 + 1.0 + 1.1 + 0.032)   # 손으로 푼 값
    assert e.total_wh == pytest.approx(e.ground_wh + e.flight_wh)
    assert e.executed.unconfirmed_takeoffs == 0 and e.executed.notes == []


def test_planned_but_not_executed_hop(cfg):
    """계획에 비행이 있었지만 이륙하지 않았다 -> 비행 에너지 0 (trial 27·31 의 2.62 Wh)."""
    tr = Track(1.0, 3.0).drive_to(10.0, 5.2).drive_to(19.0, 3.0)
    run = tr.run(energy_set="t1", n_plans=66, n_plans_with_switches=1,
                 mode_switches=plan((10.375, 5.175), (10.625, 5.175)))
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is not None, why
    assert e.executed.hops == [] and e.flight_wh == 0.0
    assert e.total_wh == pytest.approx(e.ground_wh)

    row = trial_summary.summarize(run, "proposed", 1)
    # 저장소의 세트가 아니라서(t1) 여기서는 에너지 칸이 비지만, 계획값 2.62 가 찍히면 안 된다
    assert row["flight_energy_wh"] != 2.62
    run["energy_set"] = "estimated_v1"
    row = trial_summary.summarize(run, "proposed", 1)
    assert row["num_switches"] == 0
    assert row["flight_energy_wh"] == 0.0
    assert row["ground_energy_wh"] == pytest.approx(row["total_energy_wh"])
    assert row["total_energy_wh"] > 0.0


def test_missing_set_name(cfg):
    """세트 이름이 없는 옛 기록: 죽지 않고 에너지 칸만 비운다. 세트를 주면 계산한다."""
    run = Track(1.0, 3.0).drive_to(19.0, 3.0).run()
    assert "energy_set" not in run
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is None and "세트" in why

    row = trial_summary.summarize(run, "proposed", 7)
    assert row["total_energy_wh"] == trial_summary.UNKNOWN
    assert row["ground_energy_wh"] == trial_summary.UNKNOWN
    assert row["flight_energy_wh"] == trial_summary.UNKNOWN
    assert row["total_distance_m"] == pytest.approx(18.0)      # 나머지 칸은 그대로 채운다
    assert row["success"] is True

    e, why = ee.energy_for_run(run, fallback_set="t1", config_dir=cfg)
    assert e is not None and e.ground_wh == pytest.approx(G * 18.0)
    row = trial_summary.summarize(run, "proposed", 7, energy_set="estimated_v1")
    assert row["flight_energy_wh"] == 0.0 and row["total_energy_wh"] > 0.0


# ---------------------------------------------------------------------------
# 세트 이름과 파일
# ---------------------------------------------------------------------------
def test_recorded_set_name_wins_over_fallback(cfg):
    write_set(cfg, "other", ground_mode={"energy_per_meter": 0.5})
    run = Track().drive_to(10.0, 0.0).run(energy_set="t1")
    e, _ = ee.energy_for_run(run, fallback_set="other", config_dir=cfg)
    assert e.set_name == "t1" and e.ground_wh == pytest.approx(G * 10.0)


@pytest.mark.parametrize("name", ["nosuch", "../etc/passwd", "a b", ""])
def test_unknown_or_bad_set_name_does_not_crash(cfg, name):
    run = Track().drive_to(5.0, 0.0).run(energy_set=name)
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is None and why
    row = trial_summary.summarize(run, "proposed", 1)
    assert row["total_energy_wh"] == trial_summary.UNKNOWN


def test_set_name_maps_to_file(cfg):
    assert ee.config_file("default", cfg).name == "energy_params.yaml"
    assert ee.config_file("derived", cfg).name == "energy_params_derived.yaml"
    assert ee.config_file("estimated_v0", cfg).name == "energy_params_estimated_v0.yaml"
    assert ee.config_file("estimated_v1", cfg).name == "energy_params_estimated_v1.yaml"
    assert ee.known_sets(cfg) == ["default", "t1"]


# ---------------------------------------------------------------------------
# 낮은 턱 밟고 지나가기 (step_over)
# ---------------------------------------------------------------------------
STEP = ee.StepOver(0.015, (0.02, 0.04, 0.05), (0.0010, 0.0035, 0.0045), (0.03, 0.23, 0.30))


def sill_map(folder: Path, name: str = "t", h: float = 0.04):
    """10 x 4 m 바닥에 x 4.0~4.2 m 문턱 하나 (0.05 m 격자, 저장소의 .heightmap 과 같은 형식)."""
    nx, ny, res = 200, 80, 0.05
    row = " ".join(f"{h if 4.0 <= (i + 0.5) * res < 4.2 else 0.0:.4f}" for i in range(nx))
    (folder / f"{name}.heightmap").write_text(
        "# test\n" + f"{nx} {ny} {res:.6f} 0.000000 0.000000\n" + "\n".join([row] * ny) + "\n")
    return ee.load_heightmap(name, folder)


def test_step_table_matches_planner_rule():
    """플래너(EnergyModel::stepOver)의 단위 테스트와 같은 값이어야 한다."""
    assert STEP.energy(0.04) == pytest.approx(0.0035)
    assert STEP.extra_time(0.04) == pytest.approx(0.23)
    assert STEP.energy(0.03) == pytest.approx(0.00225)          # 점 사이는 직선
    assert STEP.extra_time(0.03) == pytest.approx(0.13)
    assert STEP.energy(0.016) == pytest.approx(0.0010 * 0.8)    # 첫 높이 아래는 0 에서 첫 점까지
    assert STEP.energy(0.10) == pytest.approx(0.0045)           # 마지막 높이 위는 마지막 값
    for rise in (0.0, 0.01, 0.0149, -0.04):
        assert STEP.energy(rise) == 0.0 and STEP.extra_time(rise) == 0.0
    with pytest.raises(ValueError):
        ee.StepOver(0.015, (0.04, 0.02), (0.001, 0.002), (0.03, 0.23))
    with pytest.raises(ValueError):
        ee.StepOver(0.015, (0.02, 0.04), (0.001,), (0.03, 0.23))
    # 주행 전력만 바꾼 세트: 에너지에서 '전력 x 추가 시간' 몫만 달라진다
    other = STEP.with_drive_power(33.0, 45.0)
    assert other.energy(0.04) == pytest.approx(0.0035 + 12.0 * 0.23 / 3600.0)
    assert other.extra_time(0.04) == pytest.approx(0.23)


def test_step_energy_counts_each_climb_once(cfg, tmp_path):
    """문턱을 밟고 올라설 때 한 번만 센다 — 내려올 때, 날아 넘을 때, 서 있을 때는 세지 않는다."""
    import dataclasses
    hm = sill_map(tmp_path)
    assert hm is not None and hm.height(hm.cell(4.1, 2.0)) == pytest.approx(0.04)
    plain = ee.load_coefficients("t1", cfg)
    coeff = dataclasses.replace(plain, step_over=STEP)

    once = Track(1.0, 2.0).wait(1.0).drive_to(9.0, 2.0).run(energy_set="t1")
    e = ee.energy(once, coeff, hm)
    assert e.step_rises_m == pytest.approx((0.04,))
    assert e.step_wh == pytest.approx(0.0035)
    assert e.ground_wh == pytest.approx(G * 8.0 + 0.0035)       # 턱 에너지는 지상 에너지에 들어간다
    assert e.total_wh == pytest.approx(e.ground_wh)
    # 표가 없는 세트이거나 높이맵을 받지 못하면 예전과 같다
    assert ee.energy(once, plain, hm).ground_wh == pytest.approx(G * 8.0)
    assert ee.energy(once, coeff).step_wh == 0.0

    # 비스듬히 넘어도 한 번, 넘어갔다 돌아오면 두 번
    diag = Track(1.0, 0.5).drive_to(9.0, 3.5).run(energy_set="t1")
    assert len(ee.energy(diag, coeff, hm).step_rises_m) == 1
    back = Track(1.0, 2.0).drive_to(9.0, 2.0).drive_to(1.0, 2.0).run(energy_set="t1")
    assert len(ee.energy(back, coeff, hm).step_rises_m) == 2

    # 문턱 가장자리에 걸쳐 서서 떠는 동안은 세지 않는다
    edge = Track(1.0, 2.0).drive_to(3.999, 2.0).hover(3.0, jitter=0.003).drive_to(9.0, 2.0)
    assert len(ee.energy(edge.run(energy_set="t1"), coeff, hm).step_rises_m) == 1

    # 문턱 위를 날아 넘으면 0
    tr = Track(1.0, 2.0).drive_to(3.0, 2.0)
    t_up = tr.t + 0.06
    tr.fly_hop(5.0, 2.0).drive_to(9.0, 2.0)
    flown = tr.run(energy_set="t1",
                   takeoff_plans=[{"t": round(t_up, 6), "switches": plan((3.0, 2.0), (5.0, 2.0))}])
    e = ee.energy(flown, coeff, hm)
    assert len(e.executed.hops) == 1 and e.step_rises_m == () and e.step_wh == 0.0


def test_step_energy_through_the_set_file(tmp_path):
    """세트 파일의 step_over 를 읽고, 월드 이름으로 높이맵을 찾아 매긴다. 못 찾으면 세지 않고 남긴다."""
    write_set(tmp_path, "s1", step_over={"enabled": True, "min_rise": 0.015,
                                         "heights": [0.02, 0.04, 0.05],
                                         "energy_wh": [0.0010, 0.0035, 0.0045],
                                         "extra_time_s": [0.03, 0.23, 0.30]})
    write_set(tmp_path, "s0", step_over={"enabled": False, "min_rise": 0.015, "heights": [0.05],
                                         "energy_wh": [0.0], "extra_time_s": [0.0]})
    assert ee.load_coefficients("s1", tmp_path).step_over == STEP
    assert ee.load_coefficients("s0", tmp_path).step_over is None
    sill_map(tmp_path, "t")
    run = Track(1.0, 2.0).drive_to(9.0, 2.0).run(energy_set="s1")
    e, why = ee.energy_for_run(run, config_dir=tmp_path, maps_dir=tmp_path)
    assert e is not None, why
    assert e.step_wh == pytest.approx(0.0035) and e.executed.notes == []
    off, _ = ee.energy_for_run(dict(run, energy_set="s0"), config_dir=tmp_path, maps_dir=tmp_path)
    assert off.step_wh == 0.0 and off.executed.notes == []
    lost, _ = ee.energy_for_run(dict(run, world="nowhere"), config_dir=tmp_path, maps_dir=tmp_path)
    assert lost.step_wh == 0.0 and any("높이맵" in n for n in lost.executed.notes)
    # 표가 잘못된 세트는 계산하지 않는다 (그럴듯한 틀린 값을 내지 않는다)
    write_set(tmp_path, "bad", step_over={"enabled": True, "heights": [0.04, 0.02],
                                          "energy_wh": [0.001, 0.002], "extra_time_s": [0.03, 0.2]})
    none, why = ee.energy_for_run(dict(run, energy_set="bad"), config_dir=tmp_path, maps_dir=tmp_path)
    assert none is None and "step_over" in why


def test_repo_step_over_tables():
    """저장소의 세트: v1 · v0 는 켜져 있고 값이 유도식과 맞는다. default · derived 는 꺼져 있다."""
    for name, mass, power in (("estimated_v1", 6.5, 33.0), ("estimated_v0", 3.2, 29.0)):
        so = ee.load_coefficients(name).step_over
        assert so is not None and so.heights == (0.02, 0.04, 0.05) and so.min_rise == 0.015
        for h, e_wh, dt in zip(so.heights, so.energy_wh, so.extra_time_s):
            # m g h / 0.5 + 주행 전력 x 추가 시간 — 파일에는 소수 넷째 자리까지 적는다
            assert e_wh == pytest.approx(mass * 9.81 * h / 0.5 / 3600.0 + power * dt / 3600.0, abs=6e-5)
    assert ee.load_coefficients("default").step_over is None
    assert ee.load_coefficients("derived").step_over is None
    # 실험 맵의 높이맵을 찾는다
    assert ee.default_maps_dir() == REPO / "src" / "drobot_description" / "maps"
    hm = ee.load_heightmap("scn_sill")
    assert hm is not None and hm.height(hm.cell(10.0, 2.0)) == pytest.approx(0.04)


def test_repo_sets_load():
    """저장소의 네 세트가 실제로 읽히고, 값이 파일에 적힌 것과 같다."""
    assert ee.default_config_dir() == REPO / "src" / "drobot_hybrid_planner" / "config"
    assert set(ee.known_sets()) >= {"default", "derived", "estimated_v0", "estimated_v1"}
    v1 = ee.load_coefficients("estimated_v1")
    assert (v1.ground_wh_per_m, v1.air_wh_per_m) == (0.03056, 0.5694)
    assert (v1.takeoff_wh, v1.landing_wh, v1.wh_per_altitude_m) == (1.424, 1.139, 0.0354)
    assert v1.altitude_cost_on_landing is True
    # 플래너가 전환 계획에 적는 값과 같아야 한다 (기록의 energy_wh 1.45232 · 1.16732)
    assert v1.takeoff_energy(0.8) == pytest.approx(1.45232)
    assert v1.landing_energy(0.8) == pytest.approx(1.16732)
    d = ee.load_coefficients("default")
    assert (d.ground_wh_per_m, d.air_wh_per_m, d.takeoff_wh, d.landing_wh) == (0.5, 2.0, 5.0, 3.0)
    for name in ("derived", "estimated_v0"):
        assert ee.load_coefficients(name).set_name == name


def test_landing_altitude_term_follows_flag(tmp_path):
    write_set(tmp_path, "noalt", apply_altitude_cost_to_landing=False)
    c = ee.load_coefficients("noalt", tmp_path)
    assert c.takeoff_energy(1.0) == pytest.approx(UP + ALT)
    assert c.landing_energy(1.0) == pytest.approx(DN)


def test_idle_power_set_is_refused(tmp_path):
    """idle 보정이 켜진 세트는 플래너 쪽 에너지 정의가 달라진다 — 조용히 계산하지 않는다."""
    write_set(tmp_path, "idle", idle_power={"enabled": True, "ground_w": 20.0})
    with pytest.raises(ee.EnergyUnavailable):
        ee.load_coefficients("idle", tmp_path)
    e, why = ee.energy_for_run(Track().drive_to(5.0, 0.0).run(energy_set="idle"),
                               config_dir=tmp_path)
    assert e is None and "idle" in why


def test_broken_yaml_is_unavailable(tmp_path):
    (tmp_path / "energy_params_broken.yaml").write_text("energy_model: {ros__parameters: {}}\n")
    (tmp_path / "energy_params_empty.yaml").write_text("")
    for name in ("broken", "empty"):
        with pytest.raises(ee.EnergyUnavailable):
            ee.load_coefficients(name, tmp_path)


# ---------------------------------------------------------------------------
# 비행 판정의 가장자리
# ---------------------------------------------------------------------------
def test_failed_takeoff_attempts_are_not_flights(cfg):
    """TAKING_OFF 가 찍혀도 위치가 안 뛰고 FLYING 도 없으면 비행이 아니다."""
    tr = Track().drive_to(5.0, 0.0)
    for _ in range(3):                       # 변신 실패로 같은 자리에서 되풀이
        tr.state("TAKING_OFF").wait(3.0).state("GROUND").wait(0.02)
    tr.drive_to(9.0, 0.0)
    run = tr.run(energy_set="t1", mode_switches=plan((5.0, 0.0), (7.0, 0.0)))
    e, _ = ee.energy_for_run(run, config_dir=cfg)
    assert e.executed.hops == [] and e.executed.unconfirmed_takeoffs == 3
    assert e.flight_wh == 0.0
    assert e.ground_wh == pytest.approx(G * 9.0)
    assert any("확인되지" in n for n in e.executed.notes)


def test_hop_counts_even_if_record_ends_before_flying(cfg):
    """뛴 뒤 FLYING 을 못 받고 기록이 끝나도 (aborted) 비행은 한 것이다."""
    tr = Track().drive_to(4.0, 0.0).state("TAKING_OFF").wait(10.0).jump_to(6.5, 0.0).wait(1.0)
    run = tr.run(energy_set="t1", result="aborted", mode_switches=plan((4.0, 0.0), (6.5, 0.0)))
    e, _ = ee.energy_for_run(run, config_dir=cfg)
    assert len(e.executed.hops) == 1 and e.executed.hops[0].distance_m == pytest.approx(2.5)
    assert e.flight_wh == pytest.approx(hop_wh(2.5))


def test_takeoff_without_jump_at_end_of_record(cfg):
    """이륙 대기 중에 기록이 끝났다 (timeout) — 뛰지 않았으므로 비행 에너지 0."""
    tr = Track().drive_to(4.0, 0.0).state("TAKING_OFF").wait(5.0)
    e, _ = ee.energy_for_run(tr.run(energy_set="t1", result="timeout"), config_dir=cfg)
    assert e.executed.hops == [] and e.flight_wh == 0.0
    assert e.executed.unconfirmed_takeoffs == 1


def test_jump_straddling_ground_timestamp(cfg):
    """뛴 걸음이 GROUND 시각을 걸쳐 기록돼도 찾는다 (토픽 수신 순서가 밀렸을 때)."""
    tr = Track().drive_to(4.0, 0.0).state("TAKING_OFF").wait(10.0)
    t_ground = tr.t + 0.05
    tr.jump_to(6.0, 0.0).drive_to(9.0, 0.0)
    tr.timeline += [[t_ground, "FLYING"], [t_ground, "GROUND"]]
    e, _ = ee.energy_for_run(tr.run(energy_set="t1", mode_switches=plan((4, 0), (6, 0))),
                             config_dir=cfg)
    assert len(e.executed.hops) == 1 and e.executed.hops[0].method == "jump"
    assert e.executed.ground_m == pytest.approx(7.0)


def test_two_hops_each_with_its_own_altitude(cfg):
    tr = Track().drive_to(4.0, 0.0)
    t1 = tr.t + 0.06
    tr.fly_hop(6.0, 0.0).drive_to(10.0, 0.0)
    t2 = tr.t + 0.06
    tr.fly_hop(13.0, 0.0).drive_to(15.0, 0.0)
    run = tr.run(energy_set="t1", takeoff_plans=[
        {"t": round(t1, 6),
         "switches": plan((4, 0), (6, 0), alt=0.8) + plan((10, 0), (13, 0), 1.2, 1)},
        {"t": round(t2, 6), "switches": plan((10, 0), (13, 0), alt=1.2)},
    ])
    e, _ = ee.energy_for_run(run, config_dir=cfg)
    assert [h.distance_m for h in e.executed.hops] == pytest.approx([2.0, 3.0])
    assert [h.altitude_m for h in e.executed.hops] == [0.8, 1.2]
    assert e.flight_wh == pytest.approx(hop_wh(2.0, 0.8) + hop_wh(3.0, 1.2))
    assert e.executed.ground_m == pytest.approx(4.0 + 4.0 + 2.0)


def test_altitude_falls_back_to_last_plan_with_a_note(cfg):
    """takeoff_plans 가 없는 옛 기록 — 마지막 계획의 고도를 쓰되 그렇다고 남긴다."""
    tr = Track().drive_to(9.0, 0.0).fly_hop(11.0, 0.0).drive_to(19.0, 0.0)
    run = tr.run(energy_set="t1", mode_switches=plan((18.8, 0.0), (19.0, 0.0), alt=0.8))
    e, _ = ee.energy_for_run(run, config_dir=cfg)
    hop = e.executed.hops[0]
    assert (hop.altitude_m, hop.altitude_from) == (0.8, "last_plan")
    assert e.flight_wh == pytest.approx(hop_wh(2.0))
    assert any("마지막으로 받은 계획" in n and "떨어져" in n for n in e.executed.notes)


def test_hop_without_any_plan_leaves_flight_unknown(cfg):
    """고도를 알 수 없으면 비행·합은 모름으로 둔다 (고도 항을 0 으로 넣지 않는다)."""
    tr = Track().drive_to(9.0, 0.0).fly_hop(11.0, 0.0).drive_to(19.0, 0.0)
    e, why = ee.energy_for_run(tr.run(energy_set="t1"), config_dir=cfg)
    assert e is not None, why
    assert len(e.executed.hops) == 1 and e.executed.hops[0].altitude_m is None
    assert e.flight_wh is None and e.total_wh is None
    assert e.ground_wh == pytest.approx(G * 17.0)          # 9 m + 8 m — 지상 칸은 그대로 안다
    assert "?" in ee.describe(e)

    row = trial_summary.summarize(tr.run(energy_set="estimated_v1"), "proposed", 1)
    assert row["flight_energy_wh"] == trial_summary.UNKNOWN
    assert row["total_energy_wh"] == trial_summary.UNKNOWN
    assert row["ground_energy_wh"] == pytest.approx(0.03056 * 17.0, abs=1e-3)


def test_animate_backend_flight_uses_window_displacement(cfg):
    """animate 백엔드(조금씩 옮김): 뛴 걸음이 없어도 FLYING 까지 갔으면 비행이다."""
    tr = Track().drive_to(4.0, 0.0).state("TAKING_OFF").wait(5.0)
    tr.drive_to(5.0, 0.0, v=0.5)
    tr._put(0.35, 5.175, 0.0)                # 기록이 0.35 s 밀려 생긴 큰 걸음 하나
    tr.drive_to(6.0, 0.0, v=0.5).wait(4.0).state("FLYING").wait(0.02).state("GROUND")
    tr.drive_to(9.0, 0.0)
    run = tr.run(energy_set="t1", mode_switches=plan((4.0, 0.0), (6.0, 0.0)))
    e, _ = ee.energy_for_run(run, config_dir=cfg)
    assert len(e.executed.hops) == 1
    hop = e.executed.hops[0]
    assert hop.method == "window" and hop.distance_m == pytest.approx(2.0)
    assert e.executed.ground_m == pytest.approx(7.0)
    assert e.flight_wh == pytest.approx(hop_wh(2.0))
    assert any("순변위" in n for n in e.executed.notes)


# ---------------------------------------------------------------------------
# 물리 비행 (backend: gz_multicopter) — 높이가 있는 기록
# ---------------------------------------------------------------------------
def test_physical_flight_uses_flown_path(cfg):
    """실제로 날아간 기록: 뛴 걸음이 없다. 떠 있던 구간에 난 경로의 길이가 비행 거리다."""
    tr = Track(1.0, 3.0, z=0.0).drive_to(9.0, 3.0)
    t_up = tr.t + 0.06
    tr.fly_physical(11.0, 3.0, overshoot=0.1).drive_to(19.0, 3.1)
    run = tr.run(energy_set="t1", flight_backend="gz_multicopter",
                 takeoff_plans=[{"t": round(t_up, 6), "switches": plan((9.0, 3.0), (11.0, 3.0))}])
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is not None, why
    (hop,) = e.executed.hops
    assert hop.method == "flown"
    # 2.0 m 를 날고 0.1 m 지나쳤다 돌아왔다 (실제로 난 길이 2.2 m). 지나친 만큼도 난 거리로 잡되,
    # 되돌아선 자리에서는 떨림을 거르는 폭(PATH_DEADBAND_M)의 두 배까지 덜 잡힌다.
    assert 2.2 - 2 * ee.PATH_DEADBAND_M <= hop.distance_m <= 2.2
    assert hop.distance_m > 2.1
    assert hop.start == pytest.approx((9.0, 3.0)) and hop.end == pytest.approx((11.0, 3.0), abs=0.01)
    assert hop.peak_z_m == pytest.approx(0.8)
    # 떠 있던 시간: 이륙 5 + 순항 4 + 지나침 0.67 + 정지 1 + 하강 4.6 = 15.3 s 에서
    # 높이가 AIRBORNE_Z_M 아래인 이륙 첫 0.9 s 와 하강 끝 0.8 s 를 뺀 값
    assert hop.air_time_s == pytest.approx(13.6, abs=0.15)
    assert (hop.altitude_m, hop.altitude_from) == (0.8, "takeoff_plan")
    # 지상 거리에는 이륙 구간의 걸음이 하나도 안 들어간다 (변신하며 밀린 0.1 m 도)
    assert e.executed.ground_m == pytest.approx(8.0 + 8.0, abs=0.01)
    assert e.flight_wh == pytest.approx(hop_wh(hop.distance_m))
    assert e.executed.unconfirmed_takeoffs == 0 and e.executed.notes == []


def test_physical_flight_bent_route_is_longer_than_displacement(cfg):
    """공중 경로가 꺾이면 난 거리는 이착륙점 사이 직선보다 길다."""
    tr = Track(0.0, 0.0, z=0.0).drive_to(4.0, 0.0)
    tr.fly_physical(6.0, 0.0, via=[(5.0, 1.0)]).drive_to(9.0, 0.1)
    run = tr.run(energy_set="t1", mode_switches=plan((4.0, 0.0), (6.0, 0.0)))
    (hop,) = ee.executed(run).hops
    assert hop.method == "flown"
    assert hop.distance_m == pytest.approx(2 * math.sqrt(2), abs=0.03)
    assert math.dist(hop.start, hop.end) == pytest.approx(2.0, abs=0.01)


def test_hover_jitter_does_not_add_distance():
    """제자리에 떠 있는 동안의 떨림(걸음마다 1 mm)은 난 거리가 아니다."""
    tr = Track(0.0, 0.0, z=1.0).hover(10.0, jitter=0.001)
    pts = [(o[1], o[2]) for o in tr.odom]
    raw = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
    assert raw > 0.4                                      # 그대로 더하면 0.5 m 가 쌓인다
    assert ee.filtered_length(pts) == pytest.approx(0.0, abs=1e-6)
    line = [(0.01 * i, 0.0) for i in range(201)]          # 직선 2 m 는 그대로다
    assert ee.filtered_length(line) == pytest.approx(2.0)
    assert ee.filtered_length([]) == 0.0 and ee.filtered_length([(1.0, 1.0)]) == 0.0


def test_aborted_physical_flight_still_counts_what_it_flew(cfg):
    """떴다가 중단하고 내렸다 (FLYING 없이 GROUND): 난 만큼은 비행이다."""
    tr = Track(1.0, 3.0, z=0.0).drive_to(9.0, 3.0).state("STOPPING").wait(0.06).state("TAKING_OFF")
    t_up = tr.t
    tr.z = -0.11
    tr.wait(3.4).climb_to(0.8, 5.0).drive_to(10.0, 3.0, v=0.5).climb_to(-0.11, 4.6)
    tr.z = 0.0
    tr.wait(3.0).state("GROUND").drive_to(12.0, 3.0)
    run = tr.run(energy_set="t1",
                 takeoff_plans=[{"t": round(t_up, 6), "switches": plan((9.0, 3.0), (11.0, 3.0))}])
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is not None, why
    (hop,) = e.executed.hops
    assert hop.method == "flown" and hop.distance_m == pytest.approx(1.0, abs=0.01)
    assert e.executed.unconfirmed_takeoffs == 0
    assert any("끝까지 가지 못했다" in n for n in e.executed.notes)
    assert e.executed.ground_m == pytest.approx(8.0 + 2.0, abs=0.01)
    assert e.flight_wh == pytest.approx(hop_wh(hop.distance_m))


def test_record_ending_in_the_air_counts_the_flight_so_far(cfg):
    """기록이 떠 있는 채로 끝났다 (Nav2 가 목표 위에서 성공을 낸 옛 기록): 거기까지 난 거리로 센다.

    2026-11-30 scn_blocked · drone_only — 이 경우를 '확인되지 않은 이륙' 으로 읽어 18 m 비행을
    지상 주행으로 매겼다 (0.546 Wh).
    """
    tr = Track(1.0, 3.0, z=0.0).wait(0.5).state("TAKING_OFF")
    t_up = tr.t
    tr.z = -0.11
    tr.wait(3.4).climb_to(0.8, 5.0).drive_to(18.8, 3.0, v=0.5)
    run = tr.run(energy_set="t1",
                 takeoff_plans=[{"t": round(t_up, 6), "switches": plan((1.0, 3.0), (19.0, 3.0))}])
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is not None, why
    (hop,) = e.executed.hops
    assert hop.method == "flown" and hop.distance_m == pytest.approx(17.8, abs=0.02)
    assert e.executed.ground_m == pytest.approx(0.0, abs=1e-6)
    assert e.ground_wh == pytest.approx(0.0, abs=1e-6)
    assert any("기록이 지상 모드로 돌아오기 전에 끝났다" in n for n in e.executed.notes)


def test_flight_window_without_leaving_the_ground_falls_back(cfg):
    """높이 기록은 있지만 한 번도 뜨지 않았다 (옛 animate 식으로 옮겨진 경우) -> 구간 순변위."""
    tr = Track(z=0.0).drive_to(4.0, 0.0).state("TAKING_OFF").wait(5.0)
    tr.drive_to(6.0, 0.0, v=0.5).wait(4.0).state("FLYING").wait(0.02).state("GROUND")
    run = tr.run(energy_set="t1", mode_switches=plan((4.0, 0.0), (6.0, 0.0)))
    (hop,) = ee.executed(run).hops
    assert hop.method == "window" and hop.distance_m == pytest.approx(2.0)
    assert hop.air_time_s is None and hop.peak_z_m is None


def test_summary_distance_reads_records_with_height():
    """높이 칸이 붙은 odom 도 수평 거리는 같다 (칸 수로 odom 과 plan 을 가르던 곳)."""
    flat = Track(1.0, 3.0).drive_to(4.0, 7.0)
    tall = Track(1.0, 3.0, z=0.0).drive_to(4.0, 7.0)
    assert trial_summary.path_length(flat.odom) == pytest.approx(5.0)
    assert trial_summary.path_length(tall.odom) == pytest.approx(5.0)
    assert trial_summary.path_length([[0.0, 0.0, 0.0], [3.0, 4.0, 0.8]]) == pytest.approx(5.0)   # plan


def test_no_timeline_or_no_odom_is_unknown(cfg):
    run = Track().drive_to(5.0, 0.0).run(energy_set="t1")
    run["mode_timeline"] = []
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is None and "mode_timeline" in why
    del run["mode_timeline"]
    assert ee.energy_for_run(run, config_dir=cfg)[0] is None
    e, why = ee.energy_for_run({"energy_set": "t1", "mode_timeline": [[0, "GROUND"]], "odom": []},
                               config_dir=cfg)
    assert e is None and "odom" in why


def test_malformed_record_does_not_crash(cfg):
    run = {"energy_set": "t1", "mode_timeline": [[0.0, "GROUND"]], "odom": [[0.0, 1.0], [1.0]]}
    e, why = ee.energy_for_run(run, config_dir=cfg)
    assert e is None and "형식" in why


# ---------------------------------------------------------------------------
# 요약 CSV
# ---------------------------------------------------------------------------
def test_summary_columns_match_logging_config():
    """열 이름과 순서는 logging_config.yaml 이 정한다 — 바뀌면 안 된다."""
    schema = yaml.safe_load((PKG / "config" / "logging_config.yaml").read_text())
    want = schema["logging"]["ros__parameters"]["csv_schemas"]["trial_summary"]
    assert trial_summary.FIELDS == want


def test_record_appends_rows_with_energy(tmp_path):
    out = tmp_path / "sub" / "trial_summary.csv"
    tr = Track(1.0, 3.0).drive_to(9.0, 3.0).fly_hop(11.0, 3.0).drive_to(19.0, 3.0)
    run = tr.run(energy_set="estimated_v1", mode_switches=plan((9.0, 3.0), (11.0, 3.0)))
    first = trial_summary.record(run, out, "proposed")
    second = trial_summary.record(Track().drive_to(3.0, 0.0).run(), out, "smac2d")
    assert (first["trial_id"], second["trial_id"]) == (1, 2)

    with open(out, newline="") as f:
        reader = csv.DictReader(f)
        assert reader.fieldnames == trial_summary.FIELDS
        rows = list(reader)
    v1 = ee.load_coefficients("estimated_v1")
    assert float(rows[0]["ground_energy_wh"]) == pytest.approx(v1.ground_wh_per_m * 16.0, abs=1e-3)
    assert float(rows[0]["flight_energy_wh"]) == pytest.approx(v1.hop_energy(2.0, 0.8), abs=1e-3)
    assert float(rows[0]["total_energy_wh"]) == pytest.approx(
        float(rows[0]["ground_energy_wh"]) + float(rows[0]["flight_energy_wh"]), abs=2e-3)
    assert rows[0]["num_switches"] == "1" and rows[0]["total_distance_m"] == "18.0"
    # 세트 이름이 없는 기록: 에너지 세 칸만 빈다
    assert (rows[1]["total_energy_wh"], rows[1]["ground_energy_wh"],
            rows[1]["flight_energy_wh"]) == ("", "", "")
    assert rows[1]["planner"] == "smac2d" and rows[1]["total_distance_m"] == "3.0"


# ---------------------------------------------------------------------------
# 저장소의 Gazebo 기록 (2026-11-29, energy_set 이 없는 옛 형식)
# ---------------------------------------------------------------------------
def _recorded(name: str) -> dict:
    path = RESULTS / name
    if not path.is_file():
        pytest.skip(f"{name} 이 없다")
    return json.loads(path.read_text())


def test_recorded_blocked_run_is_close_to_planned_estimate():
    """scn_blocked · v1: 플래너의 첫 계획값은 4.17 Wh 였다."""
    e, why = ee.energy_for_run(_recorded("sim_scn_blocked_estimated_v1.json"),
                               fallback_set="estimated_v1")
    assert e is not None, why
    assert len(e.executed.hops) == 1
    hop = e.executed.hops[0]
    assert hop.method == "jump" and hop.distance_m == pytest.approx(1.915, abs=0.01)
    assert hop.start == pytest.approx((9.01, 2.90), abs=0.02)     # 실제로 넘은 바리케이드 앞
    assert hop.altitude_m == 0.8
    assert e.total_wh == pytest.approx(4.17, abs=0.10)
    assert e.total_wh == pytest.approx(e.ground_wh + e.flight_wh)


def test_recorded_short_detour_run_has_no_flight_energy():
    """scn_short_detour · v1: 스쳐 간 비행 계획이 기록에 남아 있지만 이륙은 없었다 (0.57 Wh)."""
    run = _recorded("sim_scn_short_detour_estimated_v1.json")
    assert run["mode_switches"], "이 기록에는 실행되지 않은 비행 계획이 남아 있어야 한다"
    e, why = ee.energy_for_run(run, fallback_set="estimated_v1")
    assert e is not None, why
    assert e.executed.hops == [] and e.flight_wh == 0.0
    assert e.total_wh == pytest.approx(0.57, abs=0.03)

    row = trial_summary.summarize(run, "proposed", 27, energy_set="estimated_v1")
    assert row["num_switches"] == 0 and row["flight_energy_wh"] == 0.0     # 예전에는 2.62
    assert row["total_energy_wh"] == row["ground_energy_wh"] == pytest.approx(0.559, abs=1e-3)


# ---------------------------------------------------------------------------
# 플래너 이름 · record_run 의 인자
# ---------------------------------------------------------------------------
PLANNER_NAMES = ["proposed", "rover_only", "drone_only", "shortest_hybrid", "smac2d"]


@pytest.mark.parametrize("name", PLANNER_NAMES)
def test_planner_name_is_accepted_and_written(name, tmp_path, monkeypatch):
    """요약의 planner 열에 여섯 이름이 모두 들어간다 (trial_summary --planner)."""
    assert name in trial_summary.PLANNERS
    src = tmp_path / "run.json"
    src.write_text(json.dumps(Track().drive_to(4.0, 0.0).run(energy_set="estimated_v1")))
    out = tmp_path / "s.csv"
    monkeypatch.setattr(sys, "argv", ["trial_summary.py", str(src), "--out", str(out),
                                      "--planner", name])
    trial_summary.main()
    with open(out, newline="") as f:
        (row,) = list(csv.DictReader(f))
    # 어느 방식이든 에너지는 그 실행의 세트(여기서는 estimated_v1)로 매긴다
    assert row["planner"] == name
    assert float(row["total_energy_wh"]) == pytest.approx(0.03056 * 4.0, abs=1e-3)


def test_unknown_planner_name_is_rejected(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["trial_summary.py", "x.json", "--planner", "astar"])
    with pytest.raises(SystemExit):
        trial_summary.main()


def test_record_run_arguments():
    """record_run 이 --energy 와 여섯 플래너 이름을 받는다 (ROS 가 있는 곳에서만 돈다)."""
    pytest.importorskip("rclpy")
    import subprocess
    r = subprocess.run([sys.executable, str(PKG / "drobot_experiments" / "record_run.py"),
                        "--help"], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    assert "--energy" in r.stdout
    for name in PLANNER_NAMES:
        assert name in r.stdout


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
