#!/usr/bin/env python3
"""실행한 궤적에 플래너의 에너지 모델을 적용한다 — 실행 한 번의 에너지 (모델 값).

★ 측정값이 아니다 ★
    여기서 나오는 Wh 는 전류·전압을 잰 것이 아니다. 플래너가 경로를 고를 때 쓰는
    에너지 모델(energy_params*.yaml)을 '계획한 경로' 가 아니라 '실제로 간 궤적' 에
    다시 적용한 값이다. INA226 실측이 붙기 전까지 trial_summary.csv 의 에너지
    세 칸은 이 값으로 채운다. 결과에 쓸 때는 "모델로 매긴 실행 에너지" 라고 밝힐 것.

왜 계획값을 그대로 쓰지 않나
    예전에는 flight_energy_wh 를 '마지막으로 받은 전환 계획' 의 이착륙 에너지 합으로
    채웠다. 플래너는 주행 중 계속 재계획하고, 그중 한 번 스쳐 간 비행 계획이 남으면
    이륙을 한 번도 안 했는데 비행 에너지가 찍혔다 (2026-11-29, trial 27·31 의 2.62 Wh).
    실행 에너지는 실행 기록에서 나와야 한다.

무엇을 실행으로 보나 — record_run 의 JSON 만 본다
    지상   /odom 궤적의 누적 길이에서 비행으로 건너뛴 거리를 뺀 것.
    비행   mode_timeline 의 TAKING_OFF 마다 그 구간(다음 GROUND 까지)의 odom 을 본다.
           운동학 재생 (backend: sim)
               mode_manager 의 hop 백엔드는 로봇을 착륙점으로 한 번에 옮기므로 위치가 한 걸음에
               뛴다. 그 걸음이 비행이고, 그 길이가 비행 거리다.
           물리 비행 (backend: gz_multicopter, 2026-11-30)
               가상 로터로 실제로 날아가므로 뛰는 걸음이 없다. odom 의 높이(z)로 떠 있던
               구간을 찾고, 그 사이에 실제로 난 수평 경로의 길이를 비행 거리로 쓴다
               (착륙점을 지나쳤다 돌아온 만큼도 들어간다). 높이가 없는 옛 기록은 구간의
               순변위로 떨어진다.
               뜬 것이 확인되면 FLYING 까지 가지 못했어도(비행 중 중단하고 내림, 기록이 떠 있는
               채로 끝남) 비행으로 센다 — 난 만큼은 쓴 것이다.
           TAKING_OFF 가 있어도 뜨지도 뛰지도 않았고 FLYING 도 없었으면 이륙에 실패한
           것이므로 세지 않는다. 계획에 무엇이 있었든 실행하지 않은 비행의 에너지는 0 이다.

모델 — drobot_hybrid_planner 의 EnergyModel 과 같은 식
    (src/drobot_hybrid_planner/src/energy_model.cpp, benchmark/cost/energy.py)
        지상       ground_mode.energy_per_meter x 주행 거리               groundMove
        이륙       takeoff_energy + energy_per_altitude_meter x 고도       takeoff
        수평 비행  air_mode.energy_per_meter x 비행 거리                   airMoveHorizontal
        착륙       landing_energy + energy_per_altitude_meter x 고도       landing
        낮은 턱    step_over 표에서 읽은 값 x 밟고 올라선 횟수              stepOver
    턱은 세트에 step_over 가 켜져 있을 때만 센다 (2026-12-01). 지상으로 간 궤적이 지나간 칸들의
    높이를 그 월드의 prior map(.heightmap)에서 읽어, 이웃한 칸 사이에 min_rise 이상 올라선
    자리마다 한 번 더한다 — 플래너가 격자 걸음마다 세는 것과 같은 규칙이다. 높이맵을 못 찾으면
    세지 않고 notes 에 남긴다. 턱 에너지는 지상 에너지(ground_wh)에 들어가고 step_wh 에 따로 남긴다.
    고도는 플래너가 전환 계획에 적은 비행 고도(flight_altitude)다. 착륙에도 고도 항을
    매기는 것은 플래너 설정(apply_altitude_cost_to_landing: true)과 같다.

플래너의 계획값과 달라지는 곳 (알고 쓸 것)
    - ground effect 배수(지형 윗면에서 0.5 m 안이면 x1.15)는 넣지 않는다. JSON 에
      지형 높이가 없다. 플래너도 스무딩한 비행 구간의 양 끝이 바닥 위면 이 배수를
      매기지 않으므로 (scn_blocked 의 첫 계획 4.17 Wh 가 배수 없이 맞는다) 상자 하나를
      곧게 넘는 비행에서는 차이가 없다. 공중 경유점이 장애물 위에 찍히는 경로에서는
      플래너 쪽이 그만큼 크다.
    - 변신(암 회전) 중에 몸체가 0.1 m 쯤 밀린다. 바퀴로 간 것은 아니지만 odom 길이라
      운동학 재생 기록에서는 지상 거리에 들어간다 (v1 세트로 0.006 Wh 쯤). 물리 비행 기록에서는
      이륙 구간(변신 포함)의 걸음을 전부 지상 거리에서 빼므로 들어가지 않는다.
    - 물리 비행은 계획보다 오래 떠 있다 (가감속, 착륙점 위 정지, 높이에 따라 달라지는 하강 —
      1.9 m 비행에 계획 12.9 s, 실행 16 s 쯤). 여기서 매기는 값은 여전히 '거리 x 계수 + 이착륙
      고정값' 이라 그 시간 차는 들어가지 않는다. 뜬 시간은 Hop.air_time_s 에 남긴다.
    - idle_power 보정이 켜진 세트는 계산하지 않는다 (지금은 모든 세트가 꺼져 있다).
    - 변신 에너지와 제자리 회전 에너지는 플래너 모델에 없으므로 여기에도 없다.

왜 ROS 를 import 하지 않나
    JSON 과 yaml 만 있으면 되는 계산이다. 떼어두면 이미 받아둔 기록으로 바로 검증하고,
    계수가 바뀌었을 때 시뮬 없이 다시 계산할 수 있다.

사용법 (저장소 루트에서)
    python3 src/drobot_experiments/drobot_experiments/executed_energy.py \\
        benchmark/results/sim_scn_*_estimated_v1.json --energy estimated_v1
    --energy 는 JSON 에 세트 이름(energy_set)이 없는 옛 기록에만 쓰인다.
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

# mode_manager 가 /mode_state 로 내는 상태 이름 (switch_tracker.py 와 같은 값)
GROUND, TAKING_OFF, FLYING = "GROUND", "TAKING_OFF", "FLYING"
# drobot_msgs/ModeSwitchPoint.GROUND_TO_AIR
SWITCH_TAKEOFF = 0

# 한 걸음이 이만큼은 뛰어야 '한 번에 옮긴 것' 으로 본다.
#   주행 중 odom 한 걸음은 0.008 m (0.4 m/s, 50 Hz) 이고, 비행 구간 안에서는 지상 속도가
#   1 % 로 묶여 있어 그보다도 작다. 기록된 비행의 걸음은 1.9 ~ 2.0 m 였다.
JUMP_MIN_M = 0.10
# 그 걸음이 구간 순변위의 이만큼은 돼야 한다. animate 백엔드(20 Hz 로 조금씩 옮김)에서
# 기록이 잠깐 밀려 생긴 큰 걸음 하나를 비행 전체로 읽지 않게.
JUMP_NET_RATIO = 0.5
# 이륙 때 남긴 계획 스냅샷(takeoff_plans)과 mode_timeline 의 시각을 맞출 때의 허용 차
SNAPSHOT_MATCH_S = 0.05
# 물리 비행 — 높이가 이보다 크면 떠 있는 것으로 본다. 바닥에서 base_footprint 의 z 는
# 로버 자세 0.00, 드론 자세(팔 편) -0.11 이다 (flight_controller.py).
AIRBORNE_Z_M = 0.05
# 난 경로의 길이를 잴 때, 마지막으로 센 점에서 이만큼 벗어난 점만 센다. 50 Hz 기록의 걸음을
# 그대로 더하면 제자리에 떠 있는 동안의 떨림(걸음마다 1 mm 안팎)이 쌓인다.
PATH_DEADBAND_M = 0.05

_SET_NAME = re.compile(r"^[A-Za-z0-9_]+$")


class EnergyUnavailable(Exception):
    """에너지를 계산할 수 없는 이유. 요약의 에너지 칸을 비워 두는 경우다."""


# ---------------------------------------------------------------------------
# 계수 — energy_params*.yaml
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class StepOver:
    """낮은 턱을 밟고 올라설 때 한 번 더하는 값 — energy_params*.yaml 의 step_over 표.

    플래너(EnergyModel::stepOver)와 같은 식이다. 표의 높이 사이는 직선으로 잇고, 첫 높이 아래는
    0 에서 첫 점까지 직선, 마지막 높이 위는 마지막 값이다. min_rise 보다 작은 오름과 내림은 0 이다.
    """

    min_rise: float
    heights: tuple[float, ...]
    energy_wh: tuple[float, ...]
    extra_time_s: tuple[float, ...]

    def __post_init__(self):
        n = len(self.heights)
        ok = (n > 0 and len(self.energy_wh) == n and len(self.extra_time_s) == n
              and self.min_rise >= 0.0
              and all(h > (self.heights[i - 1] if i else 0.0) for i, h in enumerate(self.heights))
              and all(v >= 0.0 for v in self.energy_wh + self.extra_time_s))
        if not ok:
            raise ValueError("step_over 표가 잘못됐다 (길이가 같고, 높이는 커지는 순서, 값은 0 이상)")

    def _read(self, rise: float, values: tuple[float, ...]) -> float:
        if rise < self.min_rise or rise <= 0.0:
            return 0.0
        h = self.heights
        if rise <= h[0]:
            return values[0] * rise / h[0]
        if rise >= h[-1]:
            return values[-1]
        j = bisect.bisect_right(h, rise)          # h[j-1] <= rise < h[j]
        k = (rise - h[j - 1]) / (h[j] - h[j - 1])
        return values[j - 1] + k * (values[j] - values[j - 1])

    def energy(self, rise: float) -> float:
        """높이 rise (m) 를 한 번 올라서는 에너지 (Wh)."""
        return self._read(rise, self.energy_wh)

    def extra_time(self, rise: float) -> float:
        """그때 평지보다 더 드는 시간 (s)."""
        return self._read(rise, self.extra_time_s)

    def with_drive_power(self, old_w: float, new_w: float) -> "StepOver":
        """주행 전력만 바꾼 세트의 표 — 에너지 가운데 '주행 전력 x 추가 시간' 몫만 달라진다."""
        return StepOver(self.min_rise, self.heights,
                        tuple(max(0.0, e + (new_w - old_w) * dt / 3600.0)
                              for e, dt in zip(self.energy_wh, self.extra_time_s)),
                        self.extra_time_s)


@dataclass(frozen=True)
class Coefficients:
    """실행 에너지에 쓰는 계수. 플래너가 읽는 것과 같은 파일에서 온다."""

    set_name: str
    ground_wh_per_m: float
    air_wh_per_m: float
    takeoff_wh: float
    landing_wh: float
    wh_per_altitude_m: float
    # 플래너 기본값이 true 다 (energy_model.hpp, nav2_params_hybrid*.yaml,
    # benchmark_assumptions.yaml). energy_params*.yaml 에 이 키가 있으면 그 값을 따른다.
    altitude_cost_on_landing: bool = True
    # 낮은 턱 밟고 지나가기 — 세트에 step_over 가 켜져 있을 때만 있다
    step_over: StepOver | None = None

    def takeoff_energy(self, altitude_m: float) -> float:
        return self.takeoff_wh + self.wh_per_altitude_m * altitude_m

    def landing_energy(self, altitude_m: float) -> float:
        extra = self.wh_per_altitude_m * altitude_m if self.altitude_cost_on_landing else 0.0
        return self.landing_wh + extra

    def hop_energy(self, distance_m: float, altitude_m: float) -> float:
        """이륙 + 수평 비행 + 착륙."""
        return (self.takeoff_energy(altitude_m) + self.air_wh_per_m * distance_m
                + self.landing_energy(altitude_m))


def default_config_dir() -> Path | None:
    """energy_params*.yaml 이 있는 폴더.

    소스 트리의 src/drobot_hybrid_planner/config 를 먼저 찾는다 (--symlink-install 이면
    이 파일이 소스를 가리킨다). 복사 설치본이면 install 의 share 쪽으로 떨어진다.
    """
    here = Path(__file__).resolve()
    for p in here.parents:
        for cand in (p / "drobot_hybrid_planner" / "config",
                     p / "drobot_hybrid_planner" / "share" / "drobot_hybrid_planner" / "config"):
            if (cand / "energy_params.yaml").is_file():
                return cand
    return None


def config_file(set_name: str, config_dir: Path | str | None = None) -> Path:
    """세트 이름 -> 파일. default 는 energy_params.yaml, 나머지는 energy_params_<이름>.yaml.

    launch 의 energy:= 인자, sync.sh 의 DROBOT_ENERGY 와 같은 이름이다.
    """
    if not isinstance(set_name, str) or not _SET_NAME.match(set_name):
        raise EnergyUnavailable(f"에너지 세트 이름이 이상하다 ({set_name!r})")
    base = Path(config_dir) if config_dir is not None else default_config_dir()
    if base is None:
        raise EnergyUnavailable("energy_params*.yaml 이 있는 폴더를 찾지 못했다")
    name = "energy_params.yaml" if set_name == "default" else f"energy_params_{set_name}.yaml"
    return base / name


def known_sets(config_dir: Path | str | None = None) -> list[str]:
    """파일이 있는 세트 이름들."""
    base = Path(config_dir) if config_dir is not None else default_config_dir()
    if base is None:
        return []
    out = ["default"] if (base / "energy_params.yaml").is_file() else []
    out += sorted(p.stem[len("energy_params_"):] for p in base.glob("energy_params_*.yaml"))
    return out


def _read_step_over(block) -> StepOver | None:
    """energy_params 의 step_over 블록 -> 표. 블록이 없거나 꺼져 있으면 None."""
    if not block or not block.get("enabled", False):
        return None
    return StepOver(min_rise=float(block.get("min_rise", 0.015)),
                    heights=tuple(float(v) for v in block["heights"]),
                    energy_wh=tuple(float(v) for v in block["energy_wh"]),
                    extra_time_s=tuple(float(v) for v in block["extra_time_s"]))


def load_coefficients(set_name: str, config_dir: Path | str | None = None) -> Coefficients:
    """세트 이름으로 계수를 읽는다. 못 읽으면 EnergyUnavailable."""
    path = config_file(set_name, config_dir)
    if not path.is_file():
        raise EnergyUnavailable(f"에너지 세트 '{set_name}' 의 파일이 없다 ({path.name})")
    try:
        import yaml   # 계수가 필요할 때만 — 없어도 기록(record_run)은 돌아야 한다
    except ImportError as e:
        raise EnergyUnavailable("PyYAML 이 없어 계수를 읽지 못한다") from e
    try:
        with open(path) as f:
            p = yaml.safe_load(f)["energy_model"]["ros__parameters"]
        ms = p["mode_switch"]
        coeff = Coefficients(
            set_name=set_name,
            ground_wh_per_m=float(p["ground_mode"]["energy_per_meter"]),
            air_wh_per_m=float(p["air_mode"]["energy_per_meter"]),
            takeoff_wh=float(ms["takeoff_energy"]),
            landing_wh=float(ms["landing_energy"]),
            wh_per_altitude_m=float(ms["energy_per_altitude_meter"]),
            altitude_cost_on_landing=bool(p.get("apply_altitude_cost_to_landing", True)),
            step_over=_read_step_over(p.get("step_over")),
        )
        idle_on = bool((p.get("idle_power") or {}).get("enabled", False))
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as e:
        raise EnergyUnavailable(
            f"{path.name} 을 읽지 못했다 ({type(e).__name__}: {e})") from e
    if idle_on:
        # 플래너(C++)는 idle 보정이 켜지면 주행·비행 에너지에서 대기 전력을 뺀다.
        # 그 값은 '배터리에서 빠진 에너지' 가 아니라서 그대로 요약에 적으면 안 된다.
        # 지금은 모든 세트가 꺼져 있다. 켜는 날 무엇을 적을지 정하고 여기를 고칠 것.
        raise EnergyUnavailable(
            f"{path.name} 의 idle_power 보정이 켜져 있다 — 이 계산은 그 경우를 다루지 않는다")
    return coeff


# ---------------------------------------------------------------------------
# 높이맵 — 턱 에너지를 매길 때만 쓴다
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class HeightMap:
    """prior map (.heightmap) — 칸마다 지형 높이 (m). 전역 지도가 시작할 때 심는 것과 같은 파일이다."""

    nx: int
    ny: int
    res: float
    ox: float
    oy: float
    rows: tuple          # rows[iy][ix]

    def cell(self, x: float, y: float) -> tuple[int, int] | None:
        ix, iy = math.floor((x - self.ox) / self.res), math.floor((y - self.oy) / self.res)
        return (ix, iy) if 0 <= ix < self.nx and 0 <= iy < self.ny else None

    def height(self, cell: tuple[int, int]) -> float:
        return self.rows[cell[1]][cell[0]]


def default_maps_dir() -> Path | None:
    """<월드>.heightmap 이 있는 폴더 — 소스 트리의 drobot_description/maps 를 먼저 찾는다."""
    here = Path(__file__).resolve()
    for p in here.parents:
        for cand in (p / "drobot_description" / "maps",
                     p / "drobot_description" / "share" / "drobot_description" / "maps"):
            if cand.is_dir():
                return cand
    return None


def load_heightmap(world, maps_dir: Path | str | None = None) -> HeightMap | None:
    """월드 이름 -> prior map. 파일이 없거나 읽지 못하면 None."""
    if not isinstance(world, str) or not re.match(r"^[A-Za-z0-9_.\-]+$", world):
        return None
    base = Path(maps_dir) if maps_dir is not None else default_maps_dir()
    if base is None:
        return None
    try:
        lines = [ln for ln in (base / f"{world}.heightmap").read_text().splitlines()
                 if ln.strip() and not ln.lstrip().startswith("#")]
        nx, ny, res, ox, oy = lines[0].split()
        rows = tuple(tuple(float(v) for v in ln.split()) for ln in lines[1:1 + int(ny)])
        if len(rows) != int(ny) or any(len(r) != int(nx) for r in rows):
            return None
        return HeightMap(int(nx), int(ny), float(res), float(ox), float(oy), rows)
    except (OSError, ValueError, IndexError):
        return None


def step_rises(track, hm: HeightMap, min_rise: float) -> list[float]:
    """지상 궤적이 지나간 칸들의 높이에서, 이웃한 칸 사이에 min_rise 이상 올라선 값들 (m).

    플래너가 격자 걸음마다 세는 것(ProblemSpec::groundEdge)과 같은 규칙이다. 제자리 떨림이 칸 경계를
    오가며 여러 번 세지 않게 PATH_DEADBAND_M 넘게 움직인 점만 잇고, 그 사이는 반 칸 간격으로 본다.
    """
    pts = [track[0]]
    for p in track[1:]:
        if math.dist(pts[-1], p) >= PATH_DEADBAND_M:
            pts.append(p)
    if pts[-1] != track[-1]:
        pts.append(track[-1])
    rises: list[float] = []
    last_cell = hm.cell(*pts[0])
    last_h = hm.height(last_cell) if last_cell is not None else None
    for a, b in zip(pts, pts[1:]):
        n = max(1, math.ceil(math.dist(a, b) / (hm.res / 2.0)))
        for i in range(1, n + 1):
            c = hm.cell(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
            if c is None or c == last_cell:
                continue
            h = hm.height(c)
            if last_h is not None and h - last_h >= min_rise:
                rises.append(h - last_h)
            last_cell, last_h = c, h
    return rises


# ---------------------------------------------------------------------------
# 궤적에서 읽는 것 — 세트와 무관하다
# ---------------------------------------------------------------------------
@dataclass
class Hop:
    """실제로 수행한 비행 한 구간."""

    t_takeoff: float                 # TAKING_OFF 시각 (기록 시작 기준 s)
    start: tuple[float, float]       # 뛰기 직전 위치
    end: tuple[float, float]         # 뛴 직후 위치
    distance_m: float
    # jump   — 위치가 한 걸음에 뛴 것을 찾았다 (hop 백엔드 — 운동학 재생)
    # flown  — 높이 기록에서 떠 있던 구간을 찾았다 (물리 비행). 그 사이에 난 경로의 길이를 쓴다
    # window — 뛴 걸음도 높이 기록도 없지만 FLYING 까지 갔다 (animate 백엔드, 옛 기록). 구간 순변위를 쓴다
    method: str
    altitude_m: float | None = None
    # takeoff_plan — 이륙할 때 유효하던 계획 (record_run 이 남긴 takeoff_plans)
    # last_plan    — 마지막으로 받은 계획 (옛 기록). 실행한 계획이 아닐 수 있다
    altitude_from: str = ""
    energy_wh: float | None = None   # 세트를 적용한 뒤 채워진다
    # 물리 비행(flown)에서만 채운다 — 떠 있던 시간과 가장 높이 올라간 높이 (기록된 값)
    air_time_s: float | None = None
    peak_z_m: float | None = None


@dataclass
class Executed:
    """실행 기록에서 읽은 사실."""

    path_m: float                    # odom 누적 길이 (비행으로 뛴 거리 포함)
    ground_m: float                  # 그중 지상으로 간 거리
    hops: list[Hop] = field(default_factory=list)
    # TAKING_OFF 까지 갔지만 비행이 확인되지 않은 횟수 (이륙 실패, 기록이 중간에 끝남)
    unconfirmed_takeoffs: int = 0
    notes: list[str] = field(default_factory=list)
    # 지상으로 간 점들 — 비행에 쓴 걸음에서 끊은 토막들 [(x, y), ...]. 턱 에너지를 매길 때 쓴다
    ground_tracks: list[list[tuple[float, float]]] = field(default_factory=list)

    @property
    def air_m(self) -> float:
        return sum(h.distance_m for h in self.hops)


@dataclass
class ExecutedEnergy:
    """실행 에너지 (모델 값, Wh)."""

    set_name: str
    executed: Executed
    ground_wh: float
    # 비행 고도를 알 수 없는 비행이 있으면 None — 0 으로 두면 고도 항이 조용히 빠진다
    flight_wh: float | None
    total_wh: float | None
    # 낮은 턱을 밟고 올라선 값 — ground_wh 에 이미 들어 있다 (따로 보려고 남긴다)
    step_wh: float = 0.0
    step_rises_m: tuple[float, ...] = ()


def _flight_windows(timeline) -> list[tuple[float, float | None, bool]]:
    """TAKING_OFF 마다 (시작 시각, 끝 시각, FLYING 을 거쳤나).

    끝은 다음 GROUND 다. 기록이 그 전에 끝났으면 None.
    FLYING 은 mode_manager 가 백엔드의 비행이 성공했을 때만 낸다 (실패하면 바로 GROUND).
    """
    wins = []
    i, n = 0, len(timeline)
    while i < n:
        t0, state = float(timeline[i][0]), timeline[i][1]
        if state != TAKING_OFF:
            i += 1
            continue
        flew, t1 = False, None
        j = i + 1
        while j < n:
            sj = timeline[j][1]
            if sj == FLYING:
                flew = True
            elif sj in (GROUND, TAKING_OFF):
                t1 = float(timeline[j][0])
                break
            j += 1
        wins.append((t0, t1, flew))
        i = j          # GROUND 면 다음 바퀴에서 넘어가고, TAKING_OFF 면 새 구간이 된다
    return wins


def _planned_altitude(switches, xy) -> tuple[float, float] | None:
    """전환 계획에서 xy 에 가장 가까운 이륙점의 (비행 고도, 그 이륙점까지 거리)."""
    ups = [s for s in switches if int(s.get("type", -1)) == SWITCH_TAKEOFF] or list(switches)
    best = None
    for s in ups:
        try:
            alt, d = float(s["altitude"]), math.dist(xy, (float(s["x"]), float(s["y"])))
        except (KeyError, TypeError, ValueError):
            continue
        if best is None or d < best[1]:
            best = (alt, d)
    return best


def filtered_length(points, deadband: float = PATH_DEADBAND_M) -> float:
    """떨림을 걸러 낸 경로 길이 — 마지막으로 센 점에서 deadband 넘게 벗어난 점만 센다."""
    if len(points) < 2:
        return 0.0
    total, anchor = 0.0, points[0]
    for p in points[1:]:
        d = math.dist(anchor, p)
        if d >= deadband:
            total += d
            anchor = p
    return total + math.dist(anchor, points[-1])


def _airborne_span(z, lo: int, hi: int) -> tuple[int, int] | None:
    """기록 칸 lo..hi 에서 떠 있던 처음과 끝 (칸 번호). 뜬 적이 없으면 None."""
    up = [i for i in range(lo, hi + 1) if z[i] > AIRBORNE_Z_M]
    return (up[0], up[-1]) if up else None


def _hop_altitude(run: dict, t_takeoff: float, xy, notes: list[str]) -> tuple[float | None, str]:
    """이 비행의 고도를 기록된 전환 계획에서 읽는다."""
    for snap in run.get("takeoff_plans") or []:
        try:
            same = abs(float(snap["t"]) - t_takeoff) <= SNAPSHOT_MATCH_S
        except (KeyError, TypeError, ValueError):
            continue
        if same:
            found = _planned_altitude(snap.get("switches") or [], xy)
            if found is not None:
                return found[0], "takeoff_plan"
    # 옛 기록에는 '마지막으로 받은 계획' 뿐이다. 착륙 뒤 재계획에서 스쳐 간 다른 계획일 수
    # 있으므로 (scn_blocked 기록이 그렇다 — 목표 앞 0.2 m 짜리) 어디서 왔는지 남긴다.
    found = _planned_altitude(run.get("mode_switches") or [], xy)
    if found is None:
        notes.append(f"t={t_takeoff:.1f}s 비행의 고도를 알 수 없다 (기록된 전환 계획이 없다)")
        return None, ""
    alt, d = found
    where = "" if d <= 1.0 else f" — 그 계획의 이륙점은 여기서 {d:.1f} m 떨어져 있다"
    notes.append(f"t={t_takeoff:.1f}s 비행의 고도 {alt:.2f} m 는 마지막으로 받은 계획에서 읽었다{where}")
    return alt, "last_plan"


def executed(run: dict) -> Executed:
    """record_run 의 JSON 에서 실제로 간 거리와 수행한 비행을 읽는다."""
    odom = run.get("odom") or []
    timeline = run.get("mode_timeline") or []
    if len(odom) < 2:
        raise EnergyUnavailable("odom 기록이 없다")
    if not timeline:
        # mode_manager 는 odom 을 받을 때마다 상태를 내므로 정상 실행이면 최소한 GROUND 는 있다.
        # 비어 있으면 이륙을 했는지 알 길이 없다 (옛 기록에는 odom 이 뛴 것도 있다).
        raise EnergyUnavailable("mode_timeline 이 없다 — 비행을 했는지 알 수 없다")

    t = [float(o[0]) for o in odom]
    xy = [(float(o[1]), float(o[2])) for o in odom]
    # 높이는 다섯째 칸이다 (record_run, 2026-11-30 부터). 옛 기록에는 없다.
    z = [float(o[4]) for o in odom] if all(len(o) >= 5 for o in odom) else None
    step = [math.dist(xy[i], xy[i + 1]) for i in range(len(xy) - 1)]
    ex = Executed(path_m=sum(step), ground_m=0.0)
    air_removed = 0.0          # 지상 거리에서 뺄 길이
    used: set[int] = set()     # 이미 어느 비행의 걸음으로 쓴 것

    for t0, t1, flew in _flight_windows(timeline):
        # 구간과 겹치는 걸음들 — 걸음 k 는 t[k] .. t[k+1] 사이다.
        # 경계를 걸친 걸음도 넣는다: 뛴 걸음이 GROUND 시각을 걸쳐 기록될 수 있다.
        lo = max(0, bisect.bisect_right(t, t0) - 1)
        hi = len(step) - 1 if t1 is None else min(len(step) - 1, bisect.bisect_left(t, t1) - 1)
        ks = [k for k in range(lo, hi + 1) if k not in used]
        if not ks:
            ex.unconfirmed_takeoffs += 1
            continue
        k_max = max(ks, key=lambda k: step[k])
        net = math.dist(xy[lo], xy[hi + 1])
        span = _airborne_span(z, lo, hi + 1) if z is not None else None

        if span is not None:
            # 실제로 떴다 (물리 비행). 떠 있던 구간에 난 경로의 길이가 비행 거리다.
            # 구간 안의 걸음은 전부 지상 거리에서 뺀다 (변신 중 밀린 것 포함).
            a, b = span
            used.update(ks)
            air_removed += sum(step[k] for k in ks)
            hop = Hop(t0, xy[a], xy[b], filtered_length(xy[a:b + 1]), "flown",
                      air_time_s=t[b] - t[a], peak_z_m=max(z[a:b + 1]))
            if t1 is None:
                ex.notes.append(f"t={t0:.1f}s 비행은 기록이 지상 모드로 돌아오기 전에 끝났다 — "
                                f"거기까지 난 {hop.distance_m:.2f} m 로 잡았다")
            elif not flew:
                ex.notes.append(f"t={t0:.1f}s 비행은 끝까지 가지 못했다 (중단하고 내림) — "
                                f"난 {hop.distance_m:.2f} m 는 비행으로 센다")
        elif step[k_max] >= JUMP_MIN_M and step[k_max] >= JUMP_NET_RATIO * net:
            used.add(k_max)
            hop = Hop(t0, xy[k_max], xy[k_max + 1], step[k_max], "jump")
            air_removed += step[k_max]
        elif flew:
            # 뜨지도 한 걸음에 뛰지도 않았지만 비행을 끝냈다 — 백엔드가 조금씩 옮긴 것이다 (animate,
            # 높이가 없는 옛 기록). 구간 안의 걸음은 전부 비행으로 보고 지상 거리에서 뺀다.
            used.update(ks)
            air_removed += sum(step[k] for k in ks)
            hop = Hop(t0, xy[lo], xy[hi + 1], net, "window")
            ex.notes.append(
                f"t={t0:.1f}s 비행은 위치가 한 번에 뛴 곳이 없어 구간 순변위 {net:.2f} m 로 잡았다")
        else:
            ex.unconfirmed_takeoffs += 1
            continue

        hop.altitude_m, hop.altitude_from = _hop_altitude(run, t0, xy[lo], ex.notes)
        ex.hops.append(hop)

    if ex.unconfirmed_takeoffs:
        ex.notes.append(
            f"TAKING_OFF {ex.unconfirmed_takeoffs} 회는 비행이 확인되지 않아 세지 않았다")
    ex.ground_m = max(0.0, ex.path_m - air_removed)
    track: list[tuple[float, float]] = []
    for k in range(len(step)):
        if k in used:
            if len(track) > 1:
                ex.ground_tracks.append(track)
            track = []
        else:
            if not track:
                track.append(xy[k])
            track.append(xy[k + 1])
    if len(track) > 1:
        ex.ground_tracks.append(track)
    return ex


# ---------------------------------------------------------------------------
# 에너지
# ---------------------------------------------------------------------------
def energy(run: dict, coeff: Coefficients, heightmap: HeightMap | None = None) -> ExecutedEnergy:
    """실행 기록에 계수를 적용한다. 턱 에너지는 세트에 step_over 가 있고 높이맵을 받았을 때만 센다."""
    ex = executed(run)
    rises: list[float] = []
    if coeff.step_over is not None and heightmap is not None:
        for track in ex.ground_tracks:
            rises += step_rises(track, heightmap, coeff.step_over.min_rise)
    step_wh = sum(coeff.step_over.energy(r) for r in rises) if rises else 0.0
    ground_wh = coeff.ground_wh_per_m * ex.ground_m + step_wh
    flight_wh: float | None = 0.0
    for h in ex.hops:
        if h.altitude_m is None:
            flight_wh = None
            continue
        h.energy_wh = coeff.hop_energy(h.distance_m, h.altitude_m)
        if flight_wh is not None:
            flight_wh += h.energy_wh
    total_wh = None if flight_wh is None else ground_wh + flight_wh
    return ExecutedEnergy(coeff.set_name, ex, ground_wh, flight_wh, total_wh, step_wh, tuple(rises))


def energy_for_run(run: dict, fallback_set: str | None = None,
                   config_dir: Path | str | None = None,
                   maps_dir: Path | str | None = None
                   ) -> tuple[ExecutedEnergy | None, str]:
    """JSON 한 건의 실행 에너지. 계산할 수 없으면 (None, 이유).

    세트는 JSON 의 energy_set 을 쓴다 (record_run --energy 가 적는다). 그 칸이 없는
    옛 기록은 fallback_set 으로 받는다. 둘 다 없으면 계산하지 않는다 — 어느 세트로
    돌렸는지 모르는 채 아무 계수나 곱하면 그럴듯한 틀린 값이 나온다.
    """
    set_name = run.get("energy_set") or fallback_set
    if not set_name:
        return None, "에너지 세트 이름이 없다 (energy_set 이 없는 기록 — --energy 로 줄 것)"
    try:
        coeff = load_coefficients(set_name, config_dir)
        hm = load_heightmap(run.get("world"), maps_dir) if coeff.step_over is not None else None
        e = energy(run, coeff, hm)
        if coeff.step_over is not None and hm is None:
            e.executed.notes.append(
                f"월드 '{run.get('world')}' 의 높이맵을 찾지 못해 턱 에너지는 세지 않았다")
        return e, ""
    except EnergyUnavailable as e:
        return None, str(e)
    except (IndexError, KeyError, TypeError, ValueError) as e:
        # 모양이 다른 옛 기록 — 요약 한 줄을 통째로 잃지 않게 에너지 칸만 비운다
        return None, f"기록 형식을 읽지 못했다 ({type(e).__name__}: {e})"


def describe(e: ExecutedEnergy) -> str:
    """사람이 읽는 한 줄."""
    ex = e.executed
    hops = " + ".join(
        f"{h.distance_m:.2f} m" + ("" if h.altitude_m is None else f" @ {h.altitude_m:.2f} m")
        for h in ex.hops)
    flight = "?" if e.flight_wh is None else f"{e.flight_wh:.3f}"
    total = "?" if e.total_wh is None else f"{e.total_wh:.3f}"
    steps = f", 턱 {len(e.step_rises_m)}회 {e.step_wh:.4f} Wh 포함" if e.step_rises_m else ""
    return (f"지상 {e.ground_wh:.3f} Wh ({ex.ground_m:.2f} m{steps}) · "
            f"비행 {flight} Wh ({len(ex.hops)}회" + (f", {hops}" if hops else "") + f") · "
            f"합 {total} Wh")


def main():
    ap = argparse.ArgumentParser(
        description="record_run 의 JSON 에서 실행 에너지(모델 값)를 다시 계산해 보여준다.")
    ap.add_argument("json", nargs="+", help="record_run 이 만든 JSON")
    ap.add_argument("--energy", default=None, metavar="SET",
                    help="JSON 에 energy_set 이 없을 때 쓸 세트 이름")
    a = ap.parse_args()

    print(f"{'파일':<44} {'세트':<13} {'결과':<10} {'지상 m':>7} {'비행':>14} "
          f"{'지상 Wh':>8} {'비행 Wh':>8} {'합 Wh':>8}")
    for p in a.json:
        with open(p) as f:
            run = json.load(f)
        e, why = energy_for_run(run, a.energy)
        name = Path(p).name
        if e is None:
            print(f"{name:<44} {'-':<13} {str(run.get('result')):<10} 계산 안 함 — {why}")
            continue
        ex = e.executed
        hops = f"{len(ex.hops)}회 {ex.air_m:.3f} m" if ex.hops else "0회"
        fl = "?" if e.flight_wh is None else f"{e.flight_wh:.3f}"
        tot = "?" if e.total_wh is None else f"{e.total_wh:.3f}"
        print(f"{name:<44} {e.set_name:<13} {str(run.get('result')):<10} {ex.ground_m:>7.3f} "
              f"{hops:>14} {e.ground_wh:>8.3f} {fl:>8} {tot:>8}")
        for note in ex.notes:
            print(f"    · {note}")
    print("\n모델 값이다 (측정 아님) — 플래너의 에너지 모델을 실행한 궤적에 적용했다.")


if __name__ == "__main__":
    sys.exit(main())
