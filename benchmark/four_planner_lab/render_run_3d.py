#!/usr/bin/env python3
"""실행 기록을 3D 로 다시 그린다 — 정지 그림(PNG)과 재생 영상(MP4). 발표 · 대표 그림용.

시뮬은 Gazebo 에서 화면 없이 돌리고, 여기서는 그 기록(run_batch 의 runs/*.json)만 읽어 따로 그린다. 다시 돌릴 필요가 없다.

    <파이썬> benchmark/four_planner_lab/render_run_3d.py <배치 폴더> <맵> <방식> [--out 폴더] [--video]
                                                        [--camera overview|chase] [--speed 8] [--event-speed 2]
                                                        [--size 1920x1080]

PyVista 가 필요하다 (다른 그림 스크립트는 matplotlib 만 쓴다). 시스템 파이썬을 건드리지 않게 따로 둔다.
★ 저장소 폴더 밖에 둘 것 ★ — 안에 두면 파일 수천 개가 한꺼번에 생겨 열려 있는 편집기(VS Code)가 검색 프로세스를 수백 개 띄운다
(2026-12-01 에 겪었다: 부하 평균 2000 대, 그동안 돌린 시뮬은 계획이 절반 속도로 돌아 쓸 수 없었다).

    python3 -m venv ~/.venvs/drobot-viz && ~/.venvs/drobot-viz/bin/pip install pyvista imageio imageio-ffmpeg
    ~/.venvs/drobot-viz/bin/python benchmark/four_planner_lab/render_run_3d.py benchmark/results/batch/<배치> scn_mixed_step proposed --video

나오는 것 (기본: documents/reports/figures)
    run3d_<맵>_<방식>.png        맵 전체를 비스듬히 본 그림
    run3d_<맵>_<방식>_hop.png    첫 비행을 가까이에서 본 그림 — 변신 · 이륙 · 비행 · 착륙 · 변신의 모양을 차례로 놓는다 (비행이 있을 때)
    run3d_<맵>_<방식>.mp4        재생 영상 (--video)

그리는 것
    바닥 · 벽과 장애물 (scenario_defs.py 의 상자 그대로 — 자리 · 크기 · 높이)
    실제로 간 궤적 (odom) — 주행은 파랑, 비행은 주황 (다른 그림과 같은 색), 턱을 밟고 지나가는 구간은 초록.
    비행 구간 아래에는 반투명 막을 내려 높이를 읽게 한다. 밟고 지나가는 구간 = 지상으로 간 궤적이 5 cm 이하의 상자 위를 지난 곳과
    그 앞뒤 0.3 m (로봇 길이만큼 — 턱의 깊이 0.2 m 만 칠하면 보이지 않는다)
    출발(흰 판) · 목표(핀) · 로봇
로봇 — Gazebo 의 모델 그대로
    형상      drobot_description 의 URDF(drobot.urdf.xacro)와 메시(meshes/*.STL)를 읽는다. 관절의 자리 · 축도 URDF 그대로다.
    몸체 자세  기록의 odom (x, y, 높이, 방향). 변신할 때 몸체가 내려앉는 것(-10.5 cm)과 그동안 조금 밀리는 것도 기록에 있는 그대로다.
    팔 각도    (로버 0 도 ↔ 드론 90 도, 관절 넷이 같이 돈다)
               기록에 관절 각도(arm_joints)가 있으면 그것을 쓴다.
               없는 옛 기록은 몸체 높이에서 되짚는다 — 팔이 접히면 바퀴 밑이 올라가 몸체가 그만큼 내려앉으므로 (33 도에서 배가 닿는다),
               배가 닿기 전 · 뜬 뒤의 각도는 높이에서 정확히 나온다. 배가 닿아 있는 동안(33 ~ 90 도)은 높이가 변하지 않아 알 수 없고,
               서보 속도(0.5 rad/s)로 이어 그린다.
    바퀴      간 거리만큼 굴린다 (보기용). 프로펠러는 그리지 않는다 — URDF 에 형상이 없다 (Gazebo 화면에도 없다).
    시뮬 로봇(v0)의 모습이다. 논문의 기체(v1)의 모습이 아니다.
영상의 시점 (--camera)
    chase     로봇의 뒤 위에서 따라간다 (큰 맵의 기본). 카메라와 로봇 사이를 벽이 가리면 — 출발이 벽 바로 앞이거나 모퉁이를 돌 때 —
              가리지 않을 때까지 카메라를 위로 올려 내려다본다 (올리는 움직임은 미리 시작해 부드럽게 한다)
    overview  맵 전체가 보이는 고정 시점 (작은 맵의 기본)
영상의 빠르기
    주행은 --speed 배속(기본 8), 변신 · 비행 · 턱을 밟는 구간은 --event-speed 배속(기본 2)으로 천천히 돌린다 — 화면 아래에 배속을 적는다.
영상의 글자
    시뮬 시간 · 모드 · 그때까지의 에너지. 에너지는 잰 값이 아니라 모델로 매긴 값이다 — 실행 기록의 지상 · 비행 에너지
    (runs.csv)를 간 거리와 이착륙에 맞춰 시간에 나눠 쌓은 것이라 끝 값이 표의 값과 같다.

알아 둘 것
    장애물의 색은 높이 등급이다: 날아 넘을 수 없는 벽 / 날아 넘을 수 있는 높이(1.55 m 이하) / 밟고 지나가는 턱(5 cm 이하).
    화면 없이 그린다 (DISPLAY 가 없으면 VTK 가 EGL 로 넘어간다).
    그리는 동안 GPU 와 CPU 코어 하나를 쓴다. 본실험 배치가 도는 동안에는 돌리지 않는다.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pyvista as pv

LAB = Path(__file__).resolve().parent
REPO = LAB.parents[1]
sys.path.insert(0, str(LAB))
from scenario_defs import SCENARIOS, walls_of  # noqa: E402

C_GROUND, C_AIR, INK = '#257de0', '#f47230', '#191919'      # 다른 그림(fig_common.py)과 같은 색
# 밟고 지나가는 구간의 초록 — 같은 팔레트의 셋째 색. 파랑 · 주황과 색각 이상에서도 갈리는지 검사한 값이다
# (적 · 녹 색각에서 주황과의 차 12.6. 순수한 초록 #2ca02c · #008a17 은 3.6~3.8 로 주황과 구분되지 않는다)
C_STEP = '#00b894'
DRIVE, STEPPING, FLYING = 0, 1, 2                           # 궤적 표본의 종류
KIND_COLOR = {DRIVE: C_GROUND, STEPPING: C_STEP, FLYING: C_AIR}
STEP_MARGIN_M = 0.3       # 턱 위를 지난 구간의 앞뒤로 이만큼 더 '밟고 지나가는 구간' 으로 친다
FLOOR, GRID_LINE = '#f4f2ed', '#dedbd3'
TALL, FLYABLE, STEP = '#c7ccd2', '#8f9aa6', '#5f6b78'       # 넘을 수 없는 벽 / 날아 넘을 수 있는 높이 / 밟고 지나가는 턱
NO_FLY_H = 1.55           # 이보다 높으면 날아 넘지 못한다 (elevation_layer 의 fly_over_max)
STEP_MAX_H = 0.05         # 이 높이까지는 밟고 지나간다 (플래너의 max_step_height)
AIRBORNE_Z = 0.05         # 높이가 이보다 크면 떠 있는 것 (executed_energy.AIRBORNE_Z_M 과 같다)
ENERGY_SET = 'estimated_v1'
# 로봇 모델 (Gazebo 가 쓰는 것과 같은 파일)
URDF = REPO / 'src/drobot_description/urdf/drobot.urdf.xacro'
MESH_DIR = REPO / 'src/drobot_description/meshes'
ARM_JOINTS = ('lf_arm_rev', 'lr_arm_rev', 'rf_arm_rev', 'rr_arm_rev')        # transform_manager.py 의 ARM_JOINTS
WHEEL_JOINTS = ('lf_wheel_con', 'lr_wheel_con', 'rf_wheel_con', 'rr_wheel_con')
ARM_DRONE_RAD = 1.5708    # 드론 모양의 팔 각도 (URDF 의 limit upper · transform_manager 의 drone_angle)
ARM_SPEED = 0.5           # 팔 서보의 속도 (rad/s — URDF 의 limit velocity). 높이로 알 수 없는 구간을 이 속도로 이어 그린다
WHEEL_R = 0.112           # 바퀴 반지름 (URDF 의 충돌 원기둥)
GROUND_EPS = 0.002        # 몸체 높이가 이보다 낮으면 내려앉는 중이다 (m)


# ------------------------------------------------------------------ 기록 읽기

def find_run(batch: Path, world: str, planner: str, repeat: int) -> tuple[Path, dict]:
    with open(batch / 'runs.csv', newline='') as f:
        rows = [r for r in csv.DictReader(f)
                if r['world'] == world and r['planner'] == planner and int(r['repeat']) == repeat]
    if len(rows) != 1:
        raise SystemExit(f'{batch} 에 {world} · {planner} · 반복 {repeat} 이 {len(rows)} 건이다')
    return batch / 'runs' / rows[0]['json'].strip(), rows[0]


def load_run(path: Path) -> tuple[np.ndarray, dict]:
    """(odom [t, x, y, yaw, z], 기록 전체) — 시간이 늘지 않는 표본은 뺀다 (보간하려고). 높이는 기록 그대로다 (내려앉으면 음수)."""
    d = json.loads(path.read_text())
    od = np.array(d['odom'], dtype=float)
    if od.shape[1] < 5:
        raise SystemExit(f'{path.name}: 높이(z)가 없는 옛 기록이다')
    od = od[np.concatenate([[True], np.diff(od[:, 0]) > 1e-6])]
    od[:, 3] = np.unwrap(od[:, 3])
    return od, d


def flight_spans(od: np.ndarray) -> list[tuple[int, int]]:
    """떠 있던 구간의 [처음, 끝] 표본 번호 — 1 s 보다 짧은 것(턱을 넘으며 들린 것)은 뺀다."""
    up = od[:, 4] > AIRBORNE_Z
    edges = np.flatnonzero(np.diff(np.concatenate([[False], up, [False]]).astype(int)))
    return [(a, b - 1) for a, b in zip(edges[0::2], edges[1::2]) if od[b - 1, 0] - od[a, 0] >= 1.0]


def sample_kinds(world: str, od: np.ndarray, flights) -> np.ndarray:
    """표본마다 DRIVE · STEPPING · FLYING. 밟고 지나가기 = 지상에서 5 cm 이하의 상자 위에 있던 표본과 그 앞뒤 STEP_MARGIN_M."""
    kind = np.full(len(od), DRIVE, dtype=int)
    air = np.zeros(len(od), dtype=bool)
    for a, b in flights:
        air[a:b + 1] = True
    on = np.zeros(len(od), dtype=bool)
    for x0, x1, y0, y1, hgt in SCENARIOS[world]['boxes']:
        if hgt <= STEP_MAX_H:
            on |= (od[:, 1] >= x0) & (od[:, 1] <= x1) & (od[:, 2] >= y0) & (od[:, 2] <= y1)
    on &= ~air
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2])))])
    edges = np.flatnonzero(np.diff(np.concatenate([[False], on, [False]]).astype(int)))
    for a, b in zip(edges[0::2], edges[1::2]):
        i = int(np.searchsorted(s, s[a] - STEP_MARGIN_M))
        j = min(len(od) - 1, int(np.searchsorted(s, s[b - 1] + STEP_MARGIN_M)))
        kind[i:j + 1] = STEPPING
    kind[air] = FLYING
    return kind


def coefficients() -> dict:
    """이륙 · 착륙 · 수평 비행의 에너지 (에너지 세트 파일에서). 영상의 에너지를 시간에 나눠 쌓는 비율로만 쓴다."""
    text = (REPO / 'src/drobot_hybrid_planner/config' / f'energy_params_{ENERGY_SET}.yaml').read_text()
    air = re.search(r'air_mode:\s*\n\s*energy_per_meter:\s*([\d.]+)', text)
    out = {'air_per_m': float(air.group(1))}
    for key in ('takeoff_energy', 'landing_energy'):
        out[key] = float(re.search(rf'{key}:\s*([\d.]+)', text).group(1))
    return out


def energy_over_time(od: np.ndarray, flights, row: dict) -> np.ndarray:
    """표본마다 그때까지의 에너지 (Wh). 끝 값 = runs.csv 의 지상 + 비행 에너지."""
    step = np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2]))
    air = np.zeros(len(od), dtype=bool)
    for a, b in flights:
        air[a:b + 1] = True
    ground = np.concatenate([[0.0], np.cumsum(np.where(air[1:], 0.0, step))])
    e_ground = float(row['ground_energy_wh'] or 0.0) * (ground / ground[-1] if ground[-1] > 0 else 0.0)
    raw = np.zeros(len(od))
    c = coefficients()
    for a, b in flights:
        z, peak = od[a:b + 1, 4], od[a:b + 1, 4].max()
        k_up = a + int(np.argmax(z >= 0.9 * peak))                      # 다 올라간 때
        k_down = a + len(z) - 1 - int(np.argmax(z[::-1] >= 0.9 * peak))   # 내려가기 시작한 때
        hop = np.zeros(len(od))
        hop[a:k_up + 1] = np.linspace(0.0, c['takeoff_energy'], k_up - a + 1)
        hop[k_up + 1:] = c['takeoff_energy']
        flown = np.concatenate([[0.0], np.cumsum(step[a:b])]) * c['air_per_m']
        hop[a:b + 1] += flown
        hop[b + 1:] += flown[-1]
        hop[k_down:b + 1] += np.linspace(0.0, c['landing_energy'], b - k_down + 1)
        hop[b + 1:] += c['landing_energy']
        raw += hop
    e_flight = float(row['flight_energy_wh'] or 0.0) * (raw / raw[-1] if raw[-1] > 0 else 0.0)
    return e_ground + e_flight


# ------------------------------------------------------------------ 로봇 모델 (URDF · 메시)

def _origin_matrix(el) -> np.ndarray:
    """<origin xyz rpy> 의 4 x 4 행렬 (URDF 규약: Rz(yaw) Ry(pitch) Rx(roll))."""
    o = el.find('origin') if el is not None else None
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    r, p, y = (float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split())
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    m = np.eye(4)
    m[:3, :3] = rz @ ry @ rx
    m[:3, 3] = xyz
    return m


def _axis_matrix(axis, angle: float) -> np.ndarray:
    x, y, z = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    c, s, k = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    m = np.eye(4)
    m[:3, :3] = [[c + x * x * k, x * y * k - z * s, x * z * k + y * s],
                 [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
                 [z * x * k - y * s, z * y * k + x * s, c + z * z * k]]
    return m


def pose_matrix(x: float, y: float, z: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, z], [0, 0, 0, 1]], dtype=float)


class RobotModel:
    """URDF 의 링크(메시 · 색)와 관절(자리 · 축). 몸체 자세와 관절 각도를 주면 링크마다 놓일 행렬을 돌려준다.

    xacro 를 풀지 않고 파일을 그대로 읽는다 — 메시가 달린 링크와 그 관절은 숫자가 그대로 적혀 있어 풀어 놓은 URDF 와 같다
    (로터 관절만 매크로 안에 있는데 형상이 없어 쓰지 않는다).
    """

    def __init__(self):
        root = ET.parse(URDF).getroot()
        colors = {m.get('name'): tuple(float(v) for v in m.find('color').get('rgba').split()[:3])
                  for m in root.iter('material') if m.find('color') is not None}
        self.links: dict[str, tuple[pv.PolyData, np.ndarray, tuple]] = {}     # 이름 -> (메시, 링크 안의 자리, 색)
        for link in root.iter('link'):
            v = link.find('visual')
            mesh = v.find('geometry').find('mesh') if v is not None and v.find('geometry') is not None else None
            if mesh is None:
                continue
            mat = v.find('material')
            data = pv.read(MESH_DIR / mesh.get('filename').split('/')[-1]).compute_normals(
                cell_normals=False, split_vertices=True, feature_angle=35.0)
            self.links[link.get('name')] = (data, _origin_matrix(v), colors.get(mat.get('name') if mat is not None else '',
                                                                              (0.7, 0.7, 0.7)))
        self.joints: dict[str, tuple] = {}                                      # 자식 링크 -> (관절 이름, 종류, 부모, 자리, 축)
        for j in root.iter('joint'):
            if j.find('parent') is None or j.find('child') is None:
                continue
            ax = j.find('axis')
            try:
                self.joints[j.find('child').get('link')] = (
                    j.get('name'), j.get('type'), j.find('parent').get('link'), _origin_matrix(j),
                    [float(v) for v in ax.get('xyz').split()] if ax is not None else None)
            except ValueError:                                                  # 매크로 안의 관절 (${...})
                continue
        missing = [n for n in ARM_JOINTS + WHEEL_JOINTS if n not in {v[0] for v in self.joints.values()}]
        assert not missing, f'URDF 에 관절이 없다: {missing}'
        # 팔 각도 -> 바퀴 밑의 높이 (몸체 기준). 팔이 접히면 바퀴가 들려 몸체가 그만큼 내려앉고, 몸체 밑(belly)에 닿으면 멈춘다
        self.belly = min(float((m.points @ o[2, :3] + o[2, 3]).min()) for n, (m, o, _) in self.links.items() if 'wheel' not in n
                         and n in ('base_link',))
        grid = np.radians(np.arange(0.0, 90.5, 0.5))
        low = np.array([self._wheel_low(a) for a in grid])
        touch = int(np.argmax(low >= self.belly))
        self.touch_angle = float(np.interp(self.belly, low[:touch + 1], grid[:touch + 1]))
        self._sink_curve = (low[:touch + 1], grid[:touch + 1])                  # (내려앉은 깊이, 팔 각도) — 단조 증가

    def link_matrix(self, name: str, q: dict, _memo: dict | None = None) -> np.ndarray:
        memo = {} if _memo is None else _memo
        if name in memo:
            return memo[name]
        if name not in self.joints:
            m = np.eye(4)
        else:
            jname, kind, parent, origin, axis = self.joints[name]
            m = self.link_matrix(parent, q, memo) @ origin
            if kind in ('revolute', 'continuous') and axis is not None and q.get(jname):
                m = m @ _axis_matrix(axis, q[jname])
        memo[name] = m
        return m

    def _wheel_low(self, arm: float) -> float:
        q = {j: arm for j in ARM_JOINTS}
        memo: dict = {}
        low = []
        for name, (mesh, origin, _) in self.links.items():
            if 'wheel' in name:
                m = self.link_matrix(name, q, memo) @ origin
                low.append(float((mesh.points @ m[2, :3] + m[2, 3]).min()))
        return min(low)

    def arm_from_sink(self, sink) -> np.ndarray:
        """내려앉은 깊이(m, 0 이상) -> 팔 각도. 배가 닿은 깊이에서 touch_angle 로 멈춘다."""
        return np.interp(np.clip(sink, 0.0, self.belly), *self._sink_curve)

    def matrices(self, x: float, y: float, z: float, yaw: float, arm: float, wheel: float) -> dict[str, np.ndarray]:
        """링크 이름 -> 메시를 놓을 행렬 (세계 좌표)."""
        q = {j: arm for j in ARM_JOINTS}
        q.update({j: wheel for j in WHEEL_JOINTS})
        base, memo = pose_matrix(x, y, z, yaw), {}
        return {name: base @ self.link_matrix(name, q, memo) @ origin for name, (_, origin, _) in self.links.items()}


_KW = dict(smooth_shading=True, ambient=0.30, diffuse=0.8, specular=0.25, specular_power=20)


class Robot:
    """장면에 놓인 로봇 하나 — 자세 · 팔 각도 · 바퀴 각도를 바꿀 수 있다."""

    def __init__(self, pl: pv.Plotter, model: RobotModel):
        self.model = model
        self.actors = {name: pl.add_mesh(mesh, color=color, **_KW) for name, (mesh, _, color) in model.links.items()}

    def place(self, x: float, y: float, z: float, yaw: float, arm: float, wheel: float = 0.0) -> None:
        for name, m in self.model.matrices(x, y, z, yaw, arm, wheel).items():
            self.actors[name].user_matrix = m


def add_ghost(pl: pv.Plotter, model: RobotModel, x: float, y: float, z: float, yaw: float, arm: float,
              wheel: float = 0.0) -> None:
    """움직이지 않는 로봇 하나를 그 자세 · 모양으로 놓는다 (정지 그림용)."""
    for name, m in model.matrices(x, y, z, yaw, arm, wheel).items():
        mesh, _, color = model.links[name]
        pl.add_mesh(mesh.transform(m, inplace=False), color=color, **_KW)


def arm_over_time(od: np.ndarray, run: dict, flights, model: RobotModel) -> tuple[np.ndarray, str]:
    """(표본마다 팔 각도 rad, 어디서 온 값인가).

    기록에 arm_joints 가 있으면 그것 (관절 넷의 평균). 없으면 몸체 높이에서 되짚는다 (머리말 '팔 각도').
    """
    t, z = od[:, 0], od[:, 4]
    rec = run.get('arm_joints')
    if rec and rec.get('samples'):
        s = np.array(rec['samples'], dtype=float)                          # [t, 각도 ...]
        return np.interp(t, s[:, 0], s[:, 1:].mean(axis=1)), '기록된 관절 각도'
    arm = np.zeros(len(od))
    low = z < -GROUND_EPS                                                  # 내려앉아 있는 표본
    full = model.belly - 0.003                                             # 배가 닿았다고 보는 깊이
    for a, b in flights:
        arm[a:b + 1] = ARM_DRONE_RAD
        # 뜨기 전: 내려앉기 시작한 때 i0 ~ 배가 닿은 때 i1 은 높이에서, 그 뒤는 서보 속도로.
        # 뜨는 순간 앞의 얇은 띠(높이 -2 mm ~ 5 cm, 올라오는 중)는 건너뛰고 내려앉은 구간을 찾는다
        e = a
        while e > 0 and not low[e - 1] and t[a] - t[e - 1] < 2.0:
            e -= 1
        i0 = e
        while i0 > 0 and low[i0 - 1]:
            i0 -= 1
        if i0 < e:
            hit = np.flatnonzero(-z[i0:e] >= full)
            i1 = i0 + int(hit[0]) if len(hit) else e - 1
            arm[i0:i1 + 1] = model.arm_from_sink(-z[i0:i1 + 1])
            arm[i1 + 1:a] = np.minimum(ARM_DRONE_RAD, model.touch_angle + ARM_SPEED * (t[i1 + 1:a] - t[i1]))
        else:                                                              # 내려앉은 기록이 없다 — 뜨기 직전에 접은 것으로 그린다
            k = t < t[a]
            arm[k] = np.maximum(arm[k], np.clip(ARM_DRONE_RAD - ARM_SPEED * (t[a] - t[k]), 0.0, ARM_DRONE_RAD))
        # 내린 뒤: 배가 떨어진 때 j0 ~ 다 선 때 j1 은 높이에서, 그 앞은 서보 속도로 거슬러
        s = b
        while s < len(od) - 1 and not low[s + 1] and t[s + 1] - t[b] < 2.0:
            s += 1
        j1 = s
        while j1 < len(od) - 1 and low[j1 + 1]:
            j1 += 1
        if j1 > s:
            hit = np.flatnonzero(-z[s + 1:j1 + 1] >= full)
            j0 = s + 1 + int(hit[-1]) if len(hit) else s + 1
            arm[j0:j1 + 1] = model.arm_from_sink(-z[j0:j1 + 1])
            arm[b + 1:j0] = np.minimum(ARM_DRONE_RAD, model.touch_angle + ARM_SPEED * (t[j0] - t[b + 1:j0]))
        else:                                                              # 내려앉은 기록이 없다 — 닿자마자 편 것으로 그린다
            k = t > t[b]
            arm[k] = np.maximum(arm[k], np.clip(ARM_DRONE_RAD - ARM_SPEED * (t[k] - t[b]), 0.0, ARM_DRONE_RAD))
    return arm, '몸체 높이에서 되짚은 각도 (배가 닿아 있는 동안은 서보 속도로 이었다)'


# ------------------------------------------------------------------ 장면

def thin(points: np.ndarray, spacing: float) -> np.ndarray:
    """간 거리로 spacing 마다 하나씩 (서 있는 동안 쌓인 표본을 걷어 낸다). 끝점은 남긴다."""
    keep, last = [0], points[0]
    for k in range(1, len(points)):
        if np.linalg.norm(points[k] - last) >= spacing:
            keep.append(k)
            last = points[k]
    if keep[-1] != len(points) - 1:
        keep.append(len(points) - 1)
    return points[keep]


def tube(points: np.ndarray, radius: float) -> pv.PolyData | None:
    pts = thin(points, max(radius * 0.8, 0.02))
    return pv.lines_from_points(pts).tube(radius=radius, n_sides=14, capping=True) if len(pts) >= 2 else None


def curtain(points: np.ndarray) -> pv.PolyData | None:
    """비행 경로에서 바닥까지 내린 막 — 높이를 읽게 한다."""
    pts = thin(points, 0.03)
    if len(pts) < 2:
        return None
    n = len(pts)
    low = pts.copy()
    low[:, 2] = 0.0
    faces = np.column_stack([np.full(n - 1, 4), np.arange(n - 1), np.arange(1, n), np.arange(n + 1, 2 * n),
                             np.arange(n, 2 * n - 1)]).ravel()
    return pv.PolyData(np.vstack([pts, low]), faces)


class Scene:
    """맵 하나와 실행 하나의 장면. 정지 그림과 영상이 같이 쓴다."""

    def __init__(self, world: str, od: np.ndarray, kinds: np.ndarray, size: tuple[int, int], trail_chunks: int = 0,
                 radius: float | None = None):
        s = SCENARIOS[world]
        self.world = world
        self.w, self.h = s['size']
        self.od, self.kinds, self.flights = od, kinds, flight_spans(od)
        self.diag = math.hypot(self.w, self.h)
        self.radius = radius or float(np.clip(self.diag * 0.0022, 0.035, 0.09))   # 궤적 굵기 — 맵이 크면 조금 굵게
        self.pl = pv.Plotter(off_screen=True, window_size=list(size), lighting='none')
        self.pl.set_background('white')
        self._static(s)
        self._lights()
        self.trail = self._trail(trail_chunks)

    # -- 바닥 · 장애물 · 출발 · 목표
    def _static(self, s: dict) -> None:
        pl, w, h = self.pl, self.w, self.h
        pad = 0.6
        pl.add_mesh(pv.Box(bounds=(-pad, w + pad, -pad, h + pad, -0.05, 0.0)), color=FLOOR, ambient=0.35, diffuse=0.75,
                    specular=0.0)
        step = 1.0 if max(w, h) <= 30 else 5.0                              # 눈금: 1 m (큰 맵은 5 m)
        marks = []                                                          # 눈금 선 — 얇은 판으로 (선 그리기는 그림자 단계와 맞지 않는다)
        half = 0.008 if step == 1.0 else 0.02
        for x in np.arange(0.0, w + 1e-6, step):
            marks.append(pv.Box(bounds=(x - half, x + half, 0.0, h, 0.0, 0.002)))
        for y in np.arange(0.0, h + 1e-6, step):
            marks.append(pv.Box(bounds=(0.0, w, y - half, y + half, 0.0, 0.002)))
        pl.add_mesh(pv.merge(marks), color=GRID_LINE, ambient=0.6, diffuse=0.4, specular=0.0)
        groups = {TALL: [], FLYABLE: [], STEP: []}
        for x0, x1, y0, y1, hgt in walls_of(s) + list(s['boxes']):
            col = STEP if hgt <= STEP_MAX_H else FLYABLE if hgt <= NO_FLY_H else TALL
            groups[col].append(pv.Box(bounds=(x0, x1, y0, y1, 0.0, hgt)))
        for col, boxes in groups.items():
            if boxes:
                pl.add_mesh(pv.merge(boxes), color=col, ambient=0.30, diffuse=0.75, specular=0.05)
        sx, sy = s['start']
        gx, gy = s['goal']
        pl.add_mesh(pv.Box(bounds=(sx - 0.28, sx + 0.28, sy - 0.28, sy + 0.28, 0.0, 0.012)), color='white', ambient=0.6)
        pl.add_mesh(pv.Box(bounds=(sx - 0.31, sx + 0.31, sy - 0.31, sy + 0.31, 0.0, 0.006)), color=INK, ambient=0.6)
        pin_h = float(np.clip(self.diag * 0.035, 0.9, 1.8))
        pl.add_mesh(pv.Cylinder(center=(gx, gy, pin_h / 2), direction=(0, 0, 1), radius=0.025, height=pin_h), color=INK)
        pl.add_mesh(pv.Sphere(radius=pin_h * 0.13, center=(gx, gy, pin_h)), color=INK, smooth_shading=True, ambient=0.3)
        pl.add_mesh(pv.Disc(center=(gx, gy, 0.006), inner=0.22, outer=0.30, normal=(0, 0, 1), c_res=48), color=INK,
                    ambient=0.6)

    # -- 빛: 나란한 빛 둘(주광 · 보조광) + 카메라 쪽 빛, 틈과 모서리를 어둡게 하는 주변광 차폐(SSAO).
    #    그림자 지도(enable_shadows)는 쓰지 않는다 — 큰 맵에서 빛의 원뿔 밖이 통째로 어두워지고 그림자 가장자리가 계단이 된다
    def _lights(self) -> None:
        key = pv.Light(light_type='scene light', intensity=0.9)
        key.set_direction_angle(52, -35)                                   # 높이각 · 방위각 — 왼쪽 앞 위에서
        fill = pv.Light(light_type='scene light', intensity=0.27)
        fill.set_direction_angle(35, 140)
        for light in (key, fill, pv.Light(light_type='headlight', intensity=0.22)):
            self.pl.add_light(light)
        self.pl.enable_ssao(radius=0.8, bias=0.02, kernel_size=128, blur=True)
        self.pl.enable_anti_aliasing('ssaa')

    # -- 궤적: 주행 · 밟고 지나가기 · 비행 구간과 비행 아래의 막. chunks > 0 이면 시간 순서의 토막으로 나눠 영상에서 차례로 켠다
    def _trail(self, chunks: int) -> list[tuple[float, list]]:
        od, pl, r = self.od, self.pl, self.radius
        pts = np.column_stack([od[:, 1], od[:, 2], np.maximum(od[:, 4], 0.0) + r + 0.01])
        cuts = [0] + [int(k) + 1 for k in np.flatnonzero(np.diff(self.kinds))] + [len(od) - 1]
        runs = [(a, min(b, len(od) - 1), int(self.kinds[a])) for a, b in zip(cuts, cuts[1:]) if b > a]   # (처음, 끝, 종류)
        out = []
        per = max(1, len(od) // chunks) if chunks else None
        for a, b, kind in runs:
            flying = kind == FLYING
            cuts = list(range(a, b, per)) + [b] if per else [a, b]
            for i, j in zip(cuts, cuts[1:]):
                seg = pts[i:j + 1]
                mesh = tube(seg, r * (1.0 if kind == DRIVE else 1.15))
                if mesh is None:
                    continue
                actors = [pl.add_mesh(mesh, color=KIND_COLOR[kind], smooth_shading=True, ambient=0.45, diffuse=0.7,
                                      specular=0.1)]
                if flying:
                    sheet = curtain(seg)
                    if sheet is not None:
                        actors.append(pl.add_mesh(sheet, color=C_AIR, opacity=0.22, ambient=1.0, diffuse=0.0))
                out.append((float(od[j, 0]), actors))
        return out

    def overview_camera(self, azimuth_deg: float = -28.0, elevation_deg: float = 56.0, zoom: float = 1.0) -> None:
        """맵 전체가 들어오는 비스듬한 시점 — 남서쪽 위에서."""
        c = np.array([self.w / 2, self.h / 2, 0.0])
        az, el = math.radians(azimuth_deg), math.radians(elevation_deg)
        direction = np.array([math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el)])
        cam = self.pl.camera
        cam.focal_point = tuple(c)
        cam.position = tuple(c + direction * self.diag * 2.0)
        cam.up = (0, 0, 1)
        cam.view_angle = 24.0
        self.pl.reset_camera(bounds=(0, self.w, 0, self.h, 0, 0.5))
        # 맵이 화면을 채우게 맞춘다: 맵 상자의 여덟 모서리를 화면에 비춰 보고, 가운데로 옮긴 뒤 여백이 남는 만큼 당긴다.
        # 위쪽에는 글자 한 줄의 자리를 남긴다
        top = max([b[4] for b in walls_of(SCENARIOS[self.world]) + list(SCENARIOS[self.world]['boxes'])] + [0.5])
        corners = [(x, y, z) for x in (0.0, self.w) for y in (0.0, self.h) for z in (0.0, top)]
        width, height = self.pl.window_size
        for _ in range(3):
            self.pl.render()
            px = []
            for x, y, z in corners:
                self.pl.renderer.SetWorldPoint(x, y, z, 1.0)
                self.pl.renderer.WorldToDisplay()
                px.append(self.pl.renderer.GetDisplayPoint()[:2])
            px = np.array(px)
            lo, hi = px.min(axis=0), px.max(axis=0)
            pos, focal = np.array(cam.position), np.array(cam.focal_point)
            view = (focal - pos) / np.linalg.norm(focal - pos)
            right = np.cross(view, (0.0, 0.0, 1.0))
            right /= np.linalg.norm(right)
            up = np.cross(right, view)
            per_px = 2.0 * np.linalg.norm(focal - pos) * math.tan(math.radians(cam.view_angle) / 2.0) / height
            shift = (right * ((lo[0] + hi[0]) / 2 - width / 2) + up * ((lo[1] + hi[1]) / 2 - height * 0.47)) * per_px
            cam.position, cam.focal_point = tuple(pos + shift), tuple(focal + shift)
            cam.zoom(min(0.94 * width / (hi[0] - lo[0]), 0.86 * height / (hi[1] - lo[1])))
        if zoom != 1.0:
            cam.zoom(zoom)
        self.pl.reset_camera_clipping_range()


def label(pl: pv.Plotter, text: str, where: str, size: int, color: str = INK, name: str | None = None, font: str = 'arial'):
    """화면 모서리의 글자 — 흰 바탕을 깔아 어두운 벽 위에서도 읽히게 한다. where: 'top' | 'bottom' (왼쪽)."""
    w, h = pl.window_size
    y = h - 14 - int(size * 1.9) if where == 'top' else 14
    actor = pl.add_text(text, position=(14, y), font_size=size, color=color, font=font, name=name)
    prop = actor.GetTextProperty()
    prop.SetBackgroundColor(1.0, 1.0, 1.0)
    prop.SetBackgroundOpacity(0.82)
    return actor


def sight_blocked(cam: np.ndarray, target: np.ndarray, boxes: np.ndarray) -> bool:
    """카메라에서 표적까지의 선분이 상자를 지나는가. boxes: [x0, x1, y0, y1, z0, z1] (축에 나란한 상자와 선분의 교차 — 슬랩)."""
    d = target - cam
    t0, t1 = np.zeros(len(boxes)), np.full(len(boxes), 0.97)               # 표적 바로 앞 3 % 는 보지 않는다 (로봇 밑의 턱)
    for ax in range(3):
        lo, hi = boxes[:, 2 * ax], boxes[:, 2 * ax + 1]
        if abs(d[ax]) < 1e-9:
            t0 = np.where((cam[ax] >= lo) & (cam[ax] <= hi), t0, 2.0)      # 이 축으로는 나란하다 — 상자 밖이면 빗나간다
        else:
            a, b = (lo - cam[ax]) / d[ax], (hi - cam[ax]) / d[ax]
            t0, t1 = np.maximum(t0, np.minimum(a, b)), np.minimum(t1, np.maximum(a, b))
    return bool(np.any(t0 <= t1))


def chase_elevations(look: np.ndarray, heading: np.ndarray, reach: float, base_deg: float, boxes: np.ndarray,
                     fps: int) -> np.ndarray:
    """프레임마다 따라가는 카메라의 높이각 (도). 기본은 base_deg, 로봇이 벽에 가리면 가리지 않는 가장 낮은 각으로 올린다.

    올리고 내리는 것이 튀지 않게: 앞뒤 0.8 s 안에서 필요한 가장 큰 각을 잡고 (미리 올라가 있게), 1 s 이동 평균을 두 번 건다.
    """
    steps = [base_deg] + [e for e in (50.0, 58.0, 66.0, 74.0, 82.0) if e > base_deg + 4.0]
    need = np.full(len(look), steps[-1])
    for n in range(len(look)):
        target = look[n] + (0.0, 0.0, 0.2)
        for e in steps:
            el = math.radians(e)
            cam = look[n] + (-reach * math.cos(el) * math.cos(heading[n]), -reach * math.cos(el) * math.sin(heading[n]),
                             reach * math.sin(el))
            if not sight_blocked(cam, target, boxes):
                need[n] = e
                break
    w = max(1, int(0.8 * fps))
    padded = np.pad(need, w, mode='edge')
    peak = np.array([padded[k:k + 2 * w + 1].max() for k in range(len(need))])
    k = max(1, int(1.0 * fps))
    kernel = np.ones(k) / k
    for _ in range(2):
        peak = np.convolve(np.pad(peak, k // 2, mode='edge'), kernel, mode='valid')[:len(need)]
    return np.maximum(peak, base_deg)


def pose_at(od: np.ndarray, t: float) -> tuple[float, float, float, float]:
    return tuple(float(np.interp(t, od[:, 0], od[:, k])) for k in (1, 2, 4, 3))


def travelled(od: np.ndarray) -> np.ndarray:
    return np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2])))])


def travel_heading(od: np.ndarray, s: np.ndarray, k: int, reach: float = 1.0) -> float:
    """표본 k 근처에서 간 방향 (앞뒤 reach m 를 이은 방향) — 제자리 회전에 흔들리지 않는다."""
    a = int(np.searchsorted(s, s[k] - reach))
    b = min(len(od) - 1, int(np.searchsorted(s, s[k] + reach)))
    return math.atan2(od[b, 2] - od[a, 2], od[b, 1] - od[a, 1])


# ------------------------------------------------------------------ 정지 그림 · 영상

def still(world: str, od: np.ndarray, kinds: np.ndarray, arm: np.ndarray, model: RobotModel, out: Path, size,
          caption: str) -> None:
    """맵 전체. 로봇은 목표에 닿은 자세로, 비행마다 가장 높이 뜬 때의 모습을 하나씩 더 놓는다."""
    sc = Scene(world, od, kinds, size)
    add_ghost(sc.pl, model, *pose_at(od, od[-1, 0]), float(arm[-1]))
    for a, b in sc.flights:
        k = a + int(np.argmax(od[a:b + 1, 4]))
        add_ghost(sc.pl, model, od[k, 1], od[k, 2], od[k, 4], od[k, 3], float(arm[k]))
    sc.overview_camera()
    label(sc.pl, caption, 'top', 11)
    sc.pl.show(screenshot=str(out))
    print(f'저장 {out}')


def hop_still(world: str, od: np.ndarray, kinds: np.ndarray, arm: np.ndarray, model: RobotModel, out: Path, size,
              caption: str, which: int = 0) -> None:
    """비행 하나를 가까이에서 — 다가오는 로버, 팔을 접는 중, 떠오르는 드론, 가장 높은 때, 내려오는 드론, 다시 로버."""
    a, b = flight_spans(od)[which]
    s = travelled(od)
    k_top = a + int(np.argmax(od[a:b + 1, 4]))
    folded = arm > 0.02
    k_pre = a
    while k_pre > 0 and folded[k_pre - 1]:
        k_pre -= 1                                                          # 팔을 접기 시작한 때
    k_post = b
    while k_post < len(od) - 1 and folded[k_post + 1]:
        k_post += 1                                                         # 팔을 다 편 때
    k_in = int(np.searchsorted(s, s[k_pre] - 1.2))                          # 1.2 m 앞에서 다가오는 때
    k_out = min(len(od) - 1, int(np.searchsorted(s, s[k_post] + 1.2)))      # 1.2 m 지나간 때
    k_fold = k_pre + int(np.argmax(arm[k_pre:a + 1] >= 0.5 * ARM_DRONE_RAD))  # 팔이 반쯤 접힌 때
    k_up = a + int(np.argmax(od[a:k_top + 1, 4] >= 0.5 * od[k_top, 4]))     # 반쯤 올라간 때
    k_dn = k_top + int(np.argmax(od[k_top:b + 1, 4] <= 0.5 * od[k_top, 4]))  # 반쯤 내려온 때
    sc = Scene(world, od[k_in:k_out + 1], kinds[k_in:k_out + 1], size, radius=0.02)
    for k in (k_in, k_fold, k_up, k_top, k_dn, k_out):
        add_ghost(sc.pl, model, od[k, 1], od[k, 2], od[k, 4], od[k, 3], float(arm[k]), wheel=s[k] / WHEEL_R)
    # 시점: 간 방향의 뒤쪽 위에서, 조금 옆으로 비켜서
    p0, p1 = od[k_in, 1:3], od[k_out, 1:3]
    mid = np.array([(p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, 0.35])
    along = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-6)
    side = np.array([-along[1], along[0]])
    span = float(np.linalg.norm(p1 - p0))
    cam = mid + np.array([*(-along * (0.62 * span + 2.0) + side * 0.6), 0.0]) + (0, 0, 0.46 * span + 1.3)
    sc.pl.camera.position, sc.pl.camera.focal_point, sc.pl.camera.up = tuple(cam), tuple(mid), (0, 0, 1)
    sc.pl.camera.view_angle = 40.0
    sc.pl.reset_camera_clipping_range()
    label(sc.pl, caption + '   |   drive - fold arms - take off - fly - land - unfold - drive', 'top', 11)
    sc.pl.show(screenshot=str(out))
    print(f'저장 {out}')


def video(world: str, od: np.ndarray, kinds: np.ndarray, arm: np.ndarray, energy: np.ndarray, model: RobotModel, out: Path,
          size, caption: str, speed: float, fps: int, camera: str, event_speed: float = 2.0) -> None:
    # 따라가는 시점에서는 로봇이 크게 보이므로 궤적을 얇게 긋는다 (맵 전체 시점의 굵기로는 굵은 관이 된다)
    sc = Scene(world, od, kinds, size, trail_chunks=400, radius=0.022 if camera == 'chase' else None)
    pl = sc.pl
    robot = Robot(pl, model)
    for _, actors in sc.trail:
        for a in actors:
            a.SetVisibility(False)
    label(pl, caption, 'top', 11)
    s = travelled(od)
    t0, t1 = float(od[0, 0]), float(od[-1, 0])
    # 프레임마다의 시뮬 시각: 주행은 speed 배속, 변신 · 비행 · 턱 구간은 event_speed 배속. 구간 앞뒤 0.5 s 도 천천히
    event = (kinds != DRIVE) | (arm > 0.02)
    edges = np.flatnonzero(np.diff(np.concatenate([[False], event, [False]]).astype(int)))
    spans = [(od[a, 0] - 0.5, od[b - 1, 0] + 0.5) for a, b in zip(edges[0::2], edges[1::2])]
    times, rates, t = [], [], t0
    while t <= t1:
        rate = event_speed if any(a <= t <= b for a, b in spans) else speed
        times.append(t)
        rates.append(rate)
        t += rate / fps
    times = np.array(times + [t1] * int(1.5 * fps))                        # 끝에서 1.5 s 멈춘다
    rates = np.array(rates + [0.0] * int(1.5 * fps))
    if camera == 'overview':
        sc.overview_camera()
    else:
        # 따라가는 시점: 로봇 뒤 위. 방향은 제자리 회전에 흔들리지 않게 '간 방향' 을 천천히 따라간다.
        # 카메라의 길을 먼저 다 정한다 — 벽에 가리는 곳을 미리 알아야 부드럽게 올라갈 수 있다
        dist, height = (5.2, 4.4) if max(sc.w, sc.h) > 15 else (4.2, 3.4)
        looks, heads = np.zeros((len(times), 3)), np.zeros(len(times))
        look, heading = np.array(pose_at(od, t0)[:3]), travel_heading(od, s, 0)
        look[2] = max(look[2], 0.0)
        for n, t in enumerate(times):
            x, y, z, _ = pose_at(od, t)
            k = int(np.clip(np.searchsorted(od[:, 0], t), 1, len(od) - 1))
            want = travel_heading(od, s, k, reach=1.5)
            heading += 0.05 * math.atan2(math.sin(want - heading), math.cos(want - heading))
            look += 0.25 * (np.array([x, y, max(z, 0.0)]) - look)
            looks[n], heads[n] = look, heading
        scene = SCENARIOS[world]
        boxes = np.array([[x0, x1, y0, y1, 0.0, h] for x0, x1, y0, y1, h in walls_of(scene) + list(scene['boxes']) if h > 0.3])
        elevs = chase_elevations(looks, heads, math.hypot(dist, height), math.degrees(math.atan2(height, dist)), boxes, fps)
        reach = math.hypot(dist, height)
    pl.open_movie(str(out), framerate=fps, quality=7)
    shown = 0
    for n, t in enumerate(times):
        x, y, z, yaw = pose_at(od, t)
        fold = float(np.interp(t, od[:, 0], arm))
        robot.place(x, y, z, yaw, fold, float(np.interp(t, od[:, 0], s)) / WHEEL_R)
        while shown < len(sc.trail) and sc.trail[shown][0] <= t:
            for a in sc.trail[shown][1]:
                a.SetVisibility(True)
            shown += 1
        k = int(np.clip(np.searchsorted(od[:, 0], t), 1, len(od) - 1))
        mode = ('FLY' if kinds[k] == FLYING else 'TRANSFORM' if fold > 0.02 else 'STEP OVER' if kinds[k] == STEPPING
                else 'DRIVE')
        e = float(np.interp(t, od[:, 0], energy))
        label(pl, f' t = {t - t0:6.1f} s    {mode:9s}    {e:5.2f} Wh    x{rates[n]:g} ', 'bottom', 14,
              {'DRIVE': INK, 'STEP OVER': C_STEP}.get(mode, C_AIR), name='hud', font='courier')
        if camera == 'chase':
            look, heading, el = looks[n], heads[n], math.radians(elevs[n])
            ahead = 0.9 * math.cos(el) / math.cos(math.atan2(height, dist))    # 높이 올라갈수록 로봇을 화면 가운데에 둔다
            pl.camera.focal_point = tuple(look + (ahead * math.cos(heading), ahead * math.sin(heading), 0.15))
            pl.camera.position = tuple(look + (-reach * math.cos(el) * math.cos(heading),
                                               -reach * math.cos(el) * math.sin(heading), reach * math.sin(el)))
            pl.camera.up = (0, 0, 1)
            pl.camera.view_angle = 38.0
            pl.reset_camera_clipping_range()
        pl.write_frame()
        if n % 100 == 0:
            print(f'  프레임 {n} / {len(times)}', flush=True)
    pl.close()
    print(f'저장 {out}  ({len(times)} 프레임, {len(times) / fps:.1f} s — 주행 {speed:g} 배속, 변신 · 비행 · 턱 {event_speed:g} 배속)')


def render(batch: Path, world: str, planner: str, out: Path, repeat: int = 1, size=(1920, 1080), make_video: bool = False,
           camera: str | None = None, speed: float = 8.0, fps: int = 30, model: RobotModel | None = None,
           event_speed: float = 2.0) -> list[Path]:
    """실행 하나를 그린다. 만든 파일들을 돌려준다 (render_batch_3d.py 도 이것을 부른다)."""
    path, row = find_run(batch, world, planner, repeat)
    od, run = load_run(path)
    model = model or RobotModel()
    flights = flight_spans(od)
    kinds = sample_kinds(world, od, flights)
    arm, source = arm_over_time(od, run, flights, model)
    out.mkdir(parents=True, exist_ok=True)
    energy_txt = f"{float(row['total_energy_wh']):.2f} Wh" if row.get('total_energy_wh') else '- Wh'
    caption = (f"{world}  |  {planner}  |  {float(row['duration_s'] or 0):.1f} s   {energy_txt}"
               f"   {len(flights)} flight{'s' if len(flights) != 1 else ''}   ({row['result']})")
    stem = f'run3d_{world}_{planner}' + (f'_r{repeat:02d}' if repeat != 1 else '')
    made = [out / f'{stem}.png']
    still(world, od, kinds, arm, model, made[0], size, caption)
    if flights:
        print(f'  팔 각도: {source}')
        made.append(out / f'{stem}_hop.png')
        hop_still(world, od, kinds, arm, model, made[-1], size, caption)
    if make_video:
        cam = camera or ('chase' if max(SCENARIOS[world]['size']) > 15 else 'overview')
        made.append(out / f'{stem}.mp4')
        video(world, od, kinds, arm, energy_over_time(od, flights, row), model, made[-1], size, caption, speed, fps, cam,
              event_speed)
    return made


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('batch', type=Path)
    ap.add_argument('world')
    ap.add_argument('planner')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--out', type=Path, default=None, help='나갈 폴더 (기본: documents/reports/figures)')
    ap.add_argument('--video', action='store_true', help='영상(MP4)도 만든다')
    ap.add_argument('--camera', choices=('overview', 'chase'), default=None, help='영상의 시점 (기본: 큰 맵은 chase)')
    ap.add_argument('--speed', type=float, default=8.0, help='영상의 배속 — 주행 구간 (기본 8)')
    ap.add_argument('--event-speed', type=float, default=2.0, help='변신 · 비행 · 턱을 밟는 구간의 배속 (기본 2)')
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--size', default='1920x1080')
    args = ap.parse_args()
    render(args.batch, args.world, args.planner, args.out or REPO / 'documents/reports/figures', args.repeat,
           tuple(int(v) for v in args.size.lower().split('x')), args.video, args.camera, args.speed, args.fps,
           event_speed=args.event_speed)
    return 0


if __name__ == '__main__':
    sys.exit(main())
