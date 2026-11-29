#!/usr/bin/env python3
"""가상 로터 배치의 근거를 URDF 에서 잰다.

가상 로터(documents/FLIGHT_SIM_PLAN.md F-1)는 base_link 에 고정한다. 위치는
  - 질량중심 기준 대칭 — MulticopterVelocityControl 이 로터 배치를 질량중심 기준으로 쓴다
  - 반경은 팔을 편 자세(드론)의 팔 끝 거리
로 정한다. 이 스크립트가 두 자세(로버 0 rad · 드론 1.5708 rad)의
  1. 전체 질량·질량중심 (base_footprint 기준)
  2. 팔 메시마다 몸체 중심에서 가장 먼 점 (xy 반경)
을 출력한다. ROS 없이 돈다.

사용 (저장소 루트에서)
    python3 tools/rotor_layout.py
    python3 tools/rotor_layout.py --drone 1.5708

한계: .xacro 를 XML 로 그냥 읽는다 (urdf_ground_check.py 와 같다).
팔 끝 '가장 먼 점' 은 메시 꼭짓점 기준이라 실제 모터 마운트 자리와 수 cm 다를 수 있다.
"""
from __future__ import annotations

import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from urdf_ground_check import DEFAULT_URDF, origin_to_T, shape_vertices  # noqa: E402

ARM_JOINTS = ("lf_arm_rev", "lr_arm_rev", "rf_arm_rev", "rr_arm_rev")


def axis_rot(axis, q) -> np.ndarray:
    """축 axis 둘레 q rad 회전 (Rodrigues)."""
    a = np.asarray(axis, float)
    a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K
    return T


def forward(robot, angles: dict, root="base_footprint") -> dict:
    """링크마다 root -> link 변환. angles: 관절 이름 -> rad."""
    joint_of_child = {j.find("child").get("link"): j for j in robot.findall("joint")}
    cache = {root: np.eye(4)}

    def T_of(link):
        if link not in cache:
            j = joint_of_child[link]
            T = T_of(j.find("parent").get("link")) @ origin_to_T(j.find("origin"))
            if j.get("type") in ("revolute", "continuous") and j.get("name") in angles:
                ax = [float(v) for v in j.find("axis").get("xyz").split()]
                T = T @ axis_rot(ax, angles[j.get("name")])
            cache[link] = T
        return cache[link]

    return {l.get("name"): T_of(l.get("name")) for l in robot.findall("link")}


def com(robot, Ts) -> tuple[float, np.ndarray]:
    m_tot, c = 0.0, np.zeros(3)
    for link in robot.findall("link"):
        ine = link.find("inertial")
        if ine is None:
            continue
        m = float(ine.find("mass").get("value"))
        p = (Ts[link.get("name")] @ origin_to_T(ine.find("origin")))[:3, 3]
        m_tot += m
        c += m * p
    return m_tot, c / m_tot


def arm_tips(robot, Ts, center) -> dict:
    """팔 링크마다 visual 메시에서 center 로부터 xy 로 가장 먼 점."""
    out = {}
    for link in robot.findall("link"):
        name = link.get("name")
        if not name.endswith("_arm"):
            continue
        vis = link.find("visual")
        V = shape_vertices(vis.find("geometry"))
        T = Ts[name] @ origin_to_T(vis.find("origin"))
        W = V @ T[:3, :3].T + T[:3, 3]
        d = np.hypot(W[:, 0] - center[0], W[:, 1] - center[1])
        k = d.argmax()
        out[name] = (W[k], d[k])
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("urdf", nargs="?", default=str(DEFAULT_URDF))
    ap.add_argument("--drone", type=float, default=1.5708, help="드론 자세 팔 각도 [rad]")
    a = ap.parse_args()
    robot = ET.fromstring(Path(a.urdf).read_text())

    for label, q in (("로버", 0.0), ("드론", a.drone)):
        Ts = forward(robot, {j: q for j in ARM_JOINTS})
        m, c = com(robot, Ts)
        print(f"== {label} 자세 (팔 {q:.4f} rad)")
        print(f"   질량 {m:.3f} kg   질량중심 x {c[0]:+.4f}  y {c[1]:+.4f}  z {c[2]:+.4f} m")
        for name, (p, d) in arm_tips(robot, Ts, c).items():
            print(f"   {name:<16} 끝점 ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})  "
                  f"질량중심에서 xy {d:.3f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
