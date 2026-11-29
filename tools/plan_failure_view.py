#!/usr/bin/env python3
"""플래너가 '해 없음' 을 낸 순간의 덤프(planfail_*.bin)를 그림과 표로 본다.

왜 필요한가
    2026-11-29 hard_corridor: 두 번째 문 앞에서 24 만 노드를 다 펼치고 '해 없음' 이 두 번
    났는데, 다음 계획은 같은 자리에서 바로 나왔다. 로그로는 무엇이 길을 막았는지 알 수 없다.
    플래너 파라미터 failure_dump_dir 을 주면 그 순간을 파일로 남긴다 (dumpFailure).

보는 것
    1) 탐색이 닿은 칸 (지상 파랑 · 공중 주황) 을 master cost 위에 — 막힌 경계가 보인다
    2) 경계 바로 바깥 칸(지상으로 닿은 칸의 이웃인데 지상으로 못 간 칸)이 왜 막혔나 — 이유별 개수
    3) 레이어별 cost — 254 가 어느 레이어에서 왔나

사용
    tools/plan_failure_view.py dumps/planfail/planfail_20261129_153012_1.bin
    tools/plan_failure_view.py <덤프> --around 11.6 9.3 --radius 2.0   # 그 둘레만 크게
    → 같은 이름의 .png 를 옆에 저장

형식 (hybrid_astar_planner.cpp dumpFailure)
    텍스트 머리 ('DATA' 줄까지): size w h res ox oy / start mx my goal mx my / expanded n /
      clearance 주행 이륙 착륙 / levels n v... / layers k 이름...
    그다음 바이너리, 칸 순서는 my * w + mx:
      master u8 · 레이어마다 u8 · 높이 f32 · 비행 판정 높이(몸체 반경 최대) f32 ·
      장애물 거리 f32 · 지상 비트 u8 (1 groundOk, 2 landingOk, 4 takeoffOk) ·
      고도별 airOk 비트 u8 · 탐색 닿음 u8 (1 지상, 2 공중)
"""
import argparse
import sys

import numpy as np


def load(path):
    raw = open(path, "rb").read()
    end = raw.index(b"\nDATA\n") + len(b"\nDATA\n")
    head = {}
    for ln in raw[:end].decode().splitlines():
        k, *v = ln.split()
        head[k] = v
    w, h = int(head["size"][0]), int(head["size"][1])
    res, ox, oy = (float(v) for v in head["size"][2:5])
    n = w * h
    layers = head["layers"][1:]
    off = end

    def take(dtype, size):
        nonlocal off
        a = np.frombuffer(raw, dtype=dtype, count=n, offset=off).reshape(h, w)
        off += n * size
        return a

    d = dict(w=w, h=h, res=res, ox=ox, oy=oy,
             start=tuple(int(v) for v in head["start"][0:2]),
             goal=tuple(int(v) for v in head["start"][3:5]),
             expanded=int(head["expanded"][0]),
             clr=[float(v) for v in head["clearance"]],
             levels=[float(v) for v in head["levels"][1:]], layer_names=layers)
    d["master"] = take(np.uint8, 1)
    d["layers"] = {name: take(np.uint8, 1) for name in layers}
    d["height"] = take(np.float32, 4)
    d["air_height"] = take(np.float32, 4)
    d["clearance"] = take(np.float32, 4)
    d["ground_bits"] = take(np.uint8, 1)
    d["air_bits"] = take(np.uint8, 1)
    d["reached"] = take(np.uint8, 1)
    if off != len(raw):
        sys.exit(f"크기가 맞지 않는다: {off} != {len(raw)} — 플래너와 이 도구의 형식이 다르다")
    return d


def world(d, mx, my):
    return d["ox"] + (mx + 0.5) * d["res"], d["oy"] + (my + 0.5) * d["res"]


def blocked_reason(d, my, mx):
    """지상으로 못 가는 이유 하나 (가장 앞선 것)."""
    if d["master"][my, mx] >= 253:
        src = [k for k, g in d["layers"].items() if g[my, mx] >= 253]
        return f"master {d['master'][my, mx]} ({', '.join(src) or 'inflation 등 자기 격자 없는 레이어'})"
    if d["clearance"][my, mx] < d["clr"][0] - 1e-6:
        return f"여유 < {d['clr'][0]:.2f} m"
    return "기타 (높이·등급)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--around", nargs=2, type=float, metavar=("X", "Y"))
    ap.add_argument("--radius", type=float, default=2.5)
    a = ap.parse_args()
    d = load(a.dump)

    ground = (d["ground_bits"] & 1) > 0
    reached_g = (d["reached"] & 1) > 0
    reached_a = (d["reached"] & 2) > 0
    sx, sy = world(d, *d["start"])
    gx, gy = world(d, *d["goal"])
    print(f"출발 ({sx:.2f}, {sy:.2f}) → 목표 ({gx:.2f}, {gy:.2f}), 펼친 노드 {d['expanded']}")
    print(f"여유 기준: 주행 {d['clr'][0]:.2f} · 이륙 {d['clr'][1]:.2f} · 착륙 {d['clr'][2]:.2f} m, "
          f"고도 후보 {d['levels']}")
    print(f"지상으로 닿은 칸 {reached_g.sum()} / 지상 가능 칸 {ground.sum()}, 공중으로 닿은 칸 {reached_a.sum()}")
    print(f"목표 칸: groundOk={bool(ground[d['goal'][1], d['goal'][0]])}, "
          f"landingOk={bool(d['ground_bits'][d['goal'][1], d['goal'][0]] & 2)}")

    # 지상으로 닿은 칸의 8-이웃인데 지상으로 못 가는 칸 = 막힌 경계
    pad = np.pad(reached_g, 1)
    near = np.zeros_like(reached_g)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            near |= pad[1 + dy:1 + dy + d["h"], 1 + dx:1 + dx + d["w"]]
    frontier = near & ~reached_g & ~ground
    # 지상으로 갈 수 있는데 안 닿은 이웃 = 높이·경사 같은 '간선' 조건에서 막힌 것
    edge_block = near & ~reached_g & ground
    reasons = {}
    for my, mx in zip(*np.nonzero(frontier)):
        r = blocked_reason(d, my, mx)
        reasons[r] = reasons.get(r, 0) + 1
    print("막힌 경계 (지상으로 닿은 칸 바로 옆, 지상 불가):")
    for r, c in sorted(reasons.items(), key=lambda kv: -kv[1]):
        print(f"  {c:6d}  {r}")
    print(f"  {edge_block.sum():6d}  지상 가능인데 안 닿음 (간선 조건 — 경사·높이 차)")

    # 공중: 이륙할 수 있었던 칸, 공중으로 닿은 범위
    take = reached_g & ((d["ground_bits"] & 4) > 0) & (d["air_bits"] > 0)
    print(f"지상으로 닿은 칸 중 이륙 가능 {take.sum()} 칸, 공중으로 닿은 칸 중 착륙 가능 "
          f"{(reached_a & ((d['ground_bits'] & 2) > 0)).sum()} 칸")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for fam in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP"):   # 한글 글꼴이 있으면
        if any(f.name == fam for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = fam
            break
    plt.rcParams["axes.unicode_minus"] = False
    ext = [d["ox"], d["ox"] + d["w"] * d["res"], d["oy"], d["oy"] + d["h"] * d["res"]]
    panels = [("master + 탐색 범위", None)] + [("높이 (m, 3 에서 자름)", "height")] + \
        [(f"레이어 {k}", k) for k in d["layer_names"]]
    cols = min(3, len(panels))
    rows = (len(panels) + cols - 1) // cols
    fig, axs = plt.subplots(rows, cols, figsize=(6 * cols, 5 * rows), squeeze=False)
    for ax, (title, key) in zip(axs.flat, panels):
        if key is None:
            ax.imshow(d["master"], origin="lower", extent=ext, cmap="gray_r", vmin=0, vmax=254)
            over = np.zeros((d["h"], d["w"], 4))
            over[reached_g] = (0.1, 0.4, 1.0, 0.45)
            over[reached_a & ~reached_g] = (1.0, 0.55, 0.0, 0.45)
            over[frontier] = (1.0, 0.0, 0.0, 0.9)
            ax.imshow(over, origin="lower", extent=ext)
        elif key == "height":
            im = ax.imshow(d["height"], origin="lower", extent=ext, cmap="viridis", vmin=0, vmax=3)
            fig.colorbar(im, ax=ax, shrink=0.7)
        else:
            im = ax.imshow(d["layers"][key], origin="lower", extent=ext, cmap="magma_r",
                           vmin=0, vmax=254)
            fig.colorbar(im, ax=ax, shrink=0.7)
        ax.plot(sx, sy, "g^", ms=10)
        ax.plot(gx, gy, "r*", ms=12)
        ax.set_title(title)
        if a.around:
            ax.set_xlim(a.around[0] - a.radius, a.around[0] + a.radius)
            ax.set_ylim(a.around[1] - a.radius, a.around[1] + a.radius)
    for ax in list(axs.flat)[len(panels):]:
        ax.axis("off")
    fig.suptitle("파랑 지상 닿음 · 주황 공중만 닿음 · 빨강 막힌 경계 · ▲ 출발 · ★ 목표")
    fig.tight_layout()
    out = a.dump.rsplit(".", 1)[0] + ".png"
    fig.savefig(out, dpi=110)
    print(f"그림: {out}")


if __name__ == "__main__":
    main()
