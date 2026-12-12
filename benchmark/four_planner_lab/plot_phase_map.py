"""국면 지도 — 우회 사다리 맵(배경) + 상황별 · 공개 맵(점). REQUIREMENTS_TRACE F-10.

    python3 benchmark/four_planner_lab/plot_phase_map.py [결과 폴더]   (기본 benchmark/results/phase_20261204 — 최종 재실행 코드. 12-02 측정은 phase_20261202)
    → documents/reports/figures/fig_phase_map.png · .pdf, 결과 폴더의 phase_points.tsv

데이터는 tools/planner_sensitivity.sh 로 만든다 (플래너 단독, estimated_v1).
    power.tsv   scn_ladder_* (21 ~ 111) × 비행 전력 600 · 800 · 1025 · 1300 · 1650 · 2000 W (OVERRIDES, 가중치는 세트 값)
    weight.tsv  scn_ladder_* × TRADES 0.70:0.10 … 0.10:0.70 (w_switch 0.2)
                76 · 86 · 101 · 111 은 방이 커서 GLOBAL_SIZE="32 44" 로 돌렸다
    maps.tsv    상황별 · 공개 맵 × TRADES "0.80:0.00 0.00:0.80 keep", GLOBAL_SIZE="60 40", TIMEOUT=30
    비행 전력 P 의 OVERRIDES: air_mode.energy_per_meter=P/1800 air_mode.hover_power=P
        mode_switch.takeoff_energy=P*5/3600 mode_switch.landing_energy=P*4/3600 vertical_motion.climb_energy_per_meter=P/1800
    각 줄 앞에 power <P> / weight - 를 붙여 모은다.

입력 (결과 폴더)
    power.tsv   power <P> <월드> <세트> <여유> <wE:wT> <선택> <고른 경로> <계획 s> <대안>
    weight.tsv  weight -  ...
    maps.tsv    <월드> <세트> <여유> <wE:wT> <선택> <고른 경로 ... Lg=.. La=..> <계획 s> <대안>
출력: phase_map.png · phase_points.tsv
"""
import os
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

REPO = Path(__file__).resolve().parents[2]
D = Path(sys.argv[1]) if len(sys.argv) > 1 else REPO / "benchmark/results/phase_20261204"
FIG = REPO / "documents/reports/figures/fig_phase_map"
for fam in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP"):
    if any(f.name == fam for f in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = fam
        break
plt.rcParams["axes.unicode_minus"] = False

# 인쇄판(논문)의 이름표 — 구현 파일 이름 대신 본문의 설명형 이름 (2026-12-12)
PRINT_NAMES = {"loop": "긴 우회", "wc_sc8_x15_low": "낮은 벽 확대", "wc_sc8_x15_l2l2": "벽 높이 교차",
               "wc_sc8_x15_sp2l2": "문턱·벽 혼합"}
CLUSTER = 15.0       # 이보다 짧은 추가 우회의 맵은 이름표를 하나로 묶는다 (m)
DIRECT = 5.0          # 사다리 맵의 비행 경로 수평 길이 (m)
V_GROUND = 0.3        # m/s


def num(pat, s, default=np.nan):
    m = re.search(pat, s)
    return float(m.group(1)) if m else default


def ladder_rows(path, kind):
    rows = []
    for ln in open(path):
        r = ln.rstrip("\n").split("\t")
        if len(r) < 9:
            continue
        _, p, world, _, _, tr, ch, path_s, _, alt = (r + [""])[:10]
        c, ca = num(r"C=([\d.]+)", path_s), num(r"C=([\d.]+)", alt)
        tg = num(r"T=([\d.]+)", path_s if ch == "지상" else alt)
        y = float(p) if kind == "power" else float(tr.split(":")[1])
        cg, cf = (c, ca) if ch == "지상" else (ca, c)
        rows.append(dict(world=world, y=y, choice=ch, cg=cg, cf=cf, extra=tg * V_GROUND - DIRECT))
    return rows


def boundary(rows):
    """y 마다 지상 → 비행으로 바뀌는 추가 우회 (C 차이 비율 선형 보간). (x, 외삽인가) 또는 None."""
    out = {}
    for y in sorted({r["y"] for r in rows}):
        rs = sorted((r for r in rows if r["y"] == y), key=lambda r: r["extra"])
        d = [(r["extra"], (r["cf"] - r["cg"]) / r["cg"]) for r in rs if np.isfinite(r["cf"])]
        x = None
        for (x0, d0), (x1, d1) in zip(d, d[1:]):
            if d0 > 0 >= d1:
                x = x0 + (x1 - x0) * d0 / (d0 - d1)
                break
        if x is not None:
            out[y] = (x, False)
        elif len(d) >= 2 and d[-1][1] > 0 and d[-1][1] < d[-2][1]:   # 끝까지 지상 — 외삽
            (x0, d0), (x1, d1) = d[-2], d[-1]
            out[y] = (x1 + (x1 - x0) * d1 / (d0 - d1), True)
        elif d and d[0][1] <= 0:
            out[y] = (d[0][0], True)                                  # 처음부터 비행
        else:
            out[y] = None
    return out


def map_points(path):
    by = {}
    for ln in open(path):
        r = ln.rstrip("\n").split("\t")
        if len(r) < 6:
            continue
        world, _, _, tr, ch, path_s = r[:6]
        by.setdefault(world, {})[tr] = dict(choice=ch, path=path_s, alt=r[7] if len(r) > 7 else "")
    pts = []
    for world, d in by.items():
        e, t = d.get("0.80:0.00"), d.get("0.00:0.80")
        tuned = next((v for k, v in d.items() if k not in ("0.80:0.00", "0.00:0.80")), None)
        if not (e and t and tuned):
            pts.append(dict(world=world, note="계획 실패 또는 기록 부족"))
            continue
        if e["choice"] != "지상":
            pts.append(dict(world=world, note="지상 길 없음 (늘 비행)"))
            continue
        lg = num(r"Lg=([\d.]+)", e["path"])
        src = t if t["choice"] == "비행" else (tuned if tuned["choice"] == "비행" else None)
        if src is None:
            alt = tuned["alt"]
            if "해 없음" in alt:
                note = "비행 불가 (넘을 수 있는 장애물이 없다)"
            elif "타임아웃" in alt or t["choice"] == "계획 실패":
                note = "판정 불가 (비행 경로 탐색 시간 초과)"
            else:
                note = "시간만 봐도 지상 (비행 이득 없음)"
            pts.append(dict(world=world, lg=lg, note=note))
            continue
        fl = num(r"Lg=([\d.]+)", src["path"]) + num(r"La=([\d.]+)", src["path"])
        pts.append(dict(world=world, extra=lg - fl, lg=lg, fl=fl, tuned=tuned["choice"],
                        note="" if src is t else "비행 경로는 튜닝 값 계획 (시간 중시 계획 시간 초과)"))
    return pts


def main():
    pw = ladder_rows(D / "power.tsv", "power")
    wt = ladder_rows(D / "weight.tsv", "weight")
    # 셋째 축 (2026-12-07) — 이착륙 에너지만 바꾼다. 줄 앞 'hop <이륙 + 착륙 Wh>' (power.tsv 와 같은 꼴)
    hop = ladder_rows(D / "hop.tsv", "power") if (D / "hop.tsv").exists() else []
    pts = map_points(D / "maps.tsv") if (D / "maps.tsv").exists() else []
    with open(D / "phase_points.tsv", "w") as f:
        f.write("월드\t추가 우회(m)\t지상(m)\t비행 경로 수평(m)\t튜닝 값 선택\t비고\n")
        for p in sorted(pts, key=lambda p: p.get("extra", -1)):
            f.write(f"{p['world']}\t{p.get('extra', float('nan')):.1f}\t{p.get('lg', float('nan')):.1f}\t"
                    f"{p.get('fl', float('nan')):.1f}\t{p.get('tuned', '-')}\t{p['note']}\n")

    shown = [p for p in pts if "extra" in p]
    # 사다리가 재 본 가장 긴 추가 우회 — 그 너머는 외삽 (2026-12-02 긴 사다리 76 ~ 111 로 63 → 약 106 m)
    ladder_max = max(r["extra"] for r in pw + wt + hop)
    xmax = max(ladder_max + 8, max((p["extra"] for p in shown), default=0) + 8)
    panels = [(pw, "비행 전력 (W)", 1025, "① 에너지 추정 — 가중치는 v1 튜닝 값 (0.39 / 0.20 / 0.41)"),
              (wt, "시간 가중치 w_time  (w_energy = 0.8 - w_time, w_switch 0.2)", 0.41,
               "② 정책 — 에너지는 v1 (주행 33 W · 비행 1025 W)")]
    if hop:
        panels.append((hop, "이착륙 에너지 (Wh, 이륙 + 착륙)", 2.56,
                       "③ 이착륙 에너지 — 비행 1025 W · 가중치 v1 (이착륙 시간은 그대로)"))
    n = len(panels)
    # PHASE_LAYOUT=column 이면 위아래로 쌓는다 — 보고서 본문 한 단 폭에 넣을 때
    # PHASE_LAYOUT=print 이면 가로 한 줄을 지면 크기(두 단 폭 16.5 cm)로 그린다 — 줄여 넣지 않으므로 글씨가 인쇄 크기 그대로다.
    #   판 제목 · 축 이름은 짧게, 그림 전체 제목은 빼고(캡션이 맡는다) 범례는 첫 판에만. 2026-12-11 (보고서 2 단 양식)
    layout = os.environ.get("PHASE_LAYOUT", "")
    column, printed = layout == "column", layout == "print"
    if printed:
        plt.rcParams.update({"font.size": 7, "axes.labelsize": 7, "xtick.labelsize": 6.5, "ytick.labelsize": 6.5,
                             "axes.linewidth": 0.6})
        short = [("① 비행 전력", "비행 전력 (W)"), ("② 시간 가중치", "시간 가중치 $w_T$"), ("③ 이착륙 에너지", "이착륙 에너지 (Wh)")]
        panels = [(r, short[i][1], yt, short[i][0]) for i, (r, _, yt, _) in enumerate(panels)]
        fig, axs = plt.subplots(1, n, figsize=(6.5, 2.55))
    else:
        fig, axs = plt.subplots(n, 1, figsize=(8, 5.0 * n)) if column else plt.subplots(1, n, figsize=(8 * n, 6.5))
    fs_note = 5.5 if printed else 7          # 맵 이름표
    ms_big, ms_sq = (5, 2.2) if printed else (10, 4)
    for i_ax, (ax, (rows, ylab, ytuned, title)) in enumerate(zip(np.atleast_1d(axs), panels)):
        ys = sorted({r["y"] for r in rows})
        b = boundary(rows)
        yy = np.array(ys, dtype=float)
        xb = np.array([b[y][0] if b.get(y) else np.nan for y in ys])
        xfill = np.where(np.isfinite(xb), xb, xmax)
        ax.fill_betweenx(yy, 0, xfill, color="#d9ead3")
        ax.fill_betweenx(yy, xfill, xmax, color="#f4cccc")
        ax.plot(xb, yy, "k-", lw=1.2 if printed else 2, label="손익분기 $L^*$" if printed else "손익분기 L* (사다리 맵 보간)")
        ext = [y for y in ys if b.get(y) and b[y][1]]
        if ext:
            ax.plot([b[y][0] for y in ext], ext, "kx", ms=4 if printed else 8,
                    label="외삽" if printed else "사다리 범위 밖 (외삽 · 가장 짧은 사다리부터 비행)")
        for r in rows:
            ax.plot(r["extra"], r["y"], "s", ms=ms_sq, alpha=0.6,
                    color="#2e7d32" if r["choice"] == "지상" else "#c62828")
        ax.axvspan(ladder_max + 1, xmax, color="#bbbbbb", alpha=0.25, zorder=0)
        if not printed:          # 인쇄판은 판이 좁아 글씨가 잘린다 — 회색 띠만 둔다
            ax.text(ladder_max + 2, ys[-1], "사다리 밖", va="top", fontsize=8, color="#555")
        ax.axhline(ytuned, color="#555", lw=0.8, ls=":")
        # 추가 우회 CLUSTER m 아래 맵은 이름을 하나로 묶는다 — 2026-12-04 재측정에서 0~8 m 에 15 개가 겹쳤다
        near = [p for p in shown if p["extra"] < CLUSTER]
        far = sorted((p for p in shown if p["extra"] >= CLUSTER), key=lambda p: p["extra"])
        for p in shown:
            fly = p["tuned"] == "비행"
            ax.plot(p["extra"], ytuned, "o", ms=ms_big, zorder=5, mew=1 if printed else 2,
                    mfc="#c62828" if fly else "white", mec="#c62828" if fly else "#2e7d32")
        if near:
            n_fly = sum(p["tuned"] == "비행" for p in near)
            label = (f"환경 {len(near)} 개" if printed else
                     f"맵 {len(near)} 개 (추가 우회 {min(p['extra'] for p in near):.0f}~{max(p['extra'] for p in near):.0f} m, 비행 {n_fly})")
            ax.annotate(label, (max(p["extra"] for p in near), ytuned), textcoords="offset points",
                        xytext=(3, 6) if printed else (4, 10), fontsize=fs_note)
        for i, p in enumerate(far):
            name = PRINT_NAMES.get(p["world"].replace("scn_", "", 1), p["world"]) if printed else p["world"].replace("scn_", "")
            right = printed and p["extra"] > 0.8 * xmax        # 오른쪽 끝 이름표는 왼쪽으로 붙여 판 안에 둔다
            off = ((2, 5) if i % 2 == 0 else (2, -10)) if printed else ((3, 10) if i % 2 == 0 else (3, -16))
            if right:                                          # 오른쪽 쌍은 점 아래에 두 줄로 — 왼쪽 쌍의 이름표와 겹치지 않게
                off = (2, -10) if i % 2 == 0 else (2, -19)
            ax.annotate(name, (p["extra"], ytuned), textcoords="offset points", fontsize=fs_note,
                        xytext=(-off[0], off[1]) if right else off, ha="right" if right else "left")
        ax.set_xlim(0, xmax)
        ax.set_ylim(min(ys), max(ys))
        ax.set_xlabel("추가 우회 (m)" if printed else "비행 대비 지상 추가 우회 (m)")
        ax.set_ylabel(ylab)
        ax.set_title(title, fontsize=7.5 if printed else 10)
        if not printed or i_ax == 0:
            ax.legend(loc="lower right", fontsize=5.5 if printed else 8)
    if not printed:
        fig.suptitle("지상 / 비행 국면 지도 — 초록 지상 · 빨강 비행 · 큰 원 상황별 · 공개 맵 (채움 = 튜닝 값에서 비행)",
                     fontsize=10 if column else 12)
    fig.tight_layout(pad=0.3 if printed else 1.08, w_pad=0.8 if printed else None)
    out = os.environ.get("PHASE_OUT") or (f"{FIG}_column" if column else f"{FIG}")
    fig.savefig(f"{out}.png", dpi=300 if printed else 150)
    fig.savefig(f"{out}.pdf")
    print("그림:", f"{out}.png", "· .pdf")


if __name__ == "__main__":
    sys.exit(main())
