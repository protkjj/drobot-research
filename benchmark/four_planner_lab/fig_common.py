"""논문용 그림 스크립트(plot_*.py)가 같이 쓰는 것 — 경로, 스타일, 색, 저장, 배치 점검.

그림 안 글자는 영어다. 폰트는 matplotlib 에 들어 있는 DejaVu Sans 로 고정했다 —
어느 PC 에서 다시 그려도 글자 폭이 같아 배치가 달라지지 않는다.

색은 네 그림이 한 벌을 같이 쓴다 (색각 이상 검사를 통과한 순서: 파랑, 주황, 청록, 노랑).
    파랑 = 지상 주행 / rover_only        주황 = 비행 / drone_only
    청록 = shortest_hybrid               노랑 = proposed
글자는 늘 먹색·회색이다. 색은 선·막대·점에만 쓴다.

크기는 논문에 들어갈 실제 크기(인치)로 잡는다: 두 단 너비 7.16, 한 단 너비 3.5.
"""
from __future__ import annotations

import contextlib
import importlib.util
import io
import sys
import warnings
from pathlib import Path

LAB = Path(__file__).resolve().parent            # benchmark/four_planner_lab
BENCH = LAB.parent                               # benchmark
REPO = BENCH.parent
RESULTS = LAB / 'results'                        # 오프라인 계산 결과
SIM_RESULTS = BENCH / 'results'                  # Gazebo 실행 기록
FIG_DIR = REPO / 'documents/reports/figures'     # 그림이 나가는 곳

for _p in (BENCH, LAB):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# 3D 축을 못 불러온다는 경고는 설치 환경 문제이고 여기 그림(2D)과 무관하다.
warnings.filterwarnings('ignore', message='Unable to import Axes3D')

import plotstyle  # noqa: E402,F401  저장소 관례 — 화면 없는 백엔드(Agg)를 고른다
import matplotlib as mpl  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import PathPatch  # noqa: E402
from matplotlib.path import Path as MplPath  # noqa: E402
from matplotlib.text import Text  # noqa: E402

COL1, COL2 = 3.5, 7.16                           # 한 단 / 두 단 너비 (인치)

INK, INK2 = '#191919', '#666666'                 # 글자: 본문 / 보조
GRID, AXIS, SURFACE = '#e7e7e7', '#c2c2c2', '#ffffff'
C_GROUND, C_AIR, C_SHORT, C_PROP = '#257de0', '#f47230', '#00b894', '#f2a600'
C_FAIL = '#dc3c3d'                               # 실패 표시 전용 (계열 색으로 쓰지 않는다)

mpl.rcParams.update({
    'font.family': ['DejaVu Sans'], 'font.size': 7.0, 'axes.unicode_minus': True,
    'mathtext.fontset': 'dejavusans',
    'text.color': INK, 'axes.labelcolor': INK2, 'axes.labelsize': 7.5, 'axes.titlesize': 7.5,
    'xtick.color': INK2, 'ytick.color': INK2, 'xtick.labelsize': 6.8, 'ytick.labelsize': 6.8,
    'xtick.major.size': 2.5, 'ytick.major.size': 2.5, 'xtick.major.width': 0.6, 'ytick.major.width': 0.6,
    'xtick.minor.size': 1.5, 'ytick.minor.size': 1.5, 'xtick.minor.width': 0.5, 'ytick.minor.width': 0.5,
    'axes.edgecolor': AXIS, 'axes.linewidth': 0.6, 'axes.facecolor': SURFACE,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.axisbelow': True,
    'grid.color': GRID, 'grid.linewidth': 0.5, 'grid.linestyle': '-',
    'lines.linewidth': 1.6, 'lines.solid_capstyle': 'round', 'lines.dash_capstyle': 'butt',
    'legend.frameon': False, 'legend.fontsize': 6.8,
    'figure.facecolor': SURFACE, 'savefig.facecolor': SURFACE, 'figure.dpi': 100,
    'pdf.fonttype': 42, 'ps.fonttype': 42,       # PDF 에 글자를 글자로(TrueType) 넣는다
})


def axes_in(fig, left: float, bottom: float, width: float, height: float, **kw):
    """그림 왼쪽 아래 기준 인치 좌표로 축을 놓는다 (배치를 고정해 두려고)."""
    fw, fh = fig.get_size_inches()
    return fig.add_axes([left / fw, bottom / fh, width / fw, height / fh], **kw)


def data_per_point(ax) -> tuple[float, float]:
    """화면 1 pt 가 데이터 좌표로 얼마인가 (x, y). 축 위치와 범위를 정한 뒤에 부를 것."""
    inv = ax.transData.inverted()
    (x0, y0), (x1, y1) = inv.transform(ax.figure.dpi_scale_trans.transform([(0, 0), (1, 1)]))
    return abs(x1 - x0) / 72.0, abs(y1 - y0) / 72.0


def hbar(ax, y: float, value: float, thickness: float, color: str, radius_pt: float = 1.2, **kw):
    """0 에서 value 까지 가는 가로 막대. 값 쪽 끝만 둥글고 기준선 쪽은 직각이다.

    막대의 오른쪽 끝은 정확히 value 다 (둥근 모서리는 그 안쪽으로 깎는다).
    """
    px, py = data_per_point(ax)
    rx, ry = min(radius_pt * px, abs(value)), min(radius_pt * py, thickness / 2)
    lo, hi, v = y - thickness / 2, y + thickness / 2, value
    verts = [(0, lo), (v - rx, lo), (v, lo), (v, lo + ry), (v, hi - ry), (v, hi), (v - rx, hi), (0, hi), (0, lo)]
    codes = [MplPath.MOVETO, MplPath.LINETO, MplPath.CURVE3, MplPath.CURVE3, MplPath.LINETO,
             MplPath.CURVE3, MplPath.CURVE3, MplPath.LINETO, MplPath.CLOSEPOLY]
    patch = PathPatch(MplPath(verts, codes), facecolor=color, edgecolor='none', lw=0, **kw)
    ax.add_patch(patch)
    return patch


def load_tune_weights(p_g: float, p_a: float, w_s: float):
    """tune_weights.py 를 고치지 않고 인자만 넣어 그대로 돌린 뒤 그 모듈을 돌려준다.

    그 파일은 import 하는 순간 sys.argv 를 읽어 계산하고 표를 찍는다. 그래서 argv 를 잠깐 바꾸고
    출력은 버린다. 인자를 셋만 주므로 JSON 은 쓰지 않는다. 돌려받은 모듈에서
    front · knee · ideal · out · rhos · lstar() · totals() 와 상수들을 꺼내 쓴다.
    """
    path = LAB / 'tune_weights.py'
    spec = importlib.util.spec_from_file_location(f'_tune_weights_{p_g:g}_{p_a:g}_{w_s:g}', path)
    mod = importlib.util.module_from_spec(spec)
    argv = sys.argv
    sys.argv = [str(path), repr(float(p_g)), repr(float(p_a)), repr(float(w_s))]
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            spec.loader.exec_module(mod)
    finally:
        sys.argv = argv
    return mod


def _drawn_texts(fig) -> list[Text]:
    """실제로 그려지는 글자만 고른다 (범위 밖 눈금 글자, 꺼 둔 축의 글자는 뺀다)."""
    skip = set()
    for ax in fig.axes:
        for axis, lim in ((ax.xaxis, ax.get_xlim()), (ax.yaxis, ax.get_ylim())):
            lo, hi = sorted(lim)
            span = (hi - lo) or 1.0
            for tick in axis.get_major_ticks() + axis.get_minor_ticks():
                inside = lo - 1e-9 * span <= tick.get_loc() <= hi + 1e-9 * span
                for lab in (tick.label1, tick.label2):
                    if not (inside and ax.axison and lab.get_visible()):
                        skip.add(lab)
            if not ax.axison:
                skip.update((axis.label, axis.offsetText))
    return [t for t in fig.findobj(Text) if t not in skip and t.get_visible() and t.get_text().strip()]


def layout_issues(fig) -> list[str]:
    """그림 밖으로 잘린 글자와 서로 겹친 글자를 찾아 문장으로 돌려준다 (없으면 빈 목록)."""
    fig.canvas.draw()
    rend = fig.canvas.get_renderer()
    w, h = fig.canvas.get_width_height()
    boxes = []
    for t in _drawn_texts(fig):
        bb = t.get_window_extent(rend)
        if bb.width > 0 and bb.height > 0:
            boxes.append((t.get_text().replace('\n', ' / '), bb))
    out = []
    for s, bb in boxes:
        if bb.x0 < -0.5 or bb.y0 < -0.5 or bb.x1 > w + 0.5 or bb.y1 > h + 0.5:
            out.append(f'잘림: "{s}"')
    for i, (s1, b1) in enumerate(boxes):
        for s2, b2 in boxes[i + 1:]:
            if min(b1.x1, b2.x1) - max(b1.x0, b2.x0) > 1.0 and min(b1.y1, b2.y1) - max(b1.y0, b2.y0) > 1.0:
                out.append(f'겹침: "{s1}" <-> "{s2}"')
    return out


def save(fig, stem: str) -> list[Path]:
    """PNG(300 dpi)와 PDF 로 저장한다. 글자가 잘리거나 겹치면 저장하면서 경고를 찍는다."""
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    for issue in layout_issues(fig):
        print(f'  [배치 경고] {stem} — {issue}')
    paths = []
    for ext, kw in (('png', {'dpi': 300}), ('pdf', {'metadata': {'CreationDate': None}})):
        path = FIG_DIR / f'{stem}.{ext}'
        fig.savefig(path, **kw)
        paths.append(path)
        print(f'저장 {path.relative_to(REPO)}')
    plt.close(fig)
    return paths
