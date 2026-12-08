"""상황별 맵 정의 — 오프라인 비교(scenarios.py)와 Gazebo 월드(make_worlds.py)가 같이 읽는다.

좌표는 월드 좌표 (m). 로봇은 +x 방향으로 간다.
전역 costmap 이 x [-2, 28], y [-2, 18] 로 고정이라 모든 맵을 그 안에 넣었다.

치수 근거
    0.04 m 문턱                  로버가 밟고 지나가는 높이 (단차 한계 0.05 m 아래)
    0.10 m 턱                    로버가 못 넘는 높이 (단차 한계 위). 시뮬 로봇은 8 cm 에서 멈춘다
    0.02 · 0.03 · 0.05 · 0.06 m  턱 높이 사다리 — 한계 아래 둘, 한계와 같은 것, 한계 바로 위 (STEP_LADDER)
    0.2 m 허들 · 1.2 m 통로      구조 로봇 시험장 규격(20 cm 허들, 통로 폭 1.2 m)
    0.5 m 상자·바리케이드        로버(0.15 m)는 못 넘고 비행(1.55 m 이하)으로는 넘는 높이
    3.0 m 벽                     어떤 방식으로도 못 넘는다
    2.0 m 벽 (공개 맵)          World Collection 의 벽 높이. 천장 2.5 m 에서는 날아 넘지 못한다 (넘을 수 있는 높이 1.55 m)

boxes: (x0, x1, y0, y1, 높이)
wall:  (두께, 높이) — 방 둘레 벽. 안 적으면 (WALL_T, WALL_H). None 이면 따로 만들지 않는다 (공개 맵 — 둘레 벽이 boxes 에 들어 있다)
"""
from __future__ import annotations

import json
import math
import random
from pathlib import Path

WALL_H = 3.0
WALL_T = 0.1
SILL_H = 0.04     # 밟고 지나가는 문턱 — 단차 한계(elevation_layer 의 max_step_height 0.05 m) 아래
CURB_H = 0.10     # 못 넘는 턱 — 단차 한계 위, 주행 가능 높이(rover_traversable_max 0.15 m) 아래

_ROOM = dict(size=(20.0, 6.0), start=(1.0, 3.0), goal=(19.0, 3.0))


def _step_room(height, desc):
    """scn_sill · scn_curb 와 같은 방 · 같은 자리 · 같은 깊이(0.2 m)에 높이만 다른 턱 하나."""
    return dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0),
                boxes=[(9.9, 10.1, 0.1, 8.7, height)], desc=desc)


# --- 공개 맵: World Collection ---------------------------------------------------------------------
# 원본: https://github.com/mertgulerx/world-collection (Mert Güler, Apache-2.0, 커밋 b9702a9).
#       허가서 사본 · 받는 법 · 고른 규칙은 benchmark/world_collection/README.md.
# 벽 상자와 시작 자세는 benchmark/world_collection/worlds.json 에 있다 (make_worlds_json.py 가 원본 SDF 에서 옮겨 적는다).
# 고친 것: 좌표를 왼쪽 아래 모서리가 (0, 0) 이 되게 옮겼다. 형상은 원본과 같다. 둘레 벽도 상자 목록에 들어 있어
#          wall=None 이다 (따로 만들지 않는다). 벽은 2.0 m 라 천장 2.5 m 에서는 날아 넘지 못한다.
# 출발 · 목표: 원본의 시작 자세 쌍 가운데 지상으로 가는 길이 가장 긴 쌍 (미로는 모서리 칸 → 맞은편 모서리 칸,
#              창고 RP2 는 입구 S1 → 오른쪽 위 사무실의 안쪽 방 — 이 셋은 우리가 정했다).
_WC = json.loads((Path(__file__).resolve().parents[1] / 'world_collection' / 'worlds.json').read_text())
_WC_SCENARIOS = {
    name: dict(size=tuple(w['size']), wall=None, start=tuple(w['start']), goal=tuple(w['goal']),
               boxes=[tuple(b) for b in w['boxes']], source=w['world'],
               desc=f"World Collection {w['world']} — 원본 그대로 (경로 {w['route']})")
    for name, w in _WC['worlds'].items()}


def _door_gaps(walls, y0, y1, x_lo, x_hi):
    """y0~y1 줄에 놓인 벽 조각들 사이의 틈 [(x0, x1)] — 문. x_lo · x_hi 는 둘레 벽의 안쪽 면."""
    segs = sorted((b[0], b[1]) for b in walls if abs(b[2] - y0) < 1e-9 and abs(b[3] - y1) < 1e-9)
    edges = [x_lo] + [v for s in segs for v in s] + [x_hi]
    return [(round(a, 3), round(b, 3)) for a, b in zip(edges[0::2], edges[1::2]) if b - a > 1e-6]


# 변형 scn_wc_sc4_blocked — SC4 (복도 y 5.4~8.4, 폭 3 m. 위아래로 5 x 5 m 방 열 개, 문은 모두 폭 1.2 m, 벽 두께 0.2 m) 에
# 규칙 둘만 더했다.
# 규칙 1 — 모든 문에 4 cm 문턱. 문 폭(1.2 m)을 다 채우고 깊이는 벽 두께(0.2 m)와 같다. 문은 복도 벽의 벽 조각 사이 틈에서 구한다.
_SC4 = _WC_SCENARIOS['scn_wc_sc4']
_WC_WALL_T = 0.2
_WC_CORRIDOR = (5.4, 8.4)                       # 복도의 y 범위
_SC4_SILLS = [(x0, x1, y0, y1, SILL_H)
              for y0, y1 in ((_WC_CORRIDOR[1], _WC_CORRIDOR[1] + _WC_WALL_T), (_WC_CORRIDOR[0] - _WC_WALL_T, _WC_CORRIDOR[0]))
              for x0, x1 in _door_gaps(_SC4['boxes'], y0, y1, _WC_WALL_T, _SC4['size'][0] - _WC_WALL_T)]
assert len(_SC4_SILLS) == 10 and all(abs((b[1] - b[0]) - 1.2) < 1e-9 for b in _SC4_SILLS)
# 규칙 2 — 복도를 0.5 m 바리케이드로 막는다. 자리는 출발(x 2.1)과 목표 방의 문 가운데(x 18.3)의 중간(x 10.2),
# 깊이는 벽 두께(0.2 m), 복도 폭을 다 채운다. 이 층에는 돌아갈 길이 없어 (고리 0 개) 지상으로는 목표에 못 간다.
# 문을 막지 않고 복도를 막은 이유: 문은 폭 1.2 m 라 그 사이를 날아 지나가면 양옆 벽과의 여유가 0.25 m 뿐이다
# (비행 몸체 반경 0.35 m). 복도(폭 3 m)에서 넘으면 여유가 1.15 m 이고, 목표 방으로 들어갈 때 문턱도 밟게 된다.
_SC4_BARRICADE_X = round((_SC4['start'][0] + _SC4['goal'][0]) / 2, 3)
_SC4_BARRICADE = (round(_SC4_BARRICADE_X - _WC_WALL_T / 2, 3), round(_SC4_BARRICADE_X + _WC_WALL_T / 2, 3),
                  _WC_CORRIDOR[0], _WC_CORRIDOR[1], 0.5)

# 나머지 맵의 변형 — worlds.json 의 variant (없는 맵은 만들지 않는다: SC4 는 위의 것, SC7 은 좁은 통로가 없다). 두 가지다.
#   scn_wc_<월드>_blocked   상자 둘을 더한다: 통로를 막은 0.5 m 바리케이드(barricade) + 그 뒤의 4 cm 문턱(sill)
#   scn_wc_rp2_lowered      높이를 바꾼다: 출발-목표 직선이 지나는 선반 셋을 3 m -> 0.5 m (lowered), 사무실의 두 문에 4 cm 문턱(sills).
#                           창고는 통로가 여럿이라 하나를 막아도 옆 통로로 0.3 m 만 돌면 된다 — 막는 변형은 효과가 없다
def _variant(name, w):
    """(변형 이름, 장면, 더한 상자, 낮춘 상자) — worlds.json 의 variant 한 건."""
    base, v = _WC_SCENARIOS[name], w['variant']
    if 'lowered' in v:
        low = {tuple(b[:4]): b[4] for b in v['lowered']}
        assert sum(1 for b in base['boxes'] if b[:4] in low) == len(low), f'{name}: 낮출 상자가 원본에 없다'
        added = [tuple(b) for b in v['sills']]
        boxes = [b[:4] + (low[b[:4]],) if b[:4] in low else b for b in base['boxes']] + added
        desc = (f"World Collection {w['world']} + 선반 {len(low)} 개를 {v['lowered_from_m']:g} -> {v['lowered'][0][4]:g} m 로 낮춤 "
                f"+ 문 {len(added)} 개에 4 cm 문턱")
        return f'{name}_lowered', dict(base, boxes=boxes, desc=desc), added, [tuple(b) for b in v['lowered']]
    added = [tuple(v['sill']), tuple(v['barricade'])]
    desc = f"World Collection {w['world']} + 통로를 막은 0.5 m 바리케이드 + 그 뒤의 4 cm 문턱"
    return f'{name}_blocked', dict(base, boxes=base['boxes'] + added, desc=desc), added, []


_WC_VARIANT_LIST = [(name,) + _variant(name, w) for name, w in _WC['worlds'].items() if w.get('variant')]
_WC_VARIANTS = {v: s for _, v, s, _, _ in _WC_VARIANT_LIST}


# 설계한 두 맵 (2026-12-01 저녁) — 공개 맵의 배치를 가져와 높이 · 크기를 바꾼 것. 규칙으로 놓은 변형이 아니다.
# '꼭 날아야 하는 곳에서만 난다' 로 보이는 까닭은 제안 방식에게 비행 한 번이 주행 약 60 m 값이기 때문이다 (가중치 0.39 / 0.20 / 0.41).
# 벽을 넘어 아끼는 길이 그보다 길면 막히지 않아도 난다 — 그것을 보는 맵과, 낮은 블록을 밟고 지나가는 맵이다.
#   scn_wc_sc8_x15_low   SC8(지그재그 복도)을 1.5 배로 키우고 복도 사이의 벽을 0.5 m 로 낮춘 것.
#                        원본 크기에서는 벽 하나를 넘어 아끼는 길이 52 m 라 벽을 낮춰도 128 m 를 달린다 (플래너만 확인).
#                        1.5 배면 79 m 라 제안 방식이 두 번 넘는다: 8.22 Wh · 204 s. 로버 only 는 187 m 를 달려 5.71 Wh · 623 s,
#                        최단거리는 네 번 넘어 15.49 Wh · 191 s, 드론 only 는 29.80 Wh · 105 s — 네 방식이 모두 갈린다 (플래너만)
#   scn_wc_sc7b_steps    SC7b(블록 90 개)의 1.2 m 블록을 4 cm 로 낮춘 것 — 계획으로는 돌아가지 않고 밟고 지나간다 (턱 4 번).
#                        Gazebo 에서는 넓은 판에 비스듬히 올라서며 가장자리마다 선다 (108 s 계획에 197~241 s) — 본실험에 쓰지 않는다
def _inner(b, size, edge=0.35):
    """둘레 벽이 아닌 상자인가 — 맵 가장자리에서 edge 안쪽에만 놓인 상자는 둘레 벽이다."""
    return not (b[1] <= edge or b[0] >= size[0] - edge or b[3] <= edge or b[2] >= size[1] - edge)


_SC8, _SC7B = _WC_SCENARIOS['scn_wc_sc8'], _WC_SCENARIOS['scn_wc_sc7b']
_SC8_K, _SC8_LOW_H, _SC7_STEP_H = 1.5, 0.5, SILL_H
_k = lambda v: round(v * _SC8_K, 4)                                   # noqa: E731
_WC_DESIGNED = {
    'scn_wc_sc8_x15_low': dict(
        size=(_k(_SC8['size'][0]), _k(_SC8['size'][1])), wall=None,
        start=(_k(_SC8['start'][0]), _k(_SC8['start'][1])), goal=(_k(_SC8['goal'][0]), _k(_SC8['goal'][1])),
        boxes=[(_k(b[0]), _k(b[1]), _k(b[2]), _k(b[3]), _SC8_LOW_H if _inner(b, _SC8['size']) else b[4]) for b in _SC8['boxes']],
        source=_SC8['source'], desc='World Collection SC8 을 1.5 배로 + 복도 사이의 벽을 0.5 m 로 — 골라서 날아 넘는 맵'),
    'scn_wc_sc7b_steps': dict(
        _SC7B, boxes=[b[:4] + (_SC7_STEP_H,) if abs(b[4] - 1.2) < 1e-9 else b for b in _SC7B['boxes']],
        desc='World Collection SC7b + 1.2 m 블록 90 개를 4 cm 로 — 밟고 지나가는 맵'),
}
assert sum(1 for b in _WC_DESIGNED['scn_wc_sc8_x15_low']['boxes'] if b[4] == _SC8_LOW_H) == sum(
    1 for b in _SC8['boxes'] if _inner(b, _SC8['size'])) > 0
assert sum(1 for b in _WC_DESIGNED['scn_wc_sc7b_steps']['boxes'] if b[4] == _SC7_STEP_H) == 90


# 벽 높이를 섞은 둘 (2026-12-02 밤) — SC8 1.5 배에서 긴 벽 넷(길이 20 m 넘는 것)에 아래(y 작은 쪽)부터 높이를 준다.
# 작은 기둥 일곱과 둘레는 원본 그대로(2 m). 규칙(벽 순서별 높이)으로 만든 후보 열 개 가운데 둘이다
# (dumps 의 switch_candidates.py — 1.5 · 2 배 x 높이 조합 다섯, 플래너만. README '설계한 맵' 의 표).
#   scn_wc_sc8_x15_l2l2   0.5 · 2 · 0.5 · 2 m — 네 방식의 전략이 모두 갈린다: 제안은 낮은 벽 둘을 짧게 두 번 넘고
#                         (8.35 Wh · 232 s), 최단거리는 한 번에 13.8 m 를 날아 둘을 넘는다 (11.90 Wh · 201 s),
#                         로버 only 는 지그재그 187 m (5.71 Wh · 623 s), 드론 only 36.7 Wh (플래너만)
#   scn_wc_sc8_x15_sp2l2  문턱 4 cm · 2 · 0.5 · 2 m — 한 경로에 주행 · 턱 밟기 · 비행: 제안 = 최단거리 5.11 Wh · 218 s,
#                         로버 only 3.71 Wh · 405 s (플래너만)
def _sc8_mixed(heights, desc):
    longs = sorted([b for b in _SC8['boxes'] if _inner(b, _SC8['size']) and b[1] - b[0] > 20.0], key=lambda b: b[2])
    assert len(longs) == len(heights) == 4
    h = {tuple(b): v for b, v in zip(longs, heights)}
    return dict(_WC_DESIGNED['scn_wc_sc8_x15_low'],
                boxes=[(_k(b[0]), _k(b[1]), _k(b[2]), _k(b[3]), h.get(tuple(b), b[4])) for b in _SC8['boxes']], desc=desc)


_WC_DESIGNED['scn_wc_sc8_x15_l2l2'] = _sc8_mixed(
    (_SC8_LOW_H, 2.0, _SC8_LOW_H, 2.0), 'World Collection SC8 을 1.5 배로 + 긴 벽 넷을 아래부터 0.5 · 2 · 0.5 · 2 m — 높이를 섞은 맵')
_WC_DESIGNED['scn_wc_sc8_x15_sp2l2'] = _sc8_mixed(
    (SILL_H, 2.0, _SC8_LOW_H, 2.0), 'World Collection SC8 을 1.5 배로 + 긴 벽 넷을 아래부터 문턱 4 cm · 2 · 0.5 · 2 m — 높이를 섞은 맵')

SCENARIOS = {
    # 장애물 없음 — 기준선. 지상 방식은 모두 같아야 한다.
    'scn_open': dict(_ROOM, boxes=[], desc='장애물 없는 18 m 직선'),

    # 0.5 m 상자, 옆에 1.2 m 통로 — 조금만 돌면 된다.
    'scn_short_detour': dict(_ROOM, boxes=[(9.5, 10.5, 0.1, 4.7, 0.5)],
                             desc='0.5 m 상자, 옆에 1.2 m 통로 (우회 짧음)'),

    # 방 전체를 막은 0.5 m 바리케이드 — 지상으로는 못 간다.
    'scn_blocked': dict(_ROOM, boxes=[(9.5, 10.5, 0.1, 5.9, 0.5)],
                        desc='통로 없이 막힌 0.5 m 바리케이드'),

    # 세 장애물: 0.2 m 허들(통로 있음) → 막힌 0.5 m 바리케이드 → 0.5 m 상자(통로 있음)
    'scn_mixed': dict(_ROOM, boxes=[(5.0, 5.4, 0.1, 4.7, 0.2),
                                    (9.5, 10.5, 0.1, 5.9, 0.5),
                                    (14.5, 15.5, 1.3, 5.9, 0.5)],
                      desc='허들(통로 있음) + 막힌 바리케이드 + 상자(통로 있음)'),

    # 가운데 방들을 한 바퀴 도는 복도. 아래 복도가 0.5 m 바리케이드로 막혀 있어
    # 지상으로는 반대편으로 돌아야 한다 (직선 5 m, 실제 플래너의 지상 경로 69 m).
    'scn_loop': dict(size=(27.0, 17.0), start=(11.0, 1.5), goal=(16.0, 1.5),
                     boxes=[(2.0, 25.0, 3.0, 14.0, WALL_H),
                            (13.0, 14.0, 0.1, 3.0, 0.5)],
                     desc='복도가 막혀 한 바퀴(약 69 m) 돌아야 하는 층'),

    # 넘을 수 없는 3 m 벽, 옆에 1.2 m 통로 — 모두 돌아가야 한다.
    'scn_tall': dict(_ROOM, boxes=[(9.5, 10.5, 0.1, 4.7, WALL_H)],
                     desc='넘을 수 없는 벽, 옆에 1.2 m 통로'),

    # --- 2026-11-29 추가: 최단거리 하이브리드와 갈리는 맵 (20 x 10 m 방) -----------------
    # 0.5 m 상자, 통로가 멀다. 돌아가면 5.5 m 더 길다 — 이착륙으로 오르내리는 1.6 m 보다 확실히
    # 길고 손익분기(약 52 m)보다 확실히 짧다. 최단거리는 넘어가고 제안 방식은 돌아간다.
    # scn_short_detour 를 대신한다 (그 맵은 우회가 0.55 m 길 뿐이라 판정이 격자 오차에 걸린다).
    'scn_detour': dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0),
                       boxes=[(9.5, 10.5, 0.1, 8.7, 0.5)],
                       desc='0.5 m 상자, 통로가 멀다 (우회 +5.5 m)'),

    # scn_mixed 를 같은 이유로 넓힌 것: 허들(위쪽 통로) → 막힌 바리케이드 → 상자(아래쪽 통로).
    # 제안 방식은 바리케이드만 넘고 나머지는 돈다. 최단거리는 셋 다 넘는다.
    'scn_mixed_wide': dict(size=(20.0, 10.0), start=(1.0, 5.0), goal=(19.0, 5.0),
                           boxes=[(5.0, 5.4, 0.1, 8.7, 0.2),
                                  (9.5, 10.5, 0.1, 9.9, 0.5),
                                  (14.5, 15.5, 1.3, 9.9, 0.5)],
                           desc='허들(통로 멂) + 막힌 바리케이드 + 상자(통로 멂)'),

    # --- 2026-11-30 추가: 밟고 지나가는 턱 ---------------------------------------------------
    # scn_detour 와 같은 방 · 같은 출발과 목표 · 같은 통로에서 장애물만 낮은 문턱으로 바꿨다
    # (높이 4 cm, 깊이 0.2 m). 단차 한계(0.05 m) 이하라 바퀴로 그냥 넘는다 — 돌아가지도(+5.5 m)
    # 날지도 않는다. 같은 자리가 0.5 m 상자면 돌아가고(scn_detour), 통로까지 막히면 넘어간다
    # (scn_blocked): 장애물의 높이와 통로가 '밟고 지나가기 · 우회 · 비행' 을 가른다.
    # 깊이를 바퀴 축간 거리(0.234 m)보다 짧게 잡았다 — 몸체가 턱 위에 수평으로 서는 순간이 없어야
    # TF 가 모르는 높이(z)로 카메라가 바닥을 재는 일이 없다 (기울어 있는 동안은 재지 않는다).
    # 시뮬 로봇은 곧장 몰았을 때 7 cm 문턱까지 넘고 8 cm 에서 멈췄다.
    'scn_sill': dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0),
                     boxes=[(9.9, 10.1, 0.1, 8.7, SILL_H)],
                     desc='4 cm 문턱 (깊이 0.2 m), 통로가 멀다 — 밟고 지나간다'),

    # 같은 자리 · 같은 깊이에서 높이만 10 cm 로 올린 것 — 단차 한계를 넘어 바퀴로는 못 넘는다.
    # 주행 가능 높이(0.15 m)보다는 낮아, 높이만 보면 넘을 수 있어 보이는 구간이다 (지형 등급이 단차로 막는다).
    # 제안 방식과 로버 only 는 돌아가고(+5 m), 최단거리는 날아서 넘는다. scn_sill 과 견주면 높이 6 cm 차이가
    # '밟고 지나가기' 와 '우회' 를 가른다.
    'scn_curb': dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0),
                     boxes=[(9.9, 10.1, 0.1, 8.7, CURB_H)],
                     desc='10 cm 턱 (깊이 0.2 m), 통로가 멀다 — 못 넘어 돌아간다'),

    # --- 2026-12-01 추가: 밟고 지나가기 · 우회 · 비행이 한 경로에 다 나오는 맵 -----------------
    # scn_detour 의 상자 자리에 10 cm 단(깊이 1 m)을 놓고, 그 옆 통로(1.2 m)에 4 cm 문턱을, 뒤에
    # 통로 없는 0.5 m 바리케이드를 놓았다. 같은 방 · 같은 출발과 목표다.
    #   제안 방식      단을 돌아 통로의 문턱을 밟고 지나가고, 바리케이드만 날아 넘는다 (비행 1 회)
    #   최단거리       단과 바리케이드를 둘 다 날아 넘는다 (비행 2 회)
    #   로버 only      바리케이드에 막혀 길이 없다
    #   드론 only      전 구간 비행
    # 장애물이 하나인 맵에서는 가장 좋은 답이 한 가지 방법이라 그 방법을 쓰는 비교 대상과 결과가 같다.
    # 여기서는 장애물마다 맞는 방법이 달라 네 방식 가운데 제안 방식과 같은 것이 없다.
    # 통로의 문턱이 10 cm 면(못 넘으면) 제안 방식도 두 번 날아 최단거리와 같아진다
    # (플래너 단독 실행 7.84 Wh, 문턱이 4 cm 일 때는 4.35 Wh) — 밟고 지나가기가 결과를 가른다.
    # 문턱을 통로 한가운데에 둔 이유: 돌아가는 경로가 통로를 지날 때는 진행 방향이 x 축과 4° 안으로
    # 나란해 (scn_detour 실행 기록, x 9.9~10.1 에서 +0.4° ~ -3.5°) 문턱을 거의 수직으로 넘는다.
    # 방 가운데에 문턱을 따로 두면 통로로 가는 대각선 경로가 40° 쯤 비스듬히 넘게 되는데,
    # Gazebo 에서 확인한 것은 수직으로 넘는 경우뿐이다.
    'scn_mixed_step': dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0),
                           boxes=[(9.5, 10.5, 0.1, 8.7, CURB_H),
                                  (9.9, 10.1, 8.7, 9.9, SILL_H),
                                  (14.5, 15.5, 0.1, 9.9, 0.5)],
                           desc='10 cm 단(통로에 4 cm 문턱) + 막힌 0.5 m 바리케이드 — 밟고 · 돌고 · 난다'),

    # --- 2026-12-01 추가: 턱 높이 사다리 ------------------------------------------------------
    # scn_sill(4 cm) · scn_curb(10 cm) 와 같은 방 · 같은 자리 · 같은 깊이에서 턱의 높이만 바꾼 네 맵.
    # 밟고 올라서는 값(에너지 세트의 step_over 표)은 높이마다 다르고, 단차 한계(0.05 m)를 넘으면
    # 밟고 지나가지 않는다 — 그 둘을 높이 순서대로 보인다 (STEP_LADDER: 2 · 3 · 4 · 5 · 6 · 10 cm).
    #   2 · 3 cm   한계 아래. 밟고 지나간다
    #   5 cm       한계와 같다. 플래너는 밟고 지나가는 길을 낸다. Gazebo 에서는 카메라가 잰 높이가
    #              한계에 걸쳐 턱 앞에서 한 번 설 수 있다 (RUN.md 5 절 표) — 이 맵은 그 경계를 보는 맵이다
    #   6 cm       한계 바로 위. 시뮬 로봇은 곧장 몰면 7 cm 까지 넘지만 플래너는 밟지 않고 돌아간다
    'scn_step_2cm': _step_room(0.02, '2 cm 문턱 (깊이 0.2 m), 통로가 멀다 — 밟고 지나간다'),
    'scn_step_3cm': _step_room(0.03, '3 cm 문턱 (깊이 0.2 m), 통로가 멀다 — 밟고 지나간다'),
    'scn_step_5cm': _step_room(0.05, '5 cm 문턱 (깊이 0.2 m, 단차 한계와 같다), 통로가 멀다 — 밟고 지나간다'),
    'scn_step_6cm': _step_room(0.06, '6 cm 턱 (깊이 0.2 m, 단차 한계 바로 위), 통로가 멀다 — 못 넘어 돌아간다'),

    # --- 2026-12-01 추가: 공개 맵 — World Collection 의 월드 아홉 개 (원본 그대로) 와 SC4 의 변형 하나 ---
    # 위 _WC_SCENARIOS 참고. 변형은 SC4 에 규칙 둘(모든 문에 문턱 · 복도에 바리케이드)을 더한 것이다.
    **_WC_SCENARIOS,
    'scn_wc_sc4_blocked': dict(_SC4, boxes=list(_SC4['boxes']) + _SC4_SILLS + [_SC4_BARRICADE],
                               desc='World Collection SC4 + 모든 문에 4 cm 문턱 + 복도를 막은 0.5 m 바리케이드'),
    # 나머지 맵의 변형 — 좁은 통로가 경로에 있는 맵마다 상자 둘 (worlds.json 의 variant, make_worlds_json.py 의 규칙):
    # 경로 한가운데의 좁은 통로를 막은 0.5 m 바리케이드, 그 뒤(경로의 3/4 쯤)의 좁은 통로에 놓은 4 cm 문턱.
    # 창고 RP2 만 높이를 바꾼 변형이다 (scn_wc_rp2_lowered — 선반 셋을 0.5 m 로, 사무실 문 둘에 문턱).
    **_WC_VARIANTS,
    # 설계한 두 맵 — 골라서 날아 넘는 맵(SC8 을 1.5 배로 + 낮은 벽)과 밟고 지나가는 맵(SC7b 의 블록을 4 cm 로). 위 _WC_DESIGNED
    **_WC_DESIGNED,
}


# --- 2026-11-30 추가: 우회 길이 사다리 — 실제 플래너의 손익분기를 잰다 --------------------------
# 본실험 맵 가운데 가중치·에너지 추정에 따라 선택이 갈리는 것은 scn_loop 하나뿐이었다
# (REQUIREMENTS_TRACE F-10). 손익분기(v0 약 47 m · v1 약 52 m · 비행 1650 W 약 58 m)를 가로지르도록
# scn_loop 과 같은 구조에서 가운데 3 m 블록의 폭 W 와 높이 H 만 바꾼다.
#   아래 복도(y 0.1~3)를 0.5 m 바리케이드(x 13~14)가 막고, 지상은 블록을 한 바퀴 돌아야 한다.
#   추가 우회 ≈ 2W + 2H − 1 m (복도 가운데선 기준. 실제 값은 플래너 로그의 지상 거리로 잰다).
#   비행은 바리케이드만 넘는다 — 맵마다 같다.
# 이름의 숫자는 설계상 추가 우회(m)다.
def _ladder(w: float, h: float) -> dict:
    x0, x1 = 13.5 - w / 2, 13.5 + w / 2
    # 방 높이는 블록 위 복도(3 m)가 남게. 우회 66 m 까지는 27 x 17 m 그대로다.
    # 2026-12-02 국면 지도의 63 m 너머를 재려고 블록 높이만 키운 76 · 86 · 101 · 111 을 더했다 —
    # 방이 30 x 20 m 를 넘어 전역 지도를 키워야 한다 (planner_sensitivity GLOBAL_SIZE="32 44").
    return dict(size=(27.0, max(17.0, 3.0 + h + 3.0)), start=(11.0, 1.5), goal=(16.0, 1.5),
                boxes=[(x0, x1, 3.0, 3.0 + h, WALL_H), (13.0, 14.0, 0.1, 3.0, 0.5)],
                desc=f'우회 사다리 — 블록 {w:g} x {h:g} m, 추가 우회 약 {2 * w + 2 * h - 1:g} m')


# --- 지형 시험 (2026-12-07): 경사 · 거칠기 판정이 의도대로 작동하는지 본다 — 본실험 맵이 아니다 -----------------
# 본실험 맵은 윗면이 평평한 상자뿐이라 지형 지도의 경사(15°) · 거칠기(칸 안 표준편차 3 cm) 기준이 한 번도 쓰이지 않았다.
# 경사로: 턱 사다리와 같은 방 · 같은 자리(x 10 m)에 0.12 m 까지 오르는 경사로. 이 도구는 기운 상자를 지원하지 않아
#         RAMP_SLICE 폭의 판을 계단처럼 쌓는다 (10° 면 판마다 0.44 cm). 꼭대기 0.12 m 는 주행 가능 높이 0.15 m 아래 —
#         넘으면 경사와 상관없이 '날아 넘는 높이' 가 된다. 위쪽 y 8.7~9.9 m 가 돌아가는 길이다.
#         기대: 10° 는 '짧은 턱 규칙'(바퀴 축간 0.25 m 안의 오름 ≤ 5 cm)으로 경사 검사 없이 주행, 15° 는 한계와 같아
#         경계, 20° 는 경사 초과로 주행 불가 → 돌아가거나 난다.
# 거친 바닥: 4 cm 블록(칸 5 cm 보다 작다)을 무작위 높이로 깔아 칸 안에 높이 흩어짐을 만든다. 정답 지도는 칸마다 높이가
#         하나라 거칠기가 0 이고 이웃 칸 높이 차(단차)로만 보이므로, 칸 안 거칠기는 센서를 켜야 보인다. 블록은 Gazebo
#         모델 하나에 묶는다 (tiles). 위쪽 y 3.6~4.9 m 가 돌아가는 길이다.
RAMP_H = 0.12
RAMP_SLICE = 0.025
TILE = 0.04


def _ramp_room(deg: float) -> dict:
    t = math.tan(math.radians(deg))
    n = math.ceil(RAMP_H / (RAMP_SLICE * t) - 1e-9)
    x, boxes = 9.4, []
    for k in range(1, n + 1):                                          # 오르막
        boxes.append((round(x + (k - 1) * RAMP_SLICE, 4), round(x + k * RAMP_SLICE, 4), 0.1, 8.7,
                      round(min(RAMP_H, k * RAMP_SLICE * t), 4)))
    x += n * RAMP_SLICE
    boxes.append((round(x, 4), round(x + 0.6, 4), 0.1, 8.7, RAMP_H))   # 꼭대기 0.6 m
    x += 0.6
    for k in range(n, 0, -1):                                          # 내리막
        boxes.append((round(x, 4), round(x + RAMP_SLICE, 4), 0.1, 8.7, round(min(RAMP_H, k * RAMP_SLICE * t), 4)))
        x += RAMP_SLICE
    return dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0), boxes=boxes,
                desc=f'지형 시험 — {deg:g}° 경사로 (0.12 m 까지, 판 {RAMP_SLICE * 100:g} cm), 위쪽으로 돌아가는 길')


def _rough_room(hmax: float, seed: int) -> dict:
    rng = random.Random(seed)
    tiles = []
    for i in range(15):                     # x 9.7 ~ 10.3 m
        for j in range(87):                 # y 0.1 ~ 3.58 m
            x0, y0 = 9.7 + i * TILE, 0.1 + j * TILE
            tiles.append((round(x0, 4), round(x0 + TILE, 4), round(y0, 4), round(y0 + TILE, 4),
                          round(rng.uniform(0.005, hmax), 4)))
    return dict(size=(20.0, 5.0), start=(1.0, 2.0), goal=(19.0, 2.0), boxes=[], tiles=tiles,
                desc=f'지형 시험 — 거친 바닥 (4 cm 블록 높이 0.5~{hmax * 100:g} cm, 시드 {seed}), 위쪽으로 돌아가는 길')


for _deg in (10, 15, 20):
    SCENARIOS[f'scn_ramp_{_deg}'] = _ramp_room(_deg)


def _ramp_cliff_room() -> dict:
    """10° 경사로로 10 cm 단에 오른 뒤 끝이 10 cm 절벽 — 돌아가는 길이 없다 (방 폭 전체).

    단차 규칙은 오르내림을 똑같이 세므로 절벽(10 cm > 5 cm)은 주행으로 내려가지 못한다. 기대: 경사로를 주행으로
    오르고 단 위에서 이륙해 절벽 너머에 내린다. 단 길이 1.5 m 는 가장자리에서 0.45 m 떨어져 뜰 자리를 남긴 값.
    """
    h, t = 0.10, math.tan(math.radians(10))
    n = math.ceil(h / (RAMP_SLICE * t) - 1e-9)
    x, boxes = 9.0, []
    for k in range(1, n + 1):
        boxes.append((round(x + (k - 1) * RAMP_SLICE, 4), round(x + k * RAMP_SLICE, 4), 0.1, 9.9,
                      round(min(h, k * RAMP_SLICE * t), 4)))
    x += n * RAMP_SLICE
    boxes.append((round(x, 4), round(x + 1.5, 4), 0.1, 9.9, h))
    return dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0), boxes=boxes,
                desc='지형 시험 — 10° 경사로로 10 cm 단에 오른 뒤 10 cm 절벽 (돌아가는 길 없음)')


SCENARIOS['scn_ramp_cliff'] = _ramp_cliff_room()

# 고도 간격 사다리 (2026-12-07): 높이가 다른 바리케이드 둘(0.5 m → 1.2 m)을 간격 g 로 — 방 폭 전체라 반드시 난다.
# 비행 고도는 이륙 때 한 번 정해지므로, 한 번에 넘으면 1.2 m 에 맞춘 고도(천장 제한 1.75 m)로 끝까지 난다.
# 나눠 넘으면 0.8 m 로 한 번 · 내려서 주행 · 1.75 m 로 한 번. 기대 경계는 간격 약 6 m (이착륙 한 번의 비용 ÷
# 비행과 주행의 1 m 당 비용 차 + 이착륙 여유 0.45 m x 2).
ALT_GAPS = (2, 4, 5, 6, 7, 8, 10)


def _alt_gap_room(g: float) -> dict:
    a0 = 6.0
    return dict(size=(20.0, 10.0), start=(1.0, 2.0), goal=(19.0, 2.0),
                boxes=[(a0, a0 + 0.3, 0.1, 9.9, 0.5), (a0 + 0.3 + g, a0 + 0.6 + g, 0.1, 9.9, 1.2)],
                desc=f'고도 간격 사다리 — 0.5 m 와 1.2 m 바리케이드, 간격 {g:g} m (돌아가는 길 없음)')


for _g in ALT_GAPS:
    SCENARIOS[f'scn_alt_gap_{_g}'] = _alt_gap_room(_g)
SCENARIOS['scn_rough_mild'] = _rough_room(0.03, 7)
SCENARIOS['scn_rough_strong'] = _rough_room(0.12, 7)


LADDER = {21: (8.0, 3.0), 31: (13.0, 3.0), 41: (18.0, 3.0), 46: (20.5, 3.0),
          51: (23.0, 3.0), 56: (23.0, 5.5), 61: (23.0, 8.0), 66: (23.0, 10.5),
          76: (23.0, 15.5), 86: (23.0, 20.5), 101: (23.0, 28.0), 111: (23.0, 33.0)}
for _d, (_w, _h) in LADDER.items():
    SCENARIOS[f'scn_ladder_{_d}'] = _ladder(_w, _h)

# 사다리 — 본실험 맵이 아니다. 손익분기를 재는 데만 쓴다.
LADDER_SET = tuple(f'scn_ladder_{d}' for d in LADDER)

# 본실험에 쓰는 여섯 맵 (2026-11-29). 순서가 표·그림의 순서다.
MAIN_SET = ('scn_open', 'scn_detour', 'scn_blocked', 'scn_mixed_wide', 'scn_loop', 'scn_tall')

# 턱 두 맵 (2026-11-30) — 같은 배치에서 턱 높이만 4 cm · 10 cm. scn_detour(0.5 m 상자) · scn_blocked 와 함께
# '밟고 지나가기 · 우회 · 비행' 을 가르는 것을 보인다.
# 오프라인 Python 모델(scenarios.py)은 높이만 보고(0.15 m 이하면 주행) 단차 규칙이 없어 10 cm 턱도
# 넘는 것으로 계산한다 — 이 두 맵은 실제 플래너(tools/planner_methods.sh)와 Gazebo 로만 본다.
STEP_SET = ('scn_sill', 'scn_curb')

# 턱이 섞인 맵 (2026-12-01) — 문턱 · 단 · 바리케이드가 한 맵에 있다. 턱 두 맵과 같은 이유로
# 오프라인 Python 모델에는 넣지 않는다 (단차 규칙이 없어 10 cm 단도 넘는 것으로 계산한다).
MIXED_STEP_SET = ('scn_mixed_step',)

# 턱 높이 사다리 (2026-12-01) — 턱 두 맵의 사이와 아래를 채운 네 맵. 같은 이유로 오프라인 Python 모델에는 넣지 않는다.
STEP_HEIGHT_SET = ('scn_step_2cm', 'scn_step_3cm', 'scn_step_5cm', 'scn_step_6cm')
# 높이 순서로 늘어놓은 여섯 맵: 2 · 3 · 4 · 5 · 6 · 10 cm. 표 · 그림의 순서다.
STEP_LADDER = ('scn_step_2cm', 'scn_step_3cm', 'scn_sill', 'scn_step_5cm', 'scn_step_6cm', 'scn_curb')

# 공개 맵 (2026-12-01) — World Collection 의 월드 아홉 개를 원본 그대로 옮긴 것. 순서가 표 · 그림의 순서다.
PUBLIC_SET = tuple(_WC_SCENARIOS)
# 문턱 · 바리케이드를 더한 변형 — SC4 (문마다 문턱 + 복도 바리케이드) 와, 좁은 통로가 경로에 있는 나머지 맵 (상자 둘씩).
# 원본과 짝지어 본다 (PUBLIC_PAIRS). 블록 들판 SC7a · SC7b 는 변형이 없다.
PUBLIC_VARIANT_SET = ('scn_wc_sc4_blocked',) + tuple(_WC_VARIANTS)
# 공개 맵의 배치로 설계한 맵 (규칙으로 놓은 변형이 아니다) — 골라서 날아 넘는 맵 · 밟고 지나가는 맵
PUBLIC_DESIGNED_SET = tuple(_WC_DESIGNED)
PUBLIC_PAIR = ('scn_wc_sc4', 'scn_wc_sc4_blocked')
PUBLIC_PAIRS = (PUBLIC_PAIR,) + tuple((name, v) for name, v, _, _, _ in _WC_VARIANT_LIST)
# 변형마다: 원본에 더한 상자(문턱 · 바리케이드) / 높이를 낮춘 상자(새 높이로) — 그림이 이것으로 표시를 단다
PUBLIC_ADDED = {'scn_wc_sc4_blocked': _SC4_SILLS + [_SC4_BARRICADE], **{v: a for _, v, _, a, _ in _WC_VARIANT_LIST}}
PUBLIC_LOWERED = {'scn_wc_sc4_blocked': [], **{v: lo for _, v, _, _, lo in _WC_VARIANT_LIST}}
# 공개 맵은 오프라인 Python 모델에 넣지 않는다 — 둘레 벽이 그 모델의 것(두께 0.1 m 의 직사각형)과 다르고 변형에는 문턱이 있다.

# 처음 만든 여섯 맵. scn_short_detour · scn_mixed 는 본실험에서 뺐다 — 최단거리 방식의 선택이
# 격자 탐색 오차에 걸리는 '경계' 맵이다 (documents/reports 의 결과 보고서 5 절). 11-29 의 오프라인
# 비교와 Gazebo 1회 실행 기록·그림은 이 여섯 맵의 것이다.
FIRST_SET = ('scn_open', 'scn_short_detour', 'scn_blocked', 'scn_mixed', 'scn_loop', 'scn_tall')


def wall_boxes(size, t=WALL_T, height=WALL_H):
    """방 둘레 벽 네 개 (x0, x1, y0, y1, 높이)."""
    w, h = size
    return [(0.0, w, 0.0, t, height), (0.0, w, h - t, h, height),
            (0.0, t, 0.0, h, height), (w - t, w, 0.0, h, height)]


def walls_of(s):
    """맵 정의 s 의 둘레 벽 — s['wall'] = (두께, 높이) 가 있으면 그 값으로, None 이면 없다 (boxes 에 들어 있다)."""
    wall = s.get('wall', (WALL_T, WALL_H))
    return [] if wall is None else wall_boxes(s['size'], *wall)
