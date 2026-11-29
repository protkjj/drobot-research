#!/usr/bin/env python3
"""전환 판정기 단위 테스트 — ROS 없이 돈다.

패키지 가이드 04 절("독립적으로 테스트 가능한 로직은 별도 파일 + 단위 테스트").
여기서 확인하는 것은 판정 규칙이지 시뮬레이션이 아니다.

실행
    python3 src/drobot_mode_manager/test/test_switch_tracker.py
    (또는 pytest)
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from drobot_mode_manager.switch_tracker import (   # noqa: E402
    AIR_TO_GROUND, FLYING, GROUND, GROUND_TO_AIR, STOPPING, TAKING_OFF, SwitchPoint,
    SwitchTracker)


def plan(up_xy=(1.5, 1.6), down_xy=(1.3, 4.5), e_up=6.6, e_down=4.6, alt=0.8):
    """base_map_h0.5 실측 기록과 같은 모양의 계획."""
    return [
        SwitchPoint(up_xy[0], up_xy[1], GROUND_TO_AIR, alt, e_up, 0),
        SwitchPoint(down_xy[0], down_xy[1], AIR_TO_GROUND, alt, e_down, 0),
    ]


def test_arrival_and_cycle():
    """정상 흐름: 이륙점 도달 -> FLYING -> 착륙점 도달 -> GROUND."""
    tr = SwitchTracker()
    assert tr.set_plan(plan())

    assert tr.update(0.0, 0.0, 0.0, 0.0) is None          # 멀리 있음
    ev = tr.update(1.0, 1.5, 1.6, 0.0)                    # 이륙점 도달
    assert ev is not None and not ev.skipped and ev.blocked is None
    assert ev.point.is_takeoff and ev.stopped
    assert tr.complete(1.0) == FLYING

    assert tr.update(2.0, 1.3, 4.5, 0.0) is not None      # 착륙점 도달
    assert tr.complete(2.0) == GROUND
    assert tr.done


def test_cooldown_blocks_immediate_retrigger():
    """착륙 직후 쿨다운 동안에는 판정을 멈춘다."""
    tr = SwitchTracker(cooldown_after_landing=3.0)
    tr.set_plan(plan() + [SwitchPoint(1.3, 4.5, GROUND_TO_AIR, 0.8, 6.6, 1)])
    tr.update(0.0, 1.5, 1.6, 0.0); tr.complete(0.0)
    tr.update(1.0, 1.3, 4.5, 0.0); tr.complete(1.0)        # 착륙 -> 쿨다운 시작
    assert tr.update(2.0, 1.3, 4.5, 0.0) is None           # 1초 뒤 -> 아직
    assert tr.update(5.0, 1.3, 4.5, 0.0) is not None       # 4초 뒤 -> 풀림


def test_arrival_radius_is_respected():
    """도달반경 밖에서는 전환이 일어나지 않는다."""
    tr = SwitchTracker(arrival_radius=0.35)
    tr.set_plan(plan())
    assert tr.update(0.0, 1.5, 2.0, 0.0) is None           # 0.40 m -> 밖
    assert abs(tr.closest - 0.40) < 1e-6
    assert tr.update(1.0, 1.5, 1.9, 0.0) is not None       # 0.30 m -> 안


def test_validate_flags_limits():
    """1 회 비행거리와 천장 여유를 넘기면 경고가 난다."""
    tr = SwitchTracker(max_flight_distance=2.0, min_ceiling_clearance=1.0)
    tr.set_plan(plan())                                    # 거리 2.91, 고도 0.80
    levels = [lv for lv, _ in tr.validate()]
    assert "warn" in levels
    text = tr.validate()[0][1]
    assert "비행거리 초과" in text and "천장 여유 미달" in text

    tr2 = SwitchTracker()                                  # 기본 한계 5.0 / 0.5
    tr2.set_plan(plan())
    assert tr2.validate()[0][0] == "info"                  # 둘 다 통과


def test_validate_catches_unpaired():
    """이륙만 있고 착륙이 없으면 error."""
    tr = SwitchTracker()
    tr.set_plan([SwitchPoint(1.5, 1.6, GROUND_TO_AIR, 0.8, 6.6, 0)])
    lv, text = tr.validate()[0]
    assert lv == "error" and "짝이 없다" in text


def test_battery_unknown_passes_in_sim():
    """INA226 이 없으면(기본값) 통과시킨다 — 시뮬을 막지 않기 위해."""
    tr = SwitchTracker()
    tr.set_plan(plan())
    tr.set_battery(None, present=False)
    ev = tr.update(0.0, 1.5, 1.6, 0.0)
    assert ev is not None and ev.blocked is None


def test_battery_unknown_blocks_on_hardware():
    """require_battery=True 면 모르는 상태로는 안 띄운다."""
    tr = SwitchTracker(require_battery=True)
    tr.set_plan(plan())
    tr.set_battery(float("nan"), present=True)             # NaN 도 '모름'
    ev = tr.update(0.0, 1.5, 1.6, 0.0)
    assert ev is not None and ev.blocked is not None
    assert tr.state == GROUND                              # 전이하지 않았다


def test_battery_emergency_threshold():
    """비상 임계 아래면 이륙 금지."""
    tr = SwitchTracker(battery_emergency_threshold=15.0, battery_capacity_wh=100.0)
    tr.set_plan(plan())
    tr.set_battery(0.10, present=True)                     # 10%
    ev = tr.update(0.0, 1.5, 1.6, 0.0)
    assert ev.blocked and "비상 임계" in ev.blocked
    assert tr.state == GROUND

    # 같은 이유로는 한 번만 알린다 (로그 폭주 방지)
    assert tr.update(0.1, 1.5, 1.6, 0.0) is None


def test_battery_safety_margin():
    """잔량이 1 사이클 소모량 x 여유에 못 미치면 금지."""
    # 1 사이클 = 6.6 + 4.6 = 11.2 Wh, 여유 1.2 -> 13.44 Wh 필요
    tr = SwitchTracker(battery_capacity_wh=100.0, battery_safety_margin=1.2,
                       battery_emergency_threshold=0.0)
    tr.set_plan(plan())

    tr.set_battery(0.13, present=True)                     # 13 Wh < 13.44 -> 금지
    ev = tr.update(0.0, 1.5, 1.6, 0.0)
    assert ev.blocked and "잔량" in ev.blocked
    assert tr.state == GROUND

    tr.set_battery(0.14, present=True)                     # 14 Wh > 13.44 -> 허용
    ev = tr.update(1.0, 1.5, 1.6, 0.0)
    assert ev is not None and ev.blocked is None
    assert tr.state == "TAKING_OFF"


def test_battery_does_not_block_landing():
    """비행 중이면 배터리가 바닥나도 착륙은 막지 않는다."""
    tr = SwitchTracker(battery_emergency_threshold=15.0)
    tr.set_plan(plan())
    tr.set_battery(1.0, present=True)
    tr.update(0.0, 1.5, 1.6, 0.0); tr.complete(0.0)        # 이륙
    assert tr.state == FLYING

    tr.set_battery(0.01, present=True)                     # 1% 로 급락
    ev = tr.update(1.0, 1.3, 4.5, 0.0)
    assert ev is not None and ev.blocked is None           # 착륙은 통과
    assert tr.complete(1.0) == GROUND


def test_plan_rejected_while_flying():
    """비행 중에 새 계획이 오면 받아들이지 않는다 (재계획 중 꼬임 방지)."""
    tr = SwitchTracker()
    tr.set_plan(plan())
    tr.update(0.0, 1.5, 1.6, 0.0); tr.complete(0.0)
    assert tr.state == FLYING
    assert tr.set_plan(plan(up_xy=(9.0, 9.0))) is False
    assert tr.points[0].x == 1.5                           # 옛 계획 유지


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    fail = 0
    for fn in fns:
        try:
            fn()
            print(f"  ✅ {fn.__name__}")
        except AssertionError as e:
            fail += 1
            print(f"  ❌ {fn.__name__}  — {e or 'assert 실패'}")
        except Exception as e:
            fail += 1
            print(f"  ❌ {fn.__name__}  — {type(e).__name__}: {e}")
    print(f"\n{len(fns) - fail}/{len(fns)} 통과")
    sys.exit(1 if fail else 0)


def test_moving_arrival_stops_before_takeoff():
    """달리면서 이륙점에 닿으면 먼저 STOPPING, 멈춘 뒤에 TAKING_OFF (2026-11-29).

    예전에는 반경에 들어오는 순간 0.4 m/s 로 달리면서 변신을 시작했다.
    """
    tr = SwitchTracker(velocity_threshold=0.05, stop_timeout=3.0, stop_radius=0.10)
    tr.set_plan(plan())
    assert tr.update(0.0, 1.5, 1.3, 0.40) is None          # 0.30 m — 반경 안이지만 더 간다
    ev = tr.update(0.2, 1.5, 1.55, 0.40)                   # 0.05 m — 이제 선다
    assert ev is not None and ev.stopping and not ev.stopped
    assert tr.state == STOPPING
    assert tr.update(0.3, 1.5, 1.57, 0.20) is None         # 아직 감속 중
    ev = tr.update(0.4, 1.5, 1.58, 0.01)                   # 섰다
    assert ev is not None and ev.state_from == STOPPING and ev.state_to == TAKING_OFF
    assert ev.stopped and not ev.stop_timed_out
    assert abs(ev.stop_time - 0.2) < 1e-9
    assert (ev.x, ev.y) == (1.5, 1.58)                     # 비행은 실제로 선 자리에서
    assert ev.error_m < 0.05
    assert tr.state == TAKING_OFF


def test_passing_beside_takeoff_point_stops_at_closest():
    """옆으로 비켜 지나가도 가장 가까운 지점을 지나자마자 선다."""
    tr = SwitchTracker(arrival_radius=0.35, stop_radius=0.10, pass_margin=0.02)
    tr.set_plan(plan())                                    # 이륙점 (1.5, 1.6)
    assert tr.update(0.0, 1.7, 1.4, 0.40) is None          # 0.28 m
    assert tr.update(0.1, 1.7, 1.6, 0.40) is None          # 0.20 m — 가장 가까움
    assert tr.update(0.2, 1.7, 1.65, 0.40) is None         # 0.206 m — 아직 여유 안
    ev = tr.update(0.3, 1.7, 1.7, 0.40)                    # 0.224 m — 지났다
    assert ev is not None and ev.stopping


def test_stopped_arrival_takes_off_at_once():
    """이미 서 있으면 STOPPING 을 거치지 않는다 (예전 동작 그대로)."""
    tr = SwitchTracker()
    tr.set_plan(plan())
    ev = tr.update(0.0, 1.5, 1.6, 0.0)
    assert ev is not None and not ev.stopping and ev.state_to == TAKING_OFF


def test_stop_timeout_takes_off_anyway():
    """stop_timeout 안에 안 서면 경고와 함께 이륙한다 (컨트롤러 감싸기가 없는 설정)."""
    tr = SwitchTracker(stop_timeout=3.0)
    tr.set_plan(plan())
    assert tr.update(0.0, 1.5, 1.55, 0.40).stopping
    assert tr.update(2.9, 1.5, 1.9, 0.40) is None
    ev = tr.update(3.1, 1.5, 2.0, 0.40)
    assert ev is not None and ev.stop_timed_out and not ev.stopped
    assert tr.state == TAKING_OFF


def test_stopping_continues_outside_radius():
    """서는 동안 조금 미끄러져 반경 밖으로 나가도 이륙을 놓치지 않는다."""
    tr = SwitchTracker(arrival_radius=0.35)
    tr.set_plan(plan())
    assert tr.update(0.0, 1.5, 1.55, 0.40).stopping        # 0.05 m 에서 정지 시작
    ev = tr.update(0.8, 1.5, 2.0, 0.0)                     # 0.40 m 지나서 섰다
    assert ev is not None and ev.state_to == TAKING_OFF


def test_plan_rejected_while_stopping():
    """정지 중에도 새 계획은 받지 않는다."""
    tr = SwitchTracker()
    tr.set_plan(plan())
    tr.update(0.0, 1.5, 1.55, 0.40)
    assert tr.state == STOPPING
    assert tr.set_plan(plan(up_xy=(9.0, 9.0))) is False
