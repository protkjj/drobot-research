#!/usr/bin/env python3
"""config/planner_variants.yaml 을 셸 스크립트가 쓰기 좋게 읽어 준다.

    planner_variant.py names            아는 방식 이름 (smac2d 포함), 공백으로 구분
    planner_variant.py mm-args <방식>   mode_manager 에 넘길 '-p 키:=값 ...' (없으면 빈 줄)

왜 따로 있나
    방식 표는 src/drobot_bringup/config/planner_variants.yaml 한 곳이다. sync.sh 는 그 표의
    mode_manager 값(드론 only 의 1 회 비행 거리 한계)을 알아야 하는데, sync.sh 를 돌리는 쪽
    (맥)에는 PyYAML 이 없을 수 있다. 그래서 컨테이너 안에서 이 스크립트로 읽는다.
    모르는 방식이면 0 이 아닌 값으로 끝난다 — 조용히 빈 값을 주면 제한이 안 풀린 채 돈다.
"""
from __future__ import annotations

from pathlib import Path
import sys

import yaml

VARIANTS = Path(__file__).resolve().parents[1] / 'src/drobot_bringup/config/planner_variants.yaml'
# 방식 표 밖의 플래너 — Nav2 SMAC 2D. 덮어쓸 값이 없다.
OTHER_PLANNERS = ('smac2d',)


def methods() -> dict:
    with open(VARIANTS) as f:
        m = (yaml.safe_load(f) or {}).get('methods')
    if not isinstance(m, dict) or 'proposed' not in m:
        raise SystemExit(f'{VARIANTS} 에 methods.proposed 가 없다')
    return m


def fmt(value) -> str:
    """ROS 인자 값. bool 은 소문자, 실수는 소수점을 남긴다 (정수로 읽히면 타입이 어긋난다)."""
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        return repr(value)
    return str(value)


def main(argv: list[str]) -> int:
    if len(argv) == 1 and argv[0] == 'names':
        print(' '.join(list(OTHER_PLANNERS) + list(methods())))
        return 0
    if len(argv) == 2 and argv[0] == 'mm-args':
        name = argv[1]
        if name in OTHER_PLANNERS:
            print('')
            return 0
        m = methods()
        if name not in m:
            print(f"모르는 방식 '{name}' — 아는 것: {', '.join(list(OTHER_PLANNERS) + list(m))}",
                  file=sys.stderr)
            return 2
        over = m[name].get('mode_manager') or {}
        print(' '.join(f'-p {k}:={fmt(v)}' for k, v in over.items()))
        return 0
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
