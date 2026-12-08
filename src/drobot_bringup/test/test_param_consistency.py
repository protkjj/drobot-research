# Copyright 2026 leo11dk
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
같은 값을 여러 파일에 복사해 둔 곳이 서로 어긋나지 않았는지 검사한다.

왜 필요한가
    런타임(Gazebo)은 nav2_params 의 인라인 값만 읽는다 — launch 는 패키지
    config 를 하나도 읽지 않는다. 오프라인 벤치마크는 패키지 config
    (energy_params*.yaml) 를 읽는다. 이 연구는 두 결과를 비교하므로 두 쪽이
    같은 숫자를 읽어야 하는데, 지금은 손으로 맞춰 둔 것뿐이다.

    실제로 이미 두 번 어긋났다 (2026-11-20 발견).
      - fly_over_max: elevation_params.yaml 2.0, nav2_params 1.2
      - 지역 fly_over: default 파일 200, derived 파일 254 — 에너지 세트를
        바꾸면 지역 지도까지 같이 바뀌어 default↔derived 비교가 오염됐다

    원천을 하나로 합치기 전까지(documents/REQUIREMENTS_TRACE.md D-5) 어긋나면
    여기서 실패하게 한다.

의도된 차이
    ALLOWED_ELEVATION_OVERRIDES 에 이유와 함께 적는다. 거기 없는 차이는 실수로 본다.
"""

from pathlib import Path
import re

import pytest
import yaml


def _repo_root() -> Path:
    # symlink-install 이면 이 파일은 소스 트리를 가리키고, 아니면 build/ 아래에
    # 복사본이 있다. 어느 쪽이든 위로 올라가며 src/drobot_bringup 이 있는 곳을 찾는다.
    for start in (Path(__file__).resolve(), Path(__file__).absolute()):
        for p in start.parents:
            if (p / 'src' / 'drobot_bringup').is_dir():
                return p
    raise RuntimeError('저장소 루트를 찾지 못했다')


ROOT = _repo_root()
NAV = ROOT / 'src/drobot_bringup/config/navigation'
NAV2_FILES = {
    'default': NAV / 'nav2_params_hybrid.yaml',
    'derived': NAV / 'nav2_params_hybrid_derived.yaml',
    'estimated_v0': NAV / 'nav2_params_hybrid_estimated_v0.yaml',
    'estimated_v1': NAV / 'nav2_params_hybrid_estimated_v1.yaml',
}
ENERGY_FILES = {
    'default': ROOT / 'src/drobot_hybrid_planner/config/energy_params.yaml',
    'derived': ROOT / 'src/drobot_hybrid_planner/config/energy_params_derived.yaml',
    'estimated_v0': ROOT / 'src/drobot_hybrid_planner/config/energy_params_estimated_v0.yaml',
    'estimated_v1': ROOT / 'src/drobot_hybrid_planner/config/energy_params_estimated_v1.yaml',
}
ELEVATION_FILE = ROOT / 'src/drobot_costmap_2_5d/config/elevation_params.yaml'
PHYSICAL_FILE = ROOT / 'src/drobot_description/config/robot_physical.yaml'
MODE_SWITCH_FILE = ROOT / 'src/drobot_mode_manager/config/mode_switch_params.yaml'
BENCH_ASSUMPTIONS = ROOT / 'benchmark/config/benchmark_assumptions.yaml'
PLANNER_VARIANTS = ROOT / 'src/drobot_bringup/config/planner_variants.yaml'
PLANNER_FILE = ROOT / 'src/drobot_hybrid_planner/config/hybrid_astar_params.yaml'
PLANNER_SOURCE = ROOT / 'src/drobot_hybrid_planner/src/hybrid_astar_planner.cpp'
ELEVATION_SOURCE = ROOT / 'src/drobot_costmap_2_5d/src/elevation_layer.cpp'
PLANNER_README = ROOT / 'src/drobot_hybrid_planner/README.md'
ELEVATION_README = ROOT / 'src/drobot_costmap_2_5d/README.md'

COSTMAPS = ('local_costmap', 'global_costmap')

# (costmap, 키): (nav2_params 에 있어야 하는 값, 이유)
ALLOWED_ELEVATION_OVERRIDES = {
    ('local_costmap', 'traversability.max_step_height'): (
        0.06, '국소 지도만 1 cm 센서 여유 — 정확히 5 cm 턱이 넘을 수 없는 턱(254)으로 찍혀 DWB 가 멈췄다 (2026-12-02)'),
    ('local_costmap', 'scan_topic'): (
        '/scan_costmap', 'navigation.launch 의 scan_range_bias 가 거리를 +1 cm 민 스캔 — 칸 경계 면이 '
        '바닥 칸에 찍혀 벽이 한 칸 두꺼워지던 것 (2026-12-01). 패키지 기본값은 노드 없이 쓸 때의 /scan'),
    ('global_costmap', 'scan_topic'): (
        '/scan_costmap', 'local_costmap 의 scan_topic 과 같은 이유'),
    ('local_costmap', 'cost_values.fly_over'): (
        254, '지역 지도는 지상 컨트롤러만 읽는다. 200 이면 DWB 가 밟는다 (D-2)'),
    ('local_costmap', 'cost_values.rover_traversable'): (
        1, '지역 지도는 DWB 만 읽는다. 100 이면 BaseObstacle 벌점 50 이 전진 이득(약 1.5)보다 커서 10° 경사로 · '
        '거친 바닥 앞에서 35~47 s 섰다 (2026-12-07). 전역 지도 · 플래너는 100 그대로'),
    ('global_costmap', 'clear_on_reset'): (
        False, '복구 동작이 지형 기억과 prior map 을 지우지 않게 (310de31)'),
    ('global_costmap', 'publish_elevation_grid'): (
        True, 'RViz 확인용'),
}

# 키: (nav2_params 에 있어야 하는 값, 이유) — 패키지의 플래너 예제(hybrid_astar_params.yaml)와 달라도 되는 것
ALLOWED_PLANNER_OVERRIDES = {
    'failure_dump_dir': (
        'dumps/planfail', "실험은 '해 없음' 순간의 지도를 남긴다. 예제는 끔(빈 값) — 가져다 쓰는 쪽의 "
        '실행 위치에 폴더를 만들지 않게'),
}

# 결론을 좌우하는 값 — 이 키들이 비교 대상에서 빠지면 검사가 무의미해진다
ENERGY_KEYS_REQUIRED = (
    'cost_weights.w_energy', 'cost_weights.w_switch', 'cost_weights.w_time',
    'ground_mode.energy_per_meter', 'ground_mode.speed',
    'air_mode.energy_per_meter', 'air_mode.speed',
    'mode_switch.takeoff_energy', 'mode_switch.landing_energy',
    'mode_switch.takeoff_time', 'mode_switch.landing_time',
    'mode_switch.energy_per_altitude_meter',
)


def _load(path: Path) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def _leaves(d, prefix=''):
    """중첩 dict 를 'a.b.c': 값 으로 편다."""
    out = {}
    if isinstance(d, dict):
        for k, v in d.items():
            out.update(_leaves(v, f'{prefix}.{k}' if prefix else str(k)))
    else:
        out[prefix] = d
    return out


def _elevation_block(nav2: dict, costmap: str) -> dict:
    return nav2[costmap][costmap]['ros__parameters']['elevation_layer']


def _diff(expected: dict, actual: dict, keys) -> list:
    return [f'{k}: {expected[k]!r} != {actual[k]!r}'
            for k in sorted(keys) if expected[k] != actual[k]]


@pytest.mark.parametrize('name', sorted(set(NAV2_FILES) - {'default'}))
def test_nav2_files_differ_only_in_energy(name):
    """에너지 블록 말고는 모든 세트 파일이 default 와 같아야 한다."""
    a = _load(NAV2_FILES['default'])
    b = _load(NAV2_FILES[name])
    for d in (a, b):
        d['planner_server']['ros__parameters'].pop('energy_model')
    la, lb = _leaves(a), _leaves(b)
    only = sorted(set(la) ^ set(lb))
    assert not only, f'한쪽 파일에만 있는 키: {only}'
    bad = _diff(la, lb, la.keys())
    assert not bad, (f'에너지 블록 밖에서 default 와 {name} 파일이 다르다 — 세트를 바꾸면 '
                     '이것도 같이 바뀐다:\n' + '\n'.join(bad))


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
def test_energy_block_matches_package_config(name):
    """nav2_params 의 energy_model 과 벤치마크가 읽는 energy_params 가 같아야 한다."""
    pkg = _leaves(_load(ENERGY_FILES[name])['energy_model']['ros__parameters'])
    nav2 = _leaves(_load(NAV2_FILES[name])['planner_server']['ros__parameters']
                   ['energy_model'])
    missing = [k for k in ENERGY_KEYS_REQUIRED if k not in pkg or k not in nav2]
    assert not missing, f'비교해야 할 키가 한쪽에 없다: {missing}'
    bad = _diff(pkg, nav2, set(pkg) & set(nav2))
    assert not bad, (f'{ENERGY_FILES[name].name} 와 {NAV2_FILES[name].name} 가 다르다 '
                     '— 오프라인과 Gazebo 가 다른 숫자로 계획한다:\n' + '\n'.join(bad))


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
@pytest.mark.parametrize('costmap', COSTMAPS)
def test_elevation_block_matches_package_config(name, costmap):
    """elevation_layer 값은 elevation_params.yaml 과 같아야 한다 (의도된 차이 제외)."""
    pkg = _leaves(_load(ELEVATION_FILE)['elevation_layer']['ros__parameters'])
    nav2 = _leaves(_elevation_block(_load(NAV2_FILES[name]), costmap))
    common = set(pkg) & set(nav2)
    assert len(common) >= 20, f'비교 대상 키가 {len(common)} 개뿐이다 — 구조가 바뀌었나'

    overrides = {k: v for (cm, k), v in ALLOWED_ELEVATION_OVERRIDES.items() if cm == costmap}
    for key, (want, why) in overrides.items():
        assert nav2.get(key) == want, (
            f'{costmap}.{key} 는 {want!r} 여야 한다 ({why}). 지금 {nav2.get(key)!r}')
    bad = _diff(pkg, nav2, common - set(overrides))
    assert not bad, (f'{NAV2_FILES[name].name} 의 {costmap} elevation_layer 가 '
                     'elevation_params.yaml 과 다르다. 의도된 차이면 '
                     'ALLOWED_ELEVATION_OVERRIDES 에 이유와 함께 넣을 것:\n' + '\n'.join(bad))


def test_release_license_is_the_repository_license():
    """내보내는 저장소(drobot_nav2)의 LICENSE 는 이 저장소의 것과 같은 파일이어야 한다 (release/drobot_nav2/ 가 그 루트가 된다)."""
    assert (ROOT / 'release/drobot_nav2/LICENSE').read_bytes() == (ROOT / 'LICENSE').read_bytes()


def test_release_readme_links_point_at_exported_paths():
    """내보내는 저장소의 첫 화면(release/drobot_nav2/README.md)이 가리키는 파일이 내보낸 뒤의 자리에 있다."""
    text = (ROOT / 'release/drobot_nav2/README.md').read_text()
    for target in re.findall(r'\]\(([^)#]+)(?:#[^)]*)?\)', text):
        if target.startswith('http'):
            continue
        # 내보내면 src/<패키지> 가 루트의 <패키지> 가 되고 release/drobot_nav2/<파일> 이 루트의 <파일> 이 된다
        here = ROOT / 'src' / target if target.split('/')[0].startswith('drobot_') else ROOT / 'release/drobot_nav2' / target
        assert here.exists(), f'release/drobot_nav2/README.md 의 링크 {target} 가 가리키는 것이 없다'


def _elevation_keys_in_code() -> set:
    """ElevationLayer 가 읽는 파라미터 이름 — onInitialize() 의 getParam(node, p + "이름", ...)."""
    return set(re.findall(r'getParam\(\s*node,\s*p \+ "([a-z_.]+)"', ELEVATION_SOURCE.read_text()))


def _readme_table(path: Path, tag: str) -> list:
    """README 의 <!-- tag --> 와 <!-- /tag --> 사이 표의 줄들 (머리 두 줄은 뺀다). 줄마다 칸의 목록."""
    m = re.search(rf'<!-- {tag} -->\n(.*?)<!-- /{tag} -->', path.read_text(), re.S)
    assert m, f'{path.name} 에 <!-- {tag} --> 블록이 없다'
    rows = [[c.strip() for c in line.split('|')[1:-1]]
            for line in m.group(1).splitlines() if line.startswith('|')]
    return rows[2:]


def _readme_names(path: Path, tag: str) -> set:
    """그 표의 첫 칸에 `이름` 으로 적힌 파라미터들 (한 칸에 여럿 적을 수 있다)."""
    names = set()
    for row in _readme_table(path, tag):
        names.update(re.findall(r'`([a-z_.]+)`', row[0]))
    return names


@pytest.mark.parametrize('which', ['planner', 'elevation'])
def test_readme_parameter_table_lists_exactly_the_keys_the_code_reads(which):
    """
    패키지 README(영문)의 파라미터 표에 코드가 읽는 키가 다 있고, 표에 적힌 키는 코드가 읽는 것이다.

    예제 yaml 의 주석이 한국어라 README 의 표가 영문 설명을 맡는다. 값은 yaml 에만 적는다 (다른 검사들이 맞춘다).
    """
    readme, tag, in_code = {
        'planner': (PLANNER_README, 'params:planner', _planner_keys_in_code),
        'elevation': (ELEVATION_README, 'params:elevation', _elevation_keys_in_code),
    }[which]
    names, code = _readme_names(readme, tag), in_code()
    assert not (names - code), f'{readme.parent.name}/README.md 의 표에 코드가 읽지 않는 키가 있다: {sorted(names - code)}'
    assert not (code - names), f'{readme.parent.name}/README.md 의 표에 없는 키: {sorted(code - names)}'


def test_readme_energy_values_match_the_set():
    """플래너 README 에 적은 estimated_v1 의 값이 그 세트 파일과 같다 (가중치 · 계수를 바꾸면 README 도 고치게)."""
    pkg = _leaves(_load(ENERGY_FILES['estimated_v1'])['energy_model']['ros__parameters'])
    rows = _readme_table(PLANNER_README, 'energy:estimated_v1')
    assert len(rows) >= 10, f'표의 줄이 {len(rows)} 개뿐이다 — 형식이 바뀌었나'
    for key_cell, value_cell, *_ in rows:
        key = key_cell.strip('`')
        assert key in pkg, f'README 의 {key} 가 {ENERGY_FILES["estimated_v1"].name} 에 없다'
        assert float(value_cell) == pytest.approx(pkg[key]), (
            f'README 의 {key} = {value_cell}, {ENERGY_FILES["estimated_v1"].name} 은 {pkg[key]} — '
            "README 의 '에너지 모델' 절(표와 그 아래 문장)을 고칠 것")


def test_elevation_example_lists_exactly_the_keys_the_layer_reads():
    """
    패키지의 레이어 예제(elevation_params.yaml)에 적힌 키는 ElevationLayer 가 읽는 것이고, 읽는 키는 예제에 다 있다.

    2026-12-01 에 보니 레이어가 읽는 키 여덟(prior_map · rover_pose.* 등)이 예제에 없었다.
    """
    in_code = _elevation_keys_in_code()
    assert len(in_code) >= 30, f'코드에서 찾은 키가 {len(in_code)} 개뿐이다 — 읽는 방식이 바뀌었나'
    in_file = set(_leaves(_load(ELEVATION_FILE)['elevation_layer']['ros__parameters']))
    unread = sorted(in_file - in_code)
    assert not unread, f'레이어가 읽지 않는 키가 예제에 있다: {unread}'
    absent = sorted(in_code - in_file)
    assert not absent, f'레이어가 읽는데 예제에 없는 키: {absent}'
    for costmap in COSTMAPS:
        for name, path in NAV2_FILES.items():
            used = set(_leaves(_elevation_block(_load(path), costmap))) - {'plugin'}
            assert not (used - in_code), (f'{path.name} 의 {costmap} elevation_layer 에 레이어가 읽지 않는 키가 있다 '
                                          f'— 적어 둔 값이 쓰이지 않는다: {sorted(used - in_code)}')


def _planner_block(nav2: dict) -> dict:
    return nav2['planner_server']['ros__parameters']['GridBased']


def _planner_keys_in_code() -> set:
    """플래너가 읽는 파라미터 이름 — configure() 의 getD · getS · getB · getI(node, p + "이름", ...)."""
    return set(re.findall(r'get[DSBI]\(\s*node,\s*p \+ "([a-z_]+)"', PLANNER_SOURCE.read_text()))


def test_planner_example_lists_exactly_the_keys_the_planner_reads():
    """
    패키지의 플래너 예제(hybrid_astar_params.yaml)에 적힌 키는 플래너가 읽는 것이고, 플래너가 읽는 키는 예제에 다 있다.

    2026-12-01 에 보니 예제에 코드가 읽지 않는 키가 다섯(heuristic_type 등) 있었고, 코드가 읽는 키 열아홉이
    빠져 있었다. 예제는 플러그인을 가져다 쓰는 쪽이 보는 문서라 어긋나면 안 된다.
    """
    in_code = _planner_keys_in_code()
    assert len(in_code) >= 30, f'코드에서 찾은 키가 {len(in_code)} 개뿐이다 — 읽는 방식이 바뀌었나'
    in_file = set(_planner_block(_load(PLANNER_FILE))) - {'plugin'}
    unread = sorted(in_file - in_code)
    assert not unread, f'플래너가 읽지 않는 키가 예제에 있다 (이름이 바뀌었거나 없어진 파라미터): {unread}'
    absent = sorted(in_code - in_file)
    assert not absent, f'플래너가 읽는데 예제에 없는 키: {absent}'


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
def test_planner_block_matches_package_config(name):
    """nav2_params 의 GridBased 블록은 패키지의 플래너 예제와 같아야 한다 (의도된 차이 제외)."""
    pkg = _leaves(_planner_block(_load(PLANNER_FILE)))
    nav2 = _leaves(_planner_block(_load(NAV2_FILES[name])))
    assert len(nav2) >= 25, f'비교 대상 키가 {len(nav2)} 개뿐이다 — 구조가 바뀌었나'

    unread = sorted(set(nav2) - _planner_keys_in_code() - {'plugin'})
    assert not unread, (f'{NAV2_FILES[name].name} 의 GridBased 에 플래너가 읽지 않는 키가 있다 '
                        f'— 적어 둔 값이 쓰이지 않는다: {unread}')
    absent = sorted(set(nav2) - set(pkg))
    assert not absent, f'{NAV2_FILES[name].name} 의 GridBased 에 있는데 예제에 없는 키: {absent}'

    for key, (want, why) in ALLOWED_PLANNER_OVERRIDES.items():
        assert nav2.get(key) == want, (
            f'GridBased.{key} 는 {want!r} 여야 한다 ({why}). 지금 {nav2.get(key)!r}')
    bad = _diff(pkg, nav2, set(nav2) - set(ALLOWED_PLANNER_OVERRIDES))
    assert not bad, (f'{NAV2_FILES[name].name} 의 GridBased 가 hybrid_astar_params.yaml 과 다르다. '
                     '의도된 차이면 ALLOWED_PLANNER_OVERRIDES 에 이유와 함께 넣을 것:\n' + '\n'.join(bad))


def test_ssot_constants():
    """robot_physical.yaml 의 공유 상수를 복사해 쓴 곳이 전부 같은 값이어야 한다."""
    phys = _load(PHYSICAL_FILE)['robot_physical']
    mm = _load(MODE_SWITCH_FILE)['mode_manager']['ros__parameters']
    elev_pkg = _load(ELEVATION_FILE)['elevation_layer']['ros__parameters']

    found = []   # (어디, 값, 기대값)
    found.append(('mode_switch_params max_flight_distance', mm['max_flight_distance'],
                  phys['max_flight_distance']))
    found.append(('mode_switch_params min_ceiling_clearance', mm['min_ceiling_clearance'],
                  phys['min_ceiling_clearance']))
    bench = _load(BENCH_ASSUMPTIONS)['assumptions']
    found.append(('benchmark robot.height', bench['robot']['height'], phys['robot_height']))
    found.append(('benchmark robot.ceiling_margin', bench['robot']['ceiling_margin'],
                  phys['min_ceiling_clearance']))
    found.append(('benchmark min_flight_clearance', bench['min_flight_clearance'],
                  phys['min_flight_clearance']))
    blocks = [('elevation_params.yaml', elev_pkg)]
    for name, path in NAV2_FILES.items():
        nav2 = _load(path)
        grid = nav2['planner_server']['ros__parameters']['GridBased']
        em = nav2['planner_server']['ros__parameters']['energy_model']
        found.append((f'{name} planner robot.height', em['robot']['height'], phys['robot_height']))
        found.append((f'{name} planner robot.ceiling_margin', em['robot']['ceiling_margin'],
                      phys['min_ceiling_clearance']))
        found.append((f'{name} planner min_flight_clearance', em['min_flight_clearance'],
                      phys['min_flight_clearance']))
        found.append((f'{name} planner flight_clearance', grid['flight_clearance'],
                      phys['flight_clearance']))
        found.append((f'{name} planner max_flight_segment', grid['max_flight_segment'],
                      phys['max_flight_distance']))
        found.append((f'{name} planner ceiling_height', grid['ceiling_height'],
                      phys['ceiling_height']))
        for cm in COSTMAPS:
            blocks.append((f'{name} {cm}', _elevation_block(nav2, cm)))
    for where, b in blocks:
        found.append((f'{where} robot_height', b['robot_height'], phys['robot_height']))
        found.append((f'{where} min_flight_clearance', b['min_flight_clearance'],
                      phys['min_flight_clearance']))
        found.append((f'{where} min_ceiling_clearance', b['min_ceiling_clearance'],
                      phys['min_ceiling_clearance']))
        found.append((f'{where} ceiling_height', b['ceiling_height'], phys['ceiling_height']))
        # fly_over_max 는 천장 제약에서 유도한 값이다 — 플래너·벤치마크와 같은 모델:
        #   천장 - 천장 여유 - 로봇 높이 - 최소 비행 여유
        derived = (phys['ceiling_height'] - phys['min_ceiling_clearance']
                   - phys['robot_height'] - phys['min_flight_clearance'])
        found.append((f'{where} fly_over_max', b['height_thresholds']['fly_over_max'],
                      pytest.approx(derived)))

    bad = [f'{w}: {v!r} (기대 {e!r})' for w, v, e in found if v != e]
    assert not bad, 'robot_physical.yaml 과 다른 복사본:\n' + '\n'.join(bad)


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
def test_height_layer_matches_planner(name):
    """
    플래너가 읽는 높이 레이어의 이름·단위·원천이 costmap 설정과 같아야 한다.

    단위가 다르면 높이를 그만큼 틀리게 읽어 비행 고도가 어긋난다. 이름이 다르면
    플래너가 레이어를 못 찾고 등급 대표값(0.60 m)으로 떨어진다 — 경고 한 줄만 남는다.
    """
    nav2 = _load(NAV2_FILES[name])
    gc = nav2['global_costmap']['global_costmap']['ros__parameters']
    grid = nav2['planner_server']['ros__parameters']['GridBased']
    layer = grid['height_layer']
    assert layer in gc['plugins'], f'플래너의 height_layer {layer!r} 가 global costmap 에 없다'
    h = gc[layer]
    assert h['plugin'] == 'drobot_costmap_2_5d::ElevationHeightLayer'
    assert h['height_unit'] == grid['height_unit']
    assert h['source_layer'] == grid['terrain_layer']
    assert gc['plugins'].index(h['source_layer']) < gc['plugins'].index(layer)


# ---------------------------------------------------------------------------
# 비교 대상 (config/planner_variants.yaml) — 2026-11-29
# ---------------------------------------------------------------------------
# 플래너가 아는 값. hybrid_astar_planner.cpp 의 configure 와 맞춰 둔다.
KNOWN_MODALS = {'rover_detour', 'rover_climb', 'hybrid', 'drone_only'}
KNOWN_OBJECTIVES = {'energy', 'distance'}


def _methods() -> dict:
    return _load(PLANNER_VARIANTS)['methods']


def test_planner_variants_has_the_logged_methods():
    """실험 기록(record_run --planner)에 쓰는 이름이 방식 목록에 있어야 한다."""
    methods = _methods()
    for name in ('proposed', 'rover_only', 'drone_only', 'shortest_hybrid'):
        assert name in methods, f'planner_variants.yaml 에 {name} 가 없다'
    assert not (methods['proposed'].get('planner') or {}), 'proposed 는 아무것도 덮어쓰지 않는다'


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
def test_planner_variants_override_keys_that_exist(name):
    """
    비교 대상이 덮어쓰는 키는 nav2 파일의 GridBased 에 실제로 있어야 한다.

    없는 키를 덮어쓰려 하면 launch 는 조용히 지나가고 플래너는 기본값(제안 방식)으로 돈다 —
    로버 only 로 기록된 실행이 사실은 제안 방식인 채로 남는다.
    """
    grid = _load(NAV2_FILES[name])['planner_server']['ros__parameters']['GridBased']
    assert grid['modal'] == 'hybrid', 'nav2 파일의 기본은 제안 방식이어야 한다'
    assert grid['objective'] == 'energy', 'nav2 파일의 기본은 제안 방식이어야 한다'
    for method, spec in _methods().items():
        for key, value in (spec.get('planner') or {}).items():
            assert key in grid, f'{method}: GridBased.{key} 가 {NAV2_FILES[name].name} 에 없다'
            if key == 'modal':
                assert value in KNOWN_MODALS, f'{method}: 모르는 modal {value!r}'
            if key == 'objective':
                assert value in KNOWN_OBJECTIVES, f'{method}: 모르는 objective {value!r}'


def test_planner_names_agree_across_files():
    """
    방식 이름을 따로 적어 둔 세 곳이 방식 표와 같아야 한다.

      sync.sh 의 KNOWN_PLANNERS            — 돌리는 쪽에 PyYAML 이 없을 수 있어 목록을 따로 둔다
      trial_summary.PLANNERS               — 실험 기록의 planner 열에 들어갈 수 있는 이름
      tools/planner_variant.py             — 방식 표 밖의 플래너(smac2d)

    한 곳에만 이름을 더하면, sync.sh 는 받는데 launch 가 거부하거나 기록이 거부된다.
    """
    import re
    want = set(_methods()) | {'smac2d'}

    sync = (ROOT / 'sync.sh').read_text()
    m = re.search(r'^KNOWN_PLANNERS="([^"]*)"', sync, re.M)
    assert m, 'sync.sh 에 KNOWN_PLANNERS 가 없다'
    assert set(m.group(1).split()) == want, f'sync.sh KNOWN_PLANNERS 와 방식 표가 다르다: {m.group(1)}'

    summary = (ROOT / 'src/drobot_experiments/drobot_experiments/trial_summary.py').read_text()
    m = re.search(r'^PLANNERS = \[(.*?)\]', summary, re.M | re.S)
    assert m, 'trial_summary.py 에 PLANNERS 가 없다'
    names = set(re.findall(r'"([a-z0-9_]+)"', m.group(1)))
    assert names == want, f'trial_summary.PLANNERS 와 방식 표가 다르다: {sorted(names)}'

    helper = (ROOT / 'tools/planner_variant.py').read_text()
    m = re.search(r'^OTHER_PLANNERS = \(([^)]*)\)', helper, re.M)
    assert m and set(re.findall(r"'([a-z0-9_]+)'", m.group(1))) == {'smac2d'}


def test_planner_variants_mode_manager_keys_exist():
    """mode_manager 에 덮어쓰는 키도 mode_switch_params.yaml 에 있는 이름이어야 한다."""
    mm = _load(MODE_SWITCH_FILE)['mode_manager']['ros__parameters']
    for method, spec in _methods().items():
        for key in (spec.get('mode_manager') or {}):
            assert key in mm, f'{method}: mode_manager 에 {key} 파라미터가 없다'


def test_drone_only_lifts_the_flight_segment_limit_on_both_sides():
    """
    드론 only 는 한 번에 난다 — 플래너와 mode_manager 양쪽의 구간 제약을 같이 풀어야 한다.

    한쪽만 풀면 플래너는 18 m 비행을 계획하고 mode_manager 는 5 m 한계로 거부한다.
    """
    spec = _methods()['drone_only']
    assert spec['planner']['modal'] == 'drone_only'
    assert float(spec['planner']['max_flight_segment']) <= 0.0      # 0 이하 = 제한 없음
    assert float(spec['mode_manager']['max_flight_distance']) >= 100.0


# ---------------------------------------------------------------------------
# 전역 지도의 센서 끄기 (launch 인자 global_sensors:=false) — 2026-11-30
# ---------------------------------------------------------------------------
# launch 가 global_costmap 에서 false 로 덮어쓰는 키 (navigation.launch.py 의 sensor_rewrites)
GLOBAL_SENSOR_KEYS = (
    'obstacle_layer.enabled',
    'elevation_layer.use_pointcloud',
    'elevation_layer.use_laserscan',
)
LAUNCH_FILE = ROOT / 'src/drobot_bringup/launch/navigation.launch.py'


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
def test_global_sensors_rewrite_keys_exist(name):
    """
    global_sensors:=false 가 끄는 키는 nav2 파일의 global_costmap 에 실제로 있어야 한다.

    RewrittenYaml 은 없는 키를 조용히 지나간다. 키 이름이 바뀌면 센서를 끈 줄 알고 켠 채로
    실험하게 된다. 기본값이 true 인지도 본다 — 기본 동작(센서를 넣는다)이 바뀌면 안 된다.
    """
    gc = _leaves(_load(NAV2_FILES[name])['global_costmap']['global_costmap']['ros__parameters'])
    for key in GLOBAL_SENSOR_KEYS:
        assert gc.get(key) is True, (
            f'{NAV2_FILES[name].name}: global_costmap 의 {key} 가 없거나 true 가 아니다')


def test_global_sensors_keys_match_launch():
    """덮어쓰는 키가 launch 와 위 목록에서 같아야 한다 (한쪽만 고치는 것을 막는다)."""
    import re
    src = LAUNCH_FILE.read_text()
    start = src.index('sensor_rewrites = {', src.index("if global_sensors == 'false':"))
    block = src[start:src.index('}', start)]
    assert "g = 'global_costmap.global_costmap.ros__parameters.'" in src
    assert set(re.findall(r"g \+ '([a-z_.]+)': 'false'", block)) == set(GLOBAL_SENSOR_KEYS)


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
def test_global_sensors_clearance_stays_below_switch_clearance(name):
    """
    global_sensors:=false 는 min_ground_clearance 를 몇 칸 늘린다 (launch 의 EXTRA_CLEARANCE_CELLS).

    늘린 값이 이륙·착륙 여유를 넘으면 이착륙점이 밀려 비행 계획이 달라진다. 기본값을 바꾸거나
    칸 수를 늘릴 때 여기서 걸리게 한다. 키가 없으면 launch 가 조용히 지나가므로 있는지도 본다.
    """
    import re
    launch_src = LAUNCH_FILE.read_text()
    m = re.search(r'^EXTRA_CLEARANCE_CELLS = (\d+)$', launch_src, re.M)
    assert m, 'navigation.launch.py 에 EXTRA_CLEARANCE_CELLS 가 없다'
    assert 'planner_server.ros__parameters.GridBased.min_ground_clearance' in launch_src
    nav2 = _load(NAV2_FILES[name])
    cell = float(nav2['global_costmap']['global_costmap']['ros__parameters']['resolution'])
    grid = nav2['planner_server']['ros__parameters']['GridBased']
    raised = float(grid['min_ground_clearance']) + int(m.group(1)) * cell
    for key in ('min_takeoff_clearance', 'min_landing_clearance'):
        assert raised <= float(grid[key]) + 1e-9, (
            f'{NAV2_FILES[name].name}: 늘린 지상 여유 {raised:.2f} m 가 {key} 를 넘는다')


# ---------------------------------------------------------------------------
# 전역 지도 크기 · 계획 제한 시간 (큰 맵) — 2026-12-01
# ---------------------------------------------------------------------------
MAPS_DIR = ROOT / 'src/drobot_description/maps'


def _launch_global_size_for():
    """navigation.launch.py 의 _global_size_for 와 그 여유 상수 — launch 파일은 ROS 가 있어야 import 되므로 그 부분만 꺼낸다."""
    import ast
    import math
    tree = ast.parse(LAUNCH_FILE.read_text())
    ns = {'math': math}
    for node in tree.body:
        is_margin = isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', '') == 'PRIOR_MAP_MARGIN_M'
        is_func = isinstance(node, ast.FunctionDef) and node.name == '_global_size_for'
        if is_margin or is_func:
            exec(compile(ast.Module(body=[node], type_ignores=[]), str(LAUNCH_FILE), 'exec'), ns)
    assert '_global_size_for' in ns and 'PRIOR_MAP_MARGIN_M' in ns, 'launch 에 _global_size_for 가 없다'
    return ns['_global_size_for'], ns['PRIOR_MAP_MARGIN_M']


def _map_extent(path: Path):
    with open(path) as f:
        head = next(ln for ln in f if ln.strip() and not ln.startswith('#')).split()
    nx, ny, res, ox, oy = int(head[0]), int(head[1]), float(head[2]), float(head[3]), float(head[4])
    return ox + nx * res, oy + ny * res


@pytest.mark.parametrize('name', sorted(NAV2_FILES))
def test_global_size_and_planner_timeout_keys_exist(name):
    """
    launch 가 큰 맵에서 덮어쓰는 키(전역 지도의 width · height, 플래너의 timeout)는 nav2 파일에 있어야 한다.

    RewrittenYaml 은 없는 키를 조용히 지나간다 — 키가 없으면 전역 지도를 키운 줄 알고 30 x 20 m 로 돌게 된다.
    전역 지도가 고정 크기(rolling_window: false)이고 원점이 (-2, -2) 라는 것도 본다 (맵 좌표가 그 가정으로 잡혀 있다).
    """
    nav2 = _load(NAV2_FILES[name])
    gc = nav2['global_costmap']['global_costmap']['ros__parameters']
    assert gc['rolling_window'] is False
    assert (gc['width'], gc['height'], gc['origin_x'], gc['origin_y']) == (30, 20, -2.0, -2.0)
    assert float(nav2['planner_server']['ros__parameters']['GridBased']['timeout']) > 0.0
    # 컨트롤러가 보는 경로 길이: 파일의 값은 DWB 기본값(2.0) 그대로여야 한다 — 인자를 안 주면 기존 실험과 같은 동작이다
    follow = nav2['controller_server']['ros__parameters']['FollowPath']
    assert follow['forward_prune_distance'] == 2.0 and follow['prune_distance'] == 2.0
    src = LAUNCH_FILE.read_text()
    for key in ("g + 'width'", "g + 'height'", "'planner_server.ros__parameters.GridBased.timeout'",
                "'controller_server.ros__parameters.FollowPath.forward_prune_distance'",
                "'controller_server.ros__parameters.FollowPath.prune_distance'"):
        assert key in src, f'launch 가 {key} 를 덮어쓰지 않는다'


def test_global_map_grows_only_for_maps_that_do_not_fit():
    """
    우리가 만든 맵에서는 전역 지도가 그대로(30 x 20 m)이고, 공개 맵(scn_wc_*)에서는 그것을 여유 있게 덮는다.

    기존 실험의 설정이 바뀌지 않는다는 것과, 큰 맵의 벽이 전역 지도 밖으로 나가지 않는다는 것을 같이 본다.
    """
    size_for, margin = _launch_global_size_for()
    maps = sorted(MAPS_DIR.glob('*.heightmap'))
    assert any(m.stem.startswith('scn_wc_') for m in maps) and any(m.stem == 'scn_loop' for m in maps)
    grown = {}
    for m in maps:
        w, h = size_for(str(m), 30, 20, -2.0, -2.0)
        x_max, y_max = _map_extent(m)
        assert -2.0 + w >= x_max + margin - 1e-9 and -2.0 + h >= y_max + margin - 1e-9, m.stem
        if (w, h) != (30, 20):
            grown[m.stem] = (w, h)
    # 우회 사다리 76 · 86 · 101 · 111 (2026-12-02) 은 블록 높이를 키운 긴 사다리라 30 x 20 m 를 넘는다 — 국면 지도의
    # 63 m 너머를 재는 새 맵이고 기존 실험에는 쓰이지 않는다. 66 m 까지의 사다리는 그대로여야 한다.
    long_ladders = {'scn_ladder_76', 'scn_ladder_86', 'scn_ladder_101', 'scn_ladder_111'}
    assert all(k.startswith('scn_wc_') or k in long_ladders for k in grown), \
        f'공개 맵 · 긴 사다리가 아닌데 전역 지도가 바뀐다: {sorted(grown)}'
    assert 'scn_ladder_66' not in grown and 'scn_loop' not in grown
    # 공개 맵 가운데 그대로 들어가는 것은 SC4 (26.2 x 13.8 m) 와 그 변형뿐이다
    assert 'scn_wc_sc4' not in grown and 'scn_wc_sc4_blocked' not in grown
    assert grown['scn_wc_sc8'] == (34, 25) and grown['scn_wc_rp2'] == (60, 41)
    assert grown['scn_wc_maze_perfect'] == (30, 24)                     # 가로는 들어가고 세로만 넘는다


def test_planner_only_tool_uses_the_same_global_size_rule():
    """tools/planner_methods.sh 가 launch 와 같은 여유로 전역 지도를 키운다 (한쪽만 고치는 것을 막는다)."""
    _, margin = _launch_global_size_for()
    src = (ROOT / 'tools/planner_methods.sh').read_text()
    assert '_global_size_for' in src
    for axis in ('x', 'y'):
        assert f"float(g['origin_{axis}']) + {margin!r} - 1e-9" in src, f'planner_methods.sh 의 {axis} 여유가 launch 와 다르다'
