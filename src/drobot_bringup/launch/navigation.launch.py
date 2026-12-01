#!/usr/bin/env python3
"""
Drobot Research Navigation Launch File
Gazebo + SLAM + Nav2 한번에 실행

실행 방법:
  ros2 launch drobot_bringup navigation.launch.py
  ros2 launch drobot_bringup navigation.launch.py world:=warehouse
  ros2 launch drobot_bringup navigation.launch.py world:=f1_circuit
"""
import math
import os
import re
import tempfile
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from ros_gz_bridge.actions import RosGzBridge
from nav2_common.launch import RewrittenYaml


def with_render_engine(world_file, engine):
    """월드 SDF 의 Sensors render_engine 을 engine 으로 바꾼 사본 경로를 돌려준다.

    월드 파일(12개)은 그대로 두고, 바꿀 게 있을 때만 임시 사본을 만든다.
    월드는 상대 경로 참조가 없어 사본 위치가 달라도 깨지지 않는다.
    """
    with open(world_file) as f:
        sdf = f.read()
    new = re.sub(r'<render_engine>[^<]*</render_engine>',
                 f'<render_engine>{engine}</render_engine>', sdf)
    if new == sdf:
        return world_file
    name = os.path.splitext(os.path.basename(world_file))[0]
    fd, path = tempfile.mkstemp(prefix=f'drobot_{name}_{engine}_', suffix='.sdf')
    with os.fdopen(fd, 'w') as f:
        f.write(new)
    return path


# global_sensors:=false 일 때 플래너의 min_ground_clearance 에 더하는 칸 수 (launch_setup 의 주석 참고)
EXTRA_CLEARANCE_CELLS = 2
# 전역 지도가 정답 높이맵 둘레에 남겨야 하는 여유 (m) — _global_size_for 참고
PRIOR_MAP_MARGIN_M = 1.0


def _global_size_for(prior_map, width, height, origin_x, origin_y):
    """전역 지도(고정 크기)가 정답 높이맵을 덮게 하는 (가로, 세로) m. 이미 덮으면 받은 값 그대로.

    nav2 파일의 전역 지도는 x [-2, 28], y [-2, 18] (30 x 20 m) 로 고정이다. 우리가 만든 맵은 모두 그 안에 넣었지만
    공개 맵(World Collection)은 더 크다 — 덮지 못하면 벗어난 부분의 장애물이 전역 지도에 없어 계획이 벽을 지난다.
    원점은 그대로 두고, 높이맵의 오른쪽 · 위쪽 끝에서 PRIOR_MAP_MARGIN_M 만큼 여유가 남게 가로 · 세로만 키운다
    (줄이지는 않는다). 여유 1 m 는 지금 가장 큰 맵 scn_loop (27 x 17 m) 이 30 x 20 m 에 딱 들어가는 값이라
    기존 맵에서는 아무것도 바뀌지 않는다. tools/planner_methods.sh 가 같은 규칙을 쓴다.
    """
    with open(prior_map) as f:
        head = next(ln for ln in f if ln.strip() and not ln.startswith('#')).split()
    nx, ny, res, ox, oy = int(head[0]), int(head[1]), float(head[2]), float(head[3]), float(head[4])
    need_w = math.ceil(ox + nx * res - origin_x + PRIOR_MAP_MARGIN_M - 1e-9)
    need_h = math.ceil(oy + ny * res - origin_y + PRIOR_MAP_MARGIN_M - 1e-9)
    return max(int(width), need_w), max(int(height), need_h)


def _planner_methods(bringup_pkg):
    """config/planner_variants.yaml 의 methods — {이름: {'planner': {...}, 'mode_manager': {...}}}.

    비교 대상(rover_only · drone_only · shortest_hybrid)은 제안 방식과 같은 플래너에
    여기 적힌 값만 덮어쓴 것이다. 파일을 못 읽으면 조용히 proposed 만으로 돌지 않고 멈춘다 —
    비교 대상 실행이 제안 방식으로 기록되는 일을 막는다.
    """
    import yaml
    path = os.path.join(bringup_pkg, 'config', 'planner_variants.yaml')
    with open(path) as f:
        methods = (yaml.safe_load(f) or {}).get('methods')
    if not isinstance(methods, dict) or 'proposed' not in methods:
        raise RuntimeError(f'{path} 에 methods.proposed 가 없다')
    return methods


def _spawn_for(bringup_pkg, world, context):
    """(spawn_x, spawn_y, spawn_yaw 문자열, goal_x, goal_y) — spawn_positions.yaml 과 인자에서."""
    import math
    import yaml
    sx, sy, gx, gy = 2.0, 1.0, 2.0, 10.0     # 이 파일에 없는 월드는 예전 고정값
    path = os.path.join(bringup_pkg, 'config', 'spawn_positions.yaml')
    try:
        with open(path) as f:
            entry = (yaml.safe_load(f) or {}).get('worlds', {}).get(world)
    except OSError:
        entry = None
    if entry is not None:
        sx, sy = float(entry['x']), float(entry['y'])
        gx, gy = float(entry.get('goal_x', sx)), float(entry.get('goal_y', sy))
    else:
        print(f'[WARN] spawn_positions.yaml 에 {world} 가 없다 — (2.0, 1.0) -> (2.0, 10.0) 을 쓴다')
    cfg = context.launch_configurations
    sx = float(cfg.get('spawn_x') or sx)
    sy = float(cfg.get('spawn_y') or sy)
    gx = float(cfg.get('goal_x') or gx)
    gy = float(cfg.get('goal_y') or gy)
    yaw = math.atan2(gy - sy, gx - sx) if (gx, gy) != (sx, sy) else 0.0
    print(f'[INFO] 출발 ({sx:.2f}, {sy:.2f}) 방향 {math.degrees(yaw):.0f}° -> 목표 ({gx:.2f}, {gy:.2f})')
    return f'{sx}', f'{sy}', f'{yaw:.4f}', gx, gy


def launch_setup(context):
    bringup_pkg = get_package_share_directory('drobot_bringup')
    desc_pkg = get_package_share_directory('drobot_description')
    gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = context.launch_configurations.get('world', 'empty')
    # 출발·목표 — config/spawn_positions.yaml 의 월드 항목 (2026-11-29). 예전에는 어떤 월드든
    # (2.0, 1.0) -> (2.0, 10.0) 고정이라 벤치마크 맵에서는 엉뚱한 자리였다 (REQUIREMENTS_TRACE S-9).
    # 로봇은 목표 쪽을 보고 선다. spawn_x·spawn_y·goal_x·goal_y 인자를 주면 그 값이 이긴다.
    spawn_x, spawn_y, spawn_yaw, goal_x, goal_y = _spawn_for(bringup_pkg, world, context)

    # URDF (from drobot_description)
    # 기본은 mesh — 원본 STL 13개가 실파일로 복구됐다 (2026-10-01 확인).
    #
    # 한때 STL 이 Git LFS 포인터만 남아 Gazebo 가 로봇을 못 만들어
    # primitives(단순 도형)를 기본으로 뒀는데, 그 대체본은 치수와 원점이
    # 잘못돼 있었다 — 본체가 바퀴보다 작고(0.128 m vs 바퀴 지름 0.212 m)
    # 팔 충돌체가 링크 원점에서 20 cm 아래에 있었다. 보기만 이상한 게
    # 아니라 물리도 틀렸다. primitives 는 폐기 대상이다.
    gz_gui = context.launch_configurations.get('gz_gui', 'true').lower() == 'true'
    headless_rendering = context.launch_configurations.get(
        'headless_rendering', 'true').lower() == 'true'
    hr_flag = '--headless-rendering ' if (headless_rendering and not gz_gui) else ''
    # Gazebo 자체 로그를 sim.log 로 끌어온다. 시뮬이 멈출 때 어느 시스템에서
    # 막혔는지는 이것 없이는 안 보인다 (기본 출력은 Msg 수준뿐).
    gz_verbose = context.launch_configurations.get('gz_verbose', 'false').lower() == 'true'
    v_flag = '-v 4 ' if gz_verbose else ''
    # Gazebo 가 렌더 컨텍스트를 세울 동안 다른 노드를 띄우지 않는다.
    #
    # 왜: 로봇이 스폰되면 Sensors 시스템이 ogre 렌더 컨텍스트를 만든다.
    # 런치는 노드 13개를 동시에 올리는데, 그 부하 중에 초기화가 끝나지
    # 못하고 멈추는 일이 잦았다 (/clock 부터 모든 토픽이 0).
    # 같은 조건을 수동으로(프로세스 1~2개) 돌리면 매번 성공한다.
    # 2026-10-01 진단.
    try:
        startup_delay = float(context.launch_configurations.get('startup_delay', '8.0'))
    except ValueError:
        startup_delay = 8.0
    use_rviz = context.launch_configurations.get('use_rviz', 'true').lower() == 'true'
    robot_model = context.launch_configurations.get('robot_model', 'mesh')
    urdf_name = ('drobot.urdf.xacro' if robot_model == 'mesh'
                 else 'drobot_primitives.urdf.xacro')
    urdf_file = os.path.join(desc_pkg, 'urdf', urdf_name)
    print(f"[INFO] robot_model={robot_model} -> {urdf_name}")
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    # World file (from drobot_description)
    # Search order:
    # 1) install-space share
    # 2) source-space generated/original (for newly generated worlds not yet installed)
    ws_env = os.environ.get('DROBOT_WORKSPACE_DIR', '')
    ws_candidates = []
    if ws_env:
        ws_candidates.append(ws_env)
    ws_candidates.append(os.getcwd())

    source_generated_candidates = []
    source_original_candidates = []
    for ws in ws_candidates:
        ws_src = os.path.join(ws, 'src', 'drobot_description', 'worlds')
        source_generated_candidates.extend([
            os.path.join(ws_src, 'benchmark', f'{world}.sdf'),
            os.path.join(ws_src, 'generated', f'{world}.sdf'),
            os.path.join(ws_src, 'generated', f'{world}.world'),
        ])
        source_original_candidates.extend([
            os.path.join(ws_src, 'original', f'{world}.sdf'),
            os.path.join(ws_src, 'original', f'{world}.world'),
            os.path.join(ws_src, f'{world}.sdf'),
            os.path.join(ws_src, f'{world}.world'),
        ])

    world_candidates = [
        # 벤치마크 맵을 먼저 찾는다 (benchmark/export_sdf.py 로 생성).
        # 원본 월드들은 Git LFS 자산이 서버에 없어 복구 불가 상태다.
        os.path.join(desc_pkg, 'worlds', 'benchmark', f'{world}.sdf'),
        os.path.join(desc_pkg, 'worlds', f'{world}.sdf'),
        os.path.join(desc_pkg, 'worlds', f'{world}.world'),
        os.path.join(desc_pkg, 'worlds', 'original', f'{world}.sdf'),
        os.path.join(desc_pkg, 'worlds', 'original', f'{world}.world'),
        os.path.join(desc_pkg, 'worlds', 'generated', f'{world}.sdf'),
        os.path.join(desc_pkg, 'worlds', 'generated', f'{world}.world'),
        *source_generated_candidates,
        *source_original_candidates,
    ]

    world_file = next((p for p in world_candidates if os.path.exists(p)), None)
    if world_file is None:
        print(f"[WARNING] World file not found: {world}")
        print("  Searched install/share and source-space worlds directories.")
        fallback_candidates = [
            os.path.join(desc_pkg, 'worlds', 'original', 'empty.sdf'),
            os.path.join(desc_pkg, 'worlds', 'original', 'empty.world'),
            *[p for p in source_original_candidates if os.path.basename(p) in ('empty.sdf', 'empty.world')],
        ]
        world_file = next((p for p in fallback_candidates if os.path.exists(p)), fallback_candidates[0])

    # 센서 렌더 엔진. 월드 파일에는 ogre(v1) 가 박혀 있다 (RTX 5070 Ti 에서
    # ogre2 가 멈춘다고 보고 바꾼 것). 그런데 ogre v1 에서는 gpu_lidar 가 모든 빔에
    # range_min(0.5 m) 을 낸다 — LiDAR 를 1 m 올려도 같고, ogre2 로 바꾸면
    # 0.9~4.4 m 실제 거리가 나온다 (2026-10-02 실측, RTX 4070 SUPER).
    # LiDAR 가 죽으면 SLAM·obstacle_layer·elevation_layer 가 로봇 둘레 0.5 m
    # 에 가짜 벽을 그린다. 그래서 기본을 ogre2 로 둔다.
    #
    # RTX 5070 Ti(gz-sim 8.11) 에서도 ogre2 는 3/3 정상이었다 (2026-10-02,
    # 라이다 0.91~6.99 m). 예전에 'ogre2 가 멈춘다' 고 본 것은 같이 겪은
    # 'docker exec -u' 문제(sync.sh 에서 고침)와 섞인 판단이었다.
    # ogre 는 ogre2 가 정말 안 되는 머신을 위한 대비책으로만 남긴다.
    render_engine = context.launch_configurations.get('render_engine', 'ogre2')
    if os.path.exists(world_file):
        world_file = with_render_engine(world_file, render_engine)
    print(f"[INFO] render_engine={render_engine} -> {world_file}")
    if render_engine == 'ogre':
        print("[WARNING] render_engine=ogre: gpu_lidar 가 모든 빔에 range_min 을 낸다. "
              "/scan 은 발행되지만 값이 쓸모없다 — SLAM·장애물 감지가 동작하지 않는다.")

    # Config files (all from bringup)
    # planner 인자로 baseline과 제안 방법을 바꿔가며 실험할 수 있다.
    #   smac2d   : Nav2 SMAC 2D (지상 전용) — logging_config.yaml 의 Baseline 1
    #   proposed : 에너지 인식 2.5D 하이브리드 A* + ElevationLayer
    #
    # energy 인자는 proposed 일 때만 의미가 있다.
    #   default : 이륙 5.0 + 착륙 3.0 Wh — 전환 고정비가 평지 16 m 상당
    #   derived : 이륙 0.5 + 착륙 0.3 Wh — 평지 1.6 m 상당
    # 이착륙 에너지는 INA226 실측 전이라 확정값이 없는데, 이 값이 비행 선택
    # 여부를 통째로 좌우한다. default 로는 벤치마크 5개 맵 전부에서 모드 전환이
    # 0회였다. 실측 전까지 한쪽을 고르지 않고 둘 다 돌려 비교한다.
    #   estimated_v1 : 문헌·물리식으로 추정한 값 + 튜닝한 가중치 (2026-11-29). 논문의 주 기체
    #                  v1(6.5 kg, 16 인치) — 주행 33 W, 비행 1025 W. 이착륙 1회가 평지 84 m
    #                  상당이라, 길이 막혔거나 우회가 약 52 m 를 넘을 때만 난다.
    #   estimated_v0 : 같은 방식으로 추정한 v0(3.2 kg, 8 인치) 값 — 주행 29 W, 비행 725 W.
    #   default·derived 의 값은 근거 없는 자리값이다.
    #
    # 비교 대상 (2026-11-29) — config/planner_variants.yaml
    #   rover_only · drone_only · shortest_hybrid 는 proposed 와 같은 플래너·같은 nav2
    #   파일을 쓰고, GridBased 의 modal · objective · max_flight_segment 만 덮어쓴다.
    planner = context.launch_configurations.get('planner', 'smac2d')
    energy = context.launch_configurations.get('energy', 'default')
    methods = _planner_methods(bringup_pkg)
    planner_rewrites = {}
    if planner in methods:
        energy_files = {
            'default': 'nav2_params_hybrid.yaml',
            'derived': 'nav2_params_hybrid_derived.yaml',
            'estimated_v0': 'nav2_params_hybrid_estimated_v0.yaml',
            'estimated_v1': 'nav2_params_hybrid_estimated_v1.yaml',
        }
        if energy not in energy_files:
            # 모르는 이름을 default 로 조용히 돌리면 다른 세트로 실험한 줄 알게 된다.
            raise RuntimeError(
                f"energy:={energy} 는 없는 세트다. 쓸 수 있는 값: {', '.join(energy_files)}")
        fname = energy_files[energy]
        nav2_params = os.path.join(bringup_pkg, 'config', 'navigation', fname)
        # 전체 경로 키로 덮어쓴다 — 다른 노드의 같은 이름 키를 건드리지 않게.
        planner_rewrites = {
            f'planner_server.ros__parameters.GridBased.{key}': str(value)
            for key, value in (methods[planner].get('planner') or {}).items()}
        # 비용 가중치만 바꿔 같은 맵에서 선택이 뒤집히는지 본다 (w_energy:= 등, 비우면 세트 값).
        # 2026-11-30 scn_loop · estimated_v1: w_switch 0.20 고정, w_time 0.33 -> 0.35 에서 지상 -> 비행.
        for key in ('w_energy', 'w_time', 'w_switch'):
            val = context.launch_configurations.get(key, '')
            if val:
                float(val)   # 숫자가 아니면 여기서 멈춘다 — 조용히 세트 값으로 돌지 않게
                planner_rewrites[
                    f'planner_server.ros__parameters.energy_model.cost_weights.{key}'] = val
    elif planner == 'smac2d':
        nav2_params = os.path.join(
            bringup_pkg, 'config', 'navigation', 'nav2_params.yaml')
    else:
        raise RuntimeError(
            f"planner:={planner} 는 없는 방식이다. 쓸 수 있는 값: smac2d, {', '.join(methods)}")
    print(f"[INFO] planner={planner} energy={energy} "
          f"-> {os.path.basename(nav2_params)}"
          + (f' + {planner_rewrites}' if planner_rewrites else ''))

    # ========== 정답 높이맵 (prior_map) ==========
    # 센서는 표면만 본다. global_costmap 은 track_unknown_space: false 라
    # 미관측을 자유공간으로 보므로, 플래너는 늘 '안 본 곳을 지나는 지상 경로'를
    # 찾아낸다. 그래서 장애물 내부를 관통하는 경로가 나오고, 비행이 선택될
    # 이유도 생기지 않는다.
    #   실측 (2026-10-05): 높이 관측률 4.8%. 지상 통과가 물리적으로 불가능한
    #   nogap 월드에서도 박스 영역의 100% 가 미관측이라 switch_points 가
    #   항상 빈 배열이었다.
    #
    # 이 연구는 '맵이 주어진 조건에서의 에너지 인식 경로 계획'이지 탐색이
    # 주제가 아니므로, 벤치마크 맵의 정답 높이맵을 ElevationLayer 에 심는다.
    # 맵이 없는 월드에서는 빈 문자열이 되어 센서만으로 동작한다.
    #
    # 기본은 꺼둔다 (use_prior_map:=true 로 켠다).
    use_prior_map = context.launch_configurations.get('use_prior_map', 'false')
    prior_map = ''
    if use_prior_map.lower() in ('true', '1', 'yes'):
        prior_map_candidates = [os.path.join(desc_pkg, 'maps', f'{world}.heightmap')]
        # 설치 전 소스 트리도 본다 (월드 파일을 찾는 방식과 같은 규칙).
        for _ws in ws_candidates:
            prior_map_candidates.append(
                os.path.join(_ws, 'src', 'drobot_description', 'maps',
                             f'{world}.heightmap'))
        prior_map = next((p for p in prior_map_candidates if os.path.exists(p)), '')
        if prior_map:
            print(f"[INFO] prior_map -> {prior_map}")
        else:
            print(f"[INFO] prior_map 파일 없음 ({world}) — 센서만으로 동작")

    # ========== 전역 지도에 센서를 넣을지 (global_sensors) ==========
    # 기본(true)은 전역 지도에 LiDAR(obstacle_layer)와 카메라·LiDAR(elevation_layer)를 넣는다.
    # false 면 전역 지도를 정답 높이맵만으로 만든다 — 계획은 주어진 지도로 하고, 센서는 지역
    # 지도(컨트롤러의 회피)에만 쓴다. 지역 지도 설정은 건드리지 않는다.
    #
    # 왜: 본실험(2026-11-29, 240 회)에서 센서가 전역 지도를 흔들어 계획이 달라진 것이 두 가지였다.
    #   - LiDAR 가 칸 경계에 놓인 장애물 면을 찍으면 점의 절반이 바닥 쪽 칸에 떨어져 LETHAL 이 된다.
    #     정답 높이로는 바닥이라 elevation_layer 가 200 으로 내려 주지 못하고, 플래너는 LETHAL 위로
    #     날지 않는다. scn_loop 에서 첫 계획이 20 회 중 19 회 우회였고 1 회는 끝까지 우회했다.
    #   - 카메라가 잰 바닥 높이가 거리에 비례해 뜬다 (4 m 에서 +3 cm, 9 m 에서 +6 cm). 먼 바닥이
    #     단차로 분류되어 통로가 닫힌다. scn_tall 에서 로버 only 가 1 회 실패했다.
    # 자세한 것은 documents/reports/본실험 결과.md 6 · 7 절.
    # 정답 높이맵이 없으면 전역 지도가 비어 장애물을 관통하는 경로가 나오므로 멈춘다.
    # 덮어쓰는 키가 nav2 파일에 있는지는 test_param_consistency.py 가 본다 (없으면 조용히 지나간다).
    global_sensors = context.launch_configurations.get('global_sensors', 'true')
    sensor_rewrites = {}
    if global_sensors == 'false':
        if planner not in methods:
            raise RuntimeError(
                f"global_sensors:=false 는 하이브리드 플래너 방식에서만 쓴다 (planner:={planner}).")
        if not prior_map:
            raise RuntimeError(
                "global_sensors:=false 는 정답 높이맵이 있어야 한다 — use_prior_map:=true 와 "
                f"maps/{world}.heightmap 이 필요하다. 없으면 전역 지도가 빈다.")
        g = 'global_costmap.global_costmap.ros__parameters.'
        sensor_rewrites = {
            g + 'obstacle_layer.enabled': 'false',
            g + 'elevation_layer.use_pointcloud': 'false',
            g + 'elevation_layer.use_laserscan': 'false',
        }
        # 계획의 벽 여유(min_ground_clearance)를 두 칸 늘린다 (0.30 -> 0.40 m).
        # 지역 지도는 LiDAR 를 그대로 쓰므로 칸 경계에 놓인 벽이 바닥 쪽으로 한 칸 두껍게 보인다.
        # 전역 지도에 센서가 있을 때는 계획도 같은 두께를 봤는데, 센서를 빼면 계획에서만 그 두께가
        # 사라져 경로가 모서리에 더 붙고 컨트롤러가 따라가지 못한다. scn_tall · 최단거리에서
        # 'No valid trajectories' 가 여유 0.30 에서 4 회 중 4 회, 0.35 에서 3 회 중 2 회,
        # 0.40 에서 6 회 중 0 회였다. 0.40 은 센서가 있을 때 로봇이 실제로 지나간 거리(모서리에서
        # 0.30 m)와 같아지는 값이다. 이착륙 여유(0.45 m)보다 커지면 비행 계획이 바뀌므로
        # test_param_consistency.py 가 그 순서를 본다.
        import yaml
        with open(nav2_params) as f:
            src = yaml.safe_load(f)
        cell = float(src['global_costmap']['global_costmap']['ros__parameters']['resolution'])
        clearance_key = 'planner_server.ros__parameters.GridBased.min_ground_clearance'
        old_clearance = float(
            src['planner_server']['ros__parameters']['GridBased']['min_ground_clearance'])
        sensor_rewrites[clearance_key] = str(
            round(old_clearance + EXTRA_CLEARANCE_CELLS * cell, 3))
        print("[INFO] global_sensors=false -> 전역 지도는 정답 높이맵만 "
              "(obstacle_layer 끔, elevation_layer 의 카메라·LiDAR 입력 끔) · "
              f"min_ground_clearance {old_clearance:g} -> {sensor_rewrites[clearance_key]}")

    # ========== 전역 지도 크기 · 계획 제한 시간 (큰 맵) ==========
    # 전역 지도는 nav2 파일에 30 x 20 m 로 고정돼 있다. 정답 높이맵이 그보다 크면 (공개 맵) 그것을 덮게 키운다.
    # 기존 맵은 모두 들어가므로 바뀌지 않는다 (_global_size_for).
    size_rewrites = {}
    if prior_map:
        import yaml
        with open(nav2_params) as f:
            gp = (yaml.safe_load(f).get('global_costmap', {}).get('global_costmap', {}).get('ros__parameters', {}))
        if all(k in gp for k in ('width', 'height', 'origin_x', 'origin_y')) and not gp.get('rolling_window', False):
            gw, gh = _global_size_for(prior_map, gp['width'], gp['height'],
                                      float(gp['origin_x']), float(gp['origin_y']))
            if (gw, gh) != (int(gp['width']), int(gp['height'])):
                g = 'global_costmap.global_costmap.ros__parameters.'
                size_rewrites = {g + 'width': str(gw), g + 'height': str(gh)}
                print(f"[INFO] 전역 지도 {gp['width']} x {gp['height']} -> {gw} x {gh} m "
                      f"(정답 높이맵 {os.path.basename(prior_map)} 을 덮게)")
    # planner_timeout:=<초> — 하이브리드 플래너가 계획 한 번에 쓸 수 있는 시간. 비우면 nav2 파일의 값(2 s).
    # 큰 공개 맵(SC8 · RP2)은 첫 계획이 2 s 를 넘어 그 값으로는 길을 내지 못한다.
    planner_timeout = context.launch_configurations.get('planner_timeout', '')
    if planner_timeout:
        if planner not in methods:
            raise RuntimeError(f"planner_timeout 은 하이브리드 플래너 방식에서만 쓴다 (planner:={planner}).")
        if float(planner_timeout) <= 0.0:
            raise RuntimeError(f"planner_timeout:={planner_timeout} — 0 보다 커야 한다.")
        size_rewrites['planner_server.ros__parameters.GridBased.timeout'] = str(float(planner_timeout))
        print(f"[INFO] planner_timeout -> {float(planner_timeout):g} s")
    # controller_lookahead:=<m> — 컨트롤러(DWB)가 한 번에 보는 경로의 길이. 비우면 nav2 파일의 값(2.0 m, DWB 기본값).
    # DWB 는 로봇에서 이 거리 안의 경로 끝을 지역 목표로 삼고, 그 점까지의 격자 거리(GoalDist)가 줄어드는 쪽으로 간다.
    # 경로가 얇은 벽 끝을 U 자로 돌면 2 m 앞의 경로 끝이 벽 건너편(옆 · 뒤)에 놓여, 경로를 따라 나아갈수록 그 거리가 늘어난다 —
    # 서 있는 것이 가장 낮은 점수가 되어 제자리에 선다 (2026-12-01, scn_wc_maze_perfect: 68 s 에 서서 705 s 시간 초과).
    # 줄이면 지역 목표가 늘 경로의 바로 앞쪽에 있다. 공개 맵은 1.2 m 로 돌린다 — 궤적이 내다보는 거리
    # (sim_time 1.5 s x 0.4 m/s = 0.6 m) 에 PathAlign 의 앞점 0.5 m 를 더한 1.1 m 보다 길어야 속도가 줄지 않는다.
    # 같은 맵에서 1.0 m 는 99.1 s (전진 명령 평균 0.34 m/s), 1.2 m 는 88.8 s (0.38 m/s) 였다.
    controller_lookahead = context.launch_configurations.get('controller_lookahead', '')
    if controller_lookahead:
        if planner not in methods:
            raise RuntimeError(f"controller_lookahead 는 하이브리드 플래너 방식에서만 쓴다 (planner:={planner}).")
        if float(controller_lookahead) <= 0.0:
            raise RuntimeError(f"controller_lookahead:={controller_lookahead} — 0 보다 커야 한다.")
        size_rewrites['controller_server.ros__parameters.FollowPath.forward_prune_distance'] = str(
            float(controller_lookahead))
        # 지나온 쪽으로 남기는 길이(prune_distance)도 같은 값으로 줄인다. DWB 는 받은 경로에서 로봇과 prune_distance 안에 있는
        # 첫 점부터, 로봇에서 forward_prune_distance 보다 멀어지는 첫 점 앞까지를 쓴다. 앞쪽만 줄이면 (2.0 / 1.2), 계획이 오래 걸려
        # 경로의 시작이 로봇보다 1.2 m 넘게 뒤에 있을 때 첫 점이 곧 끝 점이 되어 쓸 점이 없다 — 'Resulting plan has 0 poses in it'.
        # scn_wc_sc8 (계획 한 번에 약 3 s, 그동안 1.2 m 를 간다) 에서 그 오류가 되풀이되어 195 s 에 중단됐다.
        size_rewrites['controller_server.ros__parameters.FollowPath.prune_distance'] = str(
            float(controller_lookahead))
        print(f"[INFO] controller_lookahead -> {float(controller_lookahead):g} m (forward_prune_distance · prune_distance)")

    # RewrittenYaml 은 '이미 있는 키'만 치환한다. params 파일의 두 elevation_layer
    # 블록에 prior_map: "" 가 들어 있어야 여기서 채워진다.
    nav2_params = RewrittenYaml(
        source_file=nav2_params,
        root_key='',
        param_rewrites={'prior_map': prior_map, **planner_rewrites, **sensor_rewrites, **size_rewrites},
        convert_types=True,
    )
    bt_xml = os.path.join(bringup_pkg, 'config', 'navigation', 'navigate_with_replanning.xml')
    slam_params = os.path.join(bringup_pkg, 'config', 'common', 'slam_params.yaml')
    ekf_params = os.path.join(bringup_pkg, 'config', 'common', 'ekf.yaml')
    bridge_config = os.path.join(bringup_pkg, 'config', 'common', 'ros_gz_bridge.yaml')
    rviz_config = os.path.join(bringup_pkg, 'config', 'navigation', 'display.rviz')

    # ========== GZ Resource Path (for package:// mesh resolution) ==========
    # Gazebo needs the parent of 'drobot_description' on GZ_SIM_RESOURCE_PATH
    # so that package://drobot_description/meshes/... resolves correctly
    gz_resource_path = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        ':'.join([
            os.path.join(desc_pkg, '..'),
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ])
    )

    # ========== Simulation Nodes ==========

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time
        }]
    )

    # Extract world name from SDF for unpause service
    import xml.etree.ElementTree as ET
    try:
        _tree = ET.parse(world_file)
        _world_el = _tree.find('.//world')
        gz_world_name = _world_el.get('name', 'default') if _world_el is not None else 'default'
    except Exception:
        gz_world_name = 'default'

    # Start Gazebo PAUSED (no -r) so arms can be initialized before physics runs
    gazebo = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        os.path.join(gz_sim_pkg, 'launch', 'gz_sim.launch.py')
    ]),
    launch_arguments={
        # '-r' 은 센서 시스템을 로드하고 바로 시작하게 한다.
        # '-s' 는 서버만 띄운다 (GUI 없음).
        #   GUI + RViz 가 X 서버와 GPU 를 점유하면 원격 데스크톱 입력이
        #   먹통이 되고 SSH 까지 끊긴 적이 있어, 기본을 headless 로 둔다.
        #
        # '--headless-rendering' 은 ogre2 를 EGL 로 열게 한다.
        #   주의: 이 플래그만으로는 Gazebo 멈춤이 해결되지 않았다.
        #   실제 원인은 렌더 엔진 선택이었고, 월드의 Sensors 플러그인에서
        #   ogre2 -> ogre(v1) 로 바꿔야 돈다 (월드 파일 주석 참고).
        #   이 플래그는 그것과 별개로 headless 에서 두는 편이 맞아 유지한다.
        'gz_args': (f'-r {v_flag}{world_file}' if gz_gui
                    else f'-r -s {hr_flag}{v_flag}{world_file}'),
        'on_exit_shutdown': 'true'
    }.items()
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'drobot',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', '0.05',
            '-Y', spawn_yaw,
        ],
        output='screen'
    )

    ros_gz_bridge = RosGzBridge(
        bridge_name='ros_gz_bridge',
        config_file=bridge_config,
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    # Gazebo OdometryPublisher가 odom을 world 절대좌표로 발행 → slam_toolbox map = world.
    # 따라서 마커도 world 절대좌표 그대로 사용.
    start_goal_markers = Node(
        package='drobot_bringup',
        executable='start_goal_markers',
        name='start_goal_markers',
        output='screen',
        parameters=[{
            'frame_id': 'map',
            'start_x': float(spawn_x),
            'start_y': float(spawn_y),
            'goal_x': goal_x,
            'goal_y': goal_y,
            'use_sim_time': use_sim_time,
        }],
    )

    # ========== Localization Nodes ==========

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': True}],
    )

    # ========== costmap 용 LiDAR (scan_range_bias) ==========
    # 하이브리드 nav2 파일의 obstacle_layer · elevation_layer 는 /scan_costmap 을 읽는다.
    # 시뮬 LiDAR 는 거리를 0.01 m 로 반올림해, 칸 경계에 놓인 면의 점 절반이 바닥 쪽 칸에 찍혔다
    # (벽이 한 칸 두꺼워짐 — drobot_costmap_2_5d/scan_range_bias.hpp). 거리를 +1 cm 밀어 낸다.
    # 원본 /scan 은 SLAM 과 smac2d 기준선이 그대로 쓴다.
    scan_bias = Node(
        package='drobot_costmap_2_5d',
        executable='scan_range_bias',
        name='scan_range_bias',
        output='screen',
        parameters=[{'use_sim_time': True, 'bias': 0.01,
                     'in_topic': '/scan', 'out_topic': '/scan_costmap'}],
    )

    # ========== SLAM ==========
    # slam:=false — map->odom 을 항등으로 고정한다 (시뮬 전용). 2026-11-26
    #   시뮬의 /odom 은 OdometryPublisher 가 낸 Gazebo 실제 위치라 map = world 다.
    #   SLAM 은 고칠 것이 없고, 비행(set_pose 순간이동) 뒤 다시 맞추다가 틀어질 위험만
    #   있다 — narrow 에서 비슷한 두 방을 헷갈려 map->odom 이 (-5.8, 8.8, -81°) 가 됐다.
    #   이 모드는 '완벽한 위치 추정' 가정이다. 실물에는 쓸 수 없다.
    #   mode_manager 는 -p pause_slam_during_flight:=false 로 띄운다.
    use_slam = context.launch_configurations.get('slam', 'true').lower() == 'true'
    print('[INFO] slam=' + ('true' if use_slam else 'false — map->odom 항등 고정 (시뮬 전용)'))

    map_odom_identity = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_odom_identity',
        output='screen',
        arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}],
    )

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params, {'use_sim_time': True}],
    )

    slam_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_slam',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 0.0,
            'node_names': ['slam_toolbox']
        }],
    )

    # ========== Navigation Nodes ==========

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[nav2_params],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[nav2_params],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params, {
            'default_nav_to_pose_bt_xml': bt_xml,
        }],
    )

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[nav2_params],
    )

    nav_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 0.0,
            'node_names': [
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
                'velocity_smoother',
            ]
        }],
    )

    # After 5s: unpause Gazebo (Gazebo는 -r로 이미 실행 중이라 사실상 no-op이지만 안전망)
    unpause = TimerAction(
        period=startup_delay + 5.0,
        actions=[
            ExecuteProcess(
                cmd=['gz', 'service', '-s', f'/world/{gz_world_name}/control',
                     '--reqtype', 'gz.msgs.WorldControl',
                     '--reptype', 'gz.msgs.Boolean',
                     '--timeout', '2000',
                     '--req', 'pause: false'],
                output='screen',
            ),
        ],
    )

    # 물리/EKF 안정화 후 SLAM + Nav2를 일괄 기동.
    # 초기 사선 인식 / drift로 인한 길찾기 실패 방지 (5초간 EKF가 정지 odom + IMU bias 수렴).
    delayed_navigation = TimerAction(
        period=startup_delay + 5.0,
        actions=[
            *([slam_node, slam_lifecycle] if use_slam else [map_odom_identity]),
            controller_server,
            planner_server,
            behavior_server,
            bt_navigator,
            velocity_smoother,
            nav_lifecycle,
        ],
    )

    return [
        # Environment
        gz_resource_path,
        # Simulation
        robot_state_publisher,
        gazebo,
        # Gazebo 가 자리잡은 뒤에 로봇과 브리지를 올린다 (위 주석 참고)
        # Gazebo 가 렌더 컨텍스트를 세울 동안은 아무것도 더 올리지 않는다.
        # EKF 도 여기 넣는다 — 브리지의 /odom 이 있어야 의미가 있고,
        # 그 전에 띄우면 Gazebo 초기화 때 CPU 만 뺏는다.
        TimerAction(period=startup_delay,
                    actions=[spawn_robot, ros_gz_bridge, ekf_node, scan_bias,
                             start_goal_markers]),
        unpause,
        rviz2,
        # SLAM + Navigation (Gazebo 안정화 + 5초)
        delayed_navigation,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'world',
            default_value='empty',
            description='World name (empty, warehouse, f1_circuit, office_maze, param_test)'
        ),
        DeclareLaunchArgument(
            'gz_gui',
            default_value='true',
            description='Gazebo GUI 표시 (false면 서버만 — 원격 작업 시 권장)'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='RViz 실행 (false면 미실행 — 원격 작업 시 권장)'
        ),
        DeclareLaunchArgument(
            'robot_model',
            default_value='mesh',
            choices=['primitives', 'mesh'],
            description=(
                '로봇 모델: mesh(원본 STL, 기본) | primitives(폐기 대상 — 치수·원점이 '
                '틀려 물리까지 어긋난다. urdf 파일 상단 주석 참고)'
            )
        ),
        DeclareLaunchArgument(
            'planner',
            default_value='smac2d',
            description=(
                'Global planner: smac2d(Nav2 SMAC 2D, 지상 전용) | '
                'proposed(하이브리드 A* + 2.5D elevation) | '
                '비교 대상 rover_only · drone_only · shortest_hybrid '
                '(proposed 와 같은 플래너에 제한만 건다 — config/planner_variants.yaml). '
                '모르는 이름이면 멈춘다.'
            )
        ),
        DeclareLaunchArgument(
            'energy',
            default_value='default',
            description="에너지 파라미터 세트: default | derived | estimated_v0 | estimated_v1 "
                        "(smac2d 를 뺀 모든 방식에서 쓰인다)",
        ),
        DeclareLaunchArgument(
            'startup_delay',
            default_value='8.0',
            description=(
                'Gazebo 가 뜨고 나서 로봇 스폰·브리지·Nav2 를 올리기까지 기다리는 초. '
                '동시에 올리면 Sensors 의 렌더 컨텍스트 초기화가 부하에 밀려 '
                '시뮬 루프가 멈추는 일이 있었다. 0 으로 두면 예전 동작.'
            ),
        ),
        DeclareLaunchArgument(
            'gz_verbose',
            default_value='false',
            description=(
                'Gazebo 를 -v 4 로 띄워 디버그 로그를 sim.log 에 남긴다. '
                '시뮬이 멈출 때 원인을 보려면 필요하다. 평소엔 로그가 길어져 꺼둔다.'
            ),
        ),
        DeclareLaunchArgument('w_energy', default_value='', description='비용 가중치 w_energy (비우면 세트 값)'),
        DeclareLaunchArgument('w_time', default_value='', description='비용 가중치 w_time (비우면 세트 값)'),
        DeclareLaunchArgument('w_switch', default_value='', description='비용 가중치 w_switch (비우면 세트 값)'),
        DeclareLaunchArgument('spawn_x', default_value='', description='출발 x (비우면 spawn_positions.yaml)'),
        DeclareLaunchArgument('spawn_y', default_value='', description='출발 y (비우면 spawn_positions.yaml)'),
        DeclareLaunchArgument('goal_x', default_value='', description='목표 표시 x (비우면 spawn_positions.yaml)'),
        DeclareLaunchArgument('goal_y', default_value='', description='목표 표시 y (비우면 spawn_positions.yaml)'),
        DeclareLaunchArgument(
            'slam',
            default_value='true',
            choices=['true', 'false'],
            description=(
                'false: slam_toolbox 를 띄우지 않고 map->odom 을 항등으로 고정한다. '
                '시뮬 전용 — /odom 이 Gazebo 실제 위치라 map = world 이기 때문이다. '
                '비행(순간이동) 뒤 SLAM 이 틀어지는 것을 피한다. '
                'mode_manager 는 pause_slam_during_flight:=false 로 띄울 것.'
            ),
        ),
        DeclareLaunchArgument(
            'use_prior_map',
            default_value='false',
            description=(
                '벤치마크 맵의 정답 높이맵을 ElevationLayer 에 미리 심는다. '
                '미관측 영역이 자유공간으로 취급되어 플래너가 장애물 내부를 '
                '관통하는 문제를 막는다. 해당 .heightmap 이 없으면 무시된다.'
            ),
        ),
        DeclareLaunchArgument(
            'global_sensors',
            default_value='true',
            choices=['true', 'false'],
            description=(
                'false: 전역 지도(계획용)를 정답 높이맵만으로 만든다 — obstacle_layer 와 '
                'elevation_layer 의 센서 입력을 끈다. 센서는 지역 지도에만 쓴다. '
                '계획의 벽 여유(min_ground_clearance)는 두 칸 늘린다. '
                'use_prior_map:=true 와 그 월드의 .heightmap 이 있어야 한다.'
            ),
        ),
        DeclareLaunchArgument(
            'planner_timeout',
            default_value='',
            description=(
                '하이브리드 플래너가 계획 한 번에 쓸 수 있는 시간 (s). 비우면 nav2 파일의 값(2 s). '
                '큰 공개 맵(scn_wc_sc8 · scn_wc_rp2)은 첫 계획이 2 s 를 넘는다.'
            ),
        ),
        DeclareLaunchArgument(
            'controller_lookahead',
            default_value='',
            description=(
                '컨트롤러(DWB)가 한 번에 보는 경로의 길이 (m). 비우면 nav2 파일의 값(2.0 m). '
                '벽 끝을 U 자로 도는 공개 맵에서는 1.2 를 준다 — 2.0 이면 그 자리에 서고, 1.1 보다 짧으면 느려진다.'
            ),
        ),
        DeclareLaunchArgument(
            'headless_rendering',
            default_value='true',
            description=(
                'headless(gz_gui:=false)일 때 Gazebo 에 headless 렌더링 플래그를 준다. '
                '렌더 엔진을 EGL 로 열게 한다. 참고: Gazebo 멈춤의 실제 원인은 '
                '이 플래그가 아니라 ogre2 였고, 월드에서 ogre(v1) 로 바꿔 해결했다. '
                'false 로 두면 예전 동작.'
            ),
        ),
        DeclareLaunchArgument(
            'render_engine',
            default_value='ogre2',
            choices=['ogre2', 'ogre'],
            description=(
                'Gazebo 센서 렌더 엔진 (월드 파일 값을 덮어쓴다). ogre2 가 기본 — '
                'ogre(v1) 에서는 gpu_lidar 가 모든 빔에 range_min 을 내 LiDAR 가 '
                '사실상 죽었다 (RTX 4070 SUPER). RTX 5070 Ti 에서도 ogre2 정상 (3/3). '
                'ogre 는 ogre2 가 안 되는 머신의 대비책.'
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
