# Copyright 2026 leo11dk
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
실제 Nav2 에 이 플러그인들을 끼워 띄우는 스모크 테스트.

왜 있나
    test_nav2_params_file 은 연구 저장소의 drobot_bringup 이 옆에 있어야 돌고, 플러그인 저장소
    (drobot_nav2)에서는 건너뛴다. 그러면 공개 저장소의 CI 는 '플러그인이 실제 planner_server ·
    controller_server 에 실려 계획하고 비행 중에 멈추는가' 를 한 번도 보지 않는다 (2026-12-03 확인).
    이 테스트는 이 패키지들과 ROS 2 · Nav2 만으로 돈다.

무엇을 띄우나
    설정은 README 의 'Configuration' 세 곳을 그대로 따른다 — 이 패키지의 config/hybrid_astar_params.yaml
    (GridBased), config/energy_params_estimated_v1.yaml (energy_model), drobot_costmap_2_5d 의
    config/elevation_params.yaml (센서는 끄고 prior_map 만). 지도는 8 x 4 m 에 x 5.0~5.3 m 의
    0.5 m 바리케이드가 지도를 가로막는다. 컨트롤러는 README 의 기본 예처럼 RotationShim 안에
    Regulated Pure Pursuit 를 두고 ModeAwareController 로 감싼다.

보는 것
    1 같은 쪽 목표 -> 지상만 (z = 0, 이착륙점 0)
    2 바리케이드 너머 -> 바리케이드 앞에서 뜨고 뒤에서 내린다 (이착륙점 2)
    3 /mode_state 가 FLYING 이면 재계획 대신 직전 경로 (hold_during_flight)
    4 FLYING 이면 컨트롤러는 0 속도, 진행 검사는 허용 시간이 지나도 목표를 놓지 않는다
    5 GROUND 면 안쪽 컨트롤러가 그대로 움직이고, 로봇이 제자리라 진행 검사가 목표를 중단한다

ament_add_ros_isolated_pytest_test 로 돌아 ROS_DOMAIN_ID 가 격리된다 (떠 있는 시뮬과 섞이지 않는다).
"""

import copy
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from drobot_msgs.msg import ModeSwitchPlan
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import Twist
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from std_msgs.msg import String
import yaml

START = (1.0, 2.0)
GOAL_SAME_SIDE = (4.0, 2.0)
GOAL_FAR_SIDE = (7.0, 2.0)
BARRICADE = (5.0, 5.3)          # x 범위, 높이 0.5 m
PROGRESS_ALLOWANCE = 3.0        # s — 진행 검사의 허용 시간
# 래퍼의 mode_stale_timeout (예제 1 s). 이 테스트는 래퍼의 동작을 보지 1 s 라는 시간을 보지 않는다.
# 1 s 로 두면 바쁜 머신에서 /mode_state 가 1~3 s 씩 밀려 (2026-12-03 노트북, 10 회 중 6 회)
# 래퍼가 규칙대로 '지상' 으로 읽었다.
WRAPPER_STALE = 5.0


def write_heightmap(path):
    """8 x 4 m, 5 cm 격자. BARRICADE 의 x 범위 전체 폭에 0.5 m."""
    nx, ny, res = 160, 80, 0.05
    in_barricade = [BARRICADE[0] <= (i + 0.5) * res < BARRICADE[1] for i in range(nx)]
    row = ' '.join('0.5000' if b else '0.0000' for b in in_barricade)
    lines = ['# drobot heightmap v1', f'{nx} {ny} {res:.6f} 0.000000 0.000000'] + [row] * ny
    path.write_text('\n'.join(lines) + '\n')


def load_params(name, *keys):
    path = Path(get_package_share_directory(name)) / 'config'
    data = yaml.safe_load((path / keys[0]).read_text())
    for k in keys[1:]:
        data = data[k]
    return data


def write_params(path, heightmap):
    """README 'Configuration' 의 세 곳 + 이 테스트에만 필요한 프레임 · 크기."""
    grid = load_params(
        'drobot_hybrid_planner', 'hybrid_astar_params.yaml', 'planner_server', 'ros__parameters')
    energy = load_params(
        'drobot_hybrid_planner', 'energy_params_estimated_v1.yaml',
        'energy_model', 'ros__parameters')
    elev = load_params(
        'drobot_costmap_2_5d', 'elevation_params.yaml', 'elevation_layer', 'ros__parameters')
    elev.update(plugin='drobot_costmap_2_5d::ElevationLayer', use_pointcloud=False,
                use_laserscan=False, prior_map=str(heightmap))
    inflation = {'plugin': 'nav2_costmap_2d::InflationLayer',
                 'inflation_radius': 0.5, 'cost_scaling_factor': 3.0}
    params = {
        'planner_server': {'ros__parameters': dict(
            grid, expected_planner_frequency=1.0, energy_model=energy)},
        'global_costmap': {'global_costmap': {'ros__parameters': {
            'global_frame': 'map', 'robot_base_frame': 'base_link',
            'update_frequency': 2.0, 'publish_frequency': 1.0, 'rolling_window': False,
            'width': 8, 'height': 4, 'origin_x': 0.0, 'origin_y': 0.0, 'resolution': 0.05,
            'robot_radius': 0.3, 'track_unknown_space': True,
            'plugins': ['elevation_layer', 'elevation_height', 'inflation_layer'],
            'elevation_layer': elev,
            'elevation_height': {'plugin': 'drobot_costmap_2_5d::ElevationHeightLayer',
                                 'source_layer': 'elevation_layer'},
            'inflation_layer': copy.deepcopy(inflation)}}},
        'controller_server': {'ros__parameters': {
            'controller_frequency': 10.0, 'odom_topic': 'odom',
            'progress_checker_plugins': ['progress_checker'],
            'goal_checker_plugins': ['goal_checker'],
            'controller_plugins': ['FollowPath'],
            'progress_checker': {
                'plugin': 'drobot_nav2_plugins::ModeAwareProgressChecker',
                'inner_plugin': 'nav2_controller::SimpleProgressChecker',
                'required_movement_radius': 0.2,
                'movement_time_allowance': PROGRESS_ALLOWANCE,
                'mode_stale_timeout': WRAPPER_STALE},
            'goal_checker': {'plugin': 'nav2_controller::SimpleGoalChecker',
                             'xy_goal_tolerance': 0.25, 'yaw_goal_tolerance': 0.5},
            'FollowPath': {
                'plugin': 'drobot_nav2_plugins::ModeAwareController',
                'inner_plugin': 'nav2_rotation_shim_controller::RotationShimController',
                'primary_controller':
                    'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                'desired_linear_vel': 0.3, 'lookahead_dist': 0.6,
                'min_lookahead_dist': 0.3, 'max_lookahead_dist': 0.9,
                'use_collision_detection': False,
                'mode_stale_timeout': WRAPPER_STALE}}},
        'local_costmap': {'local_costmap': {'ros__parameters': {
            'global_frame': 'odom', 'robot_base_frame': 'base_link',
            'update_frequency': 5.0, 'publish_frequency': 2.0, 'rolling_window': True,
            'width': 3, 'height': 3, 'resolution': 0.05, 'robot_radius': 0.3,
            'plugins': ['inflation_layer'], 'inflation_layer': copy.deepcopy(inflation)}}},
        'lifecycle_manager': {'ros__parameters': {
            'autostart': True, 'bond_timeout': 0.0,
            'node_names': ['planner_server', 'controller_server']}},
    }
    # 같은 dict 를 두 번 넣으면 YAML 별칭(&id)이 생기는데 rcl 파서는 별칭을 받지 않는다 — deepcopy
    path.write_text(yaml.safe_dump(params, allow_unicode=True, sort_keys=False))


def executable(package, name):
    return os.path.join(get_package_prefix(package), 'lib', package, name)


def pose(x, y):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.w = 1.0
    return p


def wait(future, timeout):
    end = time.time() + timeout
    while not future.done() and time.time() < end:
        time.sleep(0.05)
    return future.done()


class Client(Node):
    """
    액션 둘을 부르고, /mode_state 와 가짜 odom 을 전용 스레드에서 10 Hz 로 낸다.

    2026-12-03 에 겪은 것 둘.
      - MultiThreadedExecutor 로 돌리면 이 프로세스의 발행 · 수신이 1~3 s 씩 밀렸다.
        래퍼는 규칙대로(mode_stale_timeout) 그것을 '지상' 으로 읽었다 -> SingleThreadedExecutor.
      - 상태가 바뀔 때마다 'ros2 topic pub' 을 새로 띄우면, 새 발행자가 controller_server 와 서로
        찾기 전 0.3~0.4 s 동안 래퍼가 직전 상태를 들고 있었다 -> 발행자 하나를 끝까지 두고 값만 바꾼다.
    """

    def __init__(self):
        super().__init__('nav2_smoke_client')
        self.plan_ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.follow_ac = ActionClient(self, FollowPath, 'follow_path')
        self.mode_pub = self.create_publisher(String, '/mode_state', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.mode = None
        self.mode_seen = []         # (받은 시각, 값) — 끊김을 가려내려고
        self.create_subscription(
            String, '/mode_state', lambda m: self.mode_seen.append((time.monotonic(), m.data)), 10)
        self.switch = None
        self.cmds = []
        self.create_subscription(
            ModeSwitchPlan, 'mode_switch_points', self._on_switch,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, 'cmd_vel', self.cmds.append, 10)
        self._stop = threading.Event()
        self._ticker = threading.Thread(target=self._tick_loop, daemon=True)
        self._ticker.start()

    def set_mode(self, mode):
        """/mode_state 를 mode 로 바꾼다 (None 이면 내지 않는다). 새 값이 세 번 돌아올 때까지 기다린다."""
        self.mode = mode
        if mode is None:
            return
        self.mode_seen.clear()
        end = time.time() + 10
        while sum(1 for _, v in list(self.mode_seen) if v == mode) < 3 and time.time() < end:
            time.sleep(0.05)
        assert sum(1 for _, v in self.mode_seen if v == mode) >= 3, \
            f'/mode_state {mode} 가 10 s 안에 돌아오지 않았다'

    def stop(self):
        self.set_mode(None)
        self._stop.set()
        self._ticker.join(timeout=2)

    def _tick_loop(self):
        while not self._stop.wait(0.1):
            self._tick()

    def _on_switch(self, msg):
        self.switch = msg

    def _tick(self):
        if self.mode is not None:
            self.mode_pub.publish(String(data=self.mode))
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.header.stamp = self.get_clock().now().to_msg()
        self.odom_pub.publish(odom)

    def plan(self, goal):
        g = ComputePathToPose.Goal()
        g.goal = pose(*goal)
        g.start = pose(*START)
        g.use_start = True
        g.planner_id = 'GridBased'
        sent = self.plan_ac.send_goal_async(g)
        assert wait(sent, 10) and sent.result().accepted, '계획 요청이 받아들여지지 않았다'
        result = sent.result().get_result_async()
        assert wait(result, 30), '계획이 30 s 안에 끝나지 않았다'
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED, \
            f'계획 실패 (status {result.result().status})'
        return result.result().result.path

    def switch_points(self, timeout=2.0):
        end = time.time() + timeout
        while self.switch is None and time.time() < end:
            time.sleep(0.05)
        return list(self.switch.switch_points) if self.switch else None


@pytest.fixture(scope='module')
def nav2(tmp_path_factory):
    """TF 둘 · planner_server · controller_server · lifecycle_manager 를 띄운다."""
    tmp = tmp_path_factory.mktemp('nav2_smoke')
    heightmap, params = tmp / 'barricade.heightmap', tmp / 'params.yaml'
    write_heightmap(heightmap)
    write_params(params, heightmap)
    commands = [
        [executable('tf2_ros', 'static_transform_publisher'),
         '--frame-id', 'map', '--child-frame-id', 'odom'],
        [executable('tf2_ros', 'static_transform_publisher'),
         '--x', str(START[0]), '--y', str(START[1]), '--frame-id', 'odom',
         '--child-frame-id', 'base_link'],
        [executable('nav2_planner', 'planner_server'), '--ros-args', '--params-file', str(params)],
        [executable('nav2_controller', 'controller_server'),
         '--ros-args', '--params-file', str(params)],
        [executable('nav2_lifecycle_manager', 'lifecycle_manager'),
         '--ros-args', '--params-file', str(params)],
    ]
    logs = [open(tmp / f'proc{i}.log', 'w') for i in range(len(commands))]
    procs = [subprocess.Popen(c, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
             for c, log in zip(commands, logs)]
    rclpy.init()
    client = Client()
    # MultiThreadedExecutor 는 이 노트북에서 콜백이 1~3 s 씩 밀렸다 (2026-12-03)
    executor = SingleThreadedExecutor()
    executor.add_node(client)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        up = client.plan_ac.wait_for_server(timeout_sec=60) and \
            client.follow_ac.wait_for_server(timeout_sec=60)
        assert up, f'Nav2 가 60 s 안에 뜨지 않았다 — 로그: {tmp}'
        time.sleep(3.0)     # 전역 지도가 prior_map 을 한 번 그릴 시간
        yield client
    finally:
        client.stop()
        executor.shutdown()
        spinner.join(timeout=5)
        client.destroy_node()
        rclpy.shutdown()
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        for log in logs:
            log.close()


def test_ground_goal_gives_ground_path(nav2):
    nav2.set_mode(None)
    nav2.switch = None
    path = nav2.plan(GOAL_SAME_SIDE)
    assert len(path.poses) > 10
    assert max(p.pose.position.z for p in path.poses) == 0.0
    assert nav2.switch_points() == []


def test_barricade_is_flown_over(nav2):
    nav2.set_mode(None)
    nav2.switch = None
    path = nav2.plan(GOAL_FAR_SIDE)
    air_x = [p.pose.position.x for p in path.poses if p.pose.position.z > 0.0]
    assert air_x, '비행 구간이 없다'
    assert min(air_x) < BARRICADE[0] and max(air_x) > BARRICADE[1], \
        f'비행 구간 x {min(air_x):.2f}~{max(air_x):.2f} 가 바리케이드를 덮지 않는다'
    points = nav2.switch_points()
    assert points is not None and len(points) == 2
    assert [p.switch_type for p in points] == [0, 1]       # GROUND_TO_AIR, AIR_TO_GROUND
    assert points[0].position.x < BARRICADE[0] < BARRICADE[1] < points[1].position.x
    assert nav2.switch.total_flight_energy > 0.0


def test_planner_holds_previous_path_in_flight(nav2):
    nav2.set_mode(None)
    flight = nav2.plan(GOAL_FAR_SIDE)
    nav2.set_mode('FLYING')
    try:
        held = nav2.plan(GOAL_SAME_SIDE)
    finally:
        nav2.set_mode(None)
    assert len(held.poses) == len(flight.poses)
    assert max(p.pose.position.z for p in held.poses) > 0.0


def test_wrappers_hold_in_flight_and_pass_through_on_ground(nav2):
    nav2.set_mode('GROUND')         # 앞 테스트의 FLYING 을 래퍼 · 플래너가 바로 놓게
    path = nav2.plan(GOAL_SAME_SIDE)
    goal = FollowPath.Goal()
    goal.path = path
    goal.controller_id = 'FollowPath'
    goal.goal_checker_id = 'goal_checker'
    goal.progress_checker_id = 'progress_checker'

    nav2.set_mode('FLYING')
    nav2.cmds.clear()
    nav2.mode_seen.clear()
    sent = nav2.follow_ac.send_goal_async(goal)
    assert wait(sent, 10) and sent.result().accepted
    result = sent.result().get_result_async()
    time.sleep(2 * PROGRESS_ALLOWANCE)
    assert not result.done(), '비행 중인데 진행 검사가 목표를 놓았다'
    assert len(nav2.cmds) > 10
    seen = [t for t, _ in nav2.mode_seen]
    gap = max((b - a for a, b in zip(seen, seen[1:])), default=0.0)
    moving = sum(1 for m in nav2.cmds if m.linear.x != 0.0 or m.angular.z != 0.0)
    assert moving == 0, \
        f'비행 중인데 컨트롤러가 0 이 아닌 속도를 냈다 ({moving}/{len(nav2.cmds)}, ' \
        f'이 테스트가 받은 /mode_state 의 가장 긴 간격 {gap:.2f} s)'

    nav2.cmds.clear()               # 전환 전부터 모은다 — 진행 검사가 금방 목표를 끝낼 수 있다
    nav2.set_mode('GROUND')
    end = time.time() + PROGRESS_ALLOWANCE + 2.0
    while time.time() < end and not any(m.linear.x > 0.05 for m in list(nav2.cmds)):
        time.sleep(0.05)
    assert any(m.linear.x > 0.05 for m in list(nav2.cmds)), \
        f'지상인데 안쪽 컨트롤러가 앞으로 가지 않는다 (cmd_vel {len(nav2.cmds)}개)'
    assert wait(result, 10), '로봇이 제자리인데 진행 검사가 목표를 중단하지 않았다'
    assert result.result().status == GoalStatus.STATUS_ABORTED
    nav2.set_mode(None)
