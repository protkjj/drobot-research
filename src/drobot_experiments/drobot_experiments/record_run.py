"""시뮬레이션 주행 궤적 기록기 — RViz 없이 실제 실행 데이터를 받아온다.

왜 이게 필요한가
    포스터에 쓸 그림은 Python 벤치마크 그래프가 아니라
    '실제로 Gazebo 에서 주행한 궤적'이다. 그런데 RViz 를 띄우면
    GPU·X 서버를 점유해 원격 데스크톱이 먹통이 된 전례가 두 번 있다.

    그래서 화면 없이 토픽만 받아 JSON 으로 떨군다.
    그림은 macOS 쪽에서 benchmark/plot_sim_run.py 로 그린다.

받는 것
    /plan                 플래너가 낸 계획 경로 (nav_msgs/Path)
    /mode_switch_points   이·착륙 지점 (drobot_msgs/ModeSwitchPlan)  ← 우리 기여
    /mode_state           mode_manager 가 실제로 수행한 상태 (std_msgs/String)
    /odom                 실제 주행 궤적 (nav_msgs/Odometry) — 높이(z)까지. 물리 비행이면 뜬 높이가 남는다
    /cmd_vel              컨트롤러가 낸 속도 명령 (geometry_msgs/Twist)
    /energy/air_power     시뮬 로터로 잰 비행 전력 (std_msgs/Float32) — 물리 비행일 때만 온다
    mode_manager 의 backend 파라미터   비행을 어떻게 수행했나 (sim = 운동학 재생, gz_multicopter = 물리 비행)

끝나면 trial_summary.csv 에 한 줄을 덧붙인다 (빌드 매니페스트의 C 완료 기준).

에너지 — --energy 로 이 실행에 쓴 에너지 세트 이름을 준다 (launch 의 energy:= 와 같은 값)
    JSON 에 energy_set 으로 남고, 요약의 에너지 세 칸이 그 세트의 계수로 채워진다.
    값은 플래너의 에너지 모델을 실제로 간 궤적에 적용한 것이다 — 측정이 아니다
    (executed_energy.py). 안 주면 에너지 칸은 빈다.

이 파일은 colcon 설치 없이 python3 로 바로 실행된다 — 빌드가 필요 없다.

사용법 (컨테이너 안에서)
    python3 record_run.py --world easy_open --energy derived --out /app/sim_easy_open.json
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
# nav_msgs/Path 와 이름이 겹친다. 파일 경로는 FsPath 로 쓴다.
from pathlib import Path as FsPath

import rclpy
import rclpy.parameter
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy

from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry, Path
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.srv import GetParameters

# 같은 패키지. 설치 전 python3 로 직접 돌릴 때를 위해 경로를 보탠다.
try:
    from drobot_experiments import executed_energy, trial_summary
except ImportError:
    sys.path.insert(0, str(FsPath(__file__).resolve().parents[1]))
    from drobot_experiments import executed_energy, trial_summary

try:
    from drobot_msgs.msg import ModeSwitchPlan
except ImportError:            # 메시지 패키지가 없으면 그 토픽만 건너뛴다
    ModeSwitchPlan = None

try:
    from sensor_msgs.msg import JointState
except ImportError:            # 없으면 팔 관절 각도만 남기지 않는다
    JointState = None

# benchmark/envs/heightmap.py 와 config/spawn_positions.yaml 의 값.
# 여기 하드코딩하는 이유: 컨테이너 안에서 benchmark/ 를 import 하지 않으려고.
GOALS = {
    "easy_open":       (18.5, 7.0),
    "easy_corridor":   (18.5, 2.0),
    "medium_open":     (20.5, 7.0),
    "medium_corridor": (20.5, 2.0),
    "hard_open":       (22.5, 8.0),
    "hard_corridor":   (22.5, 8.0),
    # 독립연구 통제 맵 — 전부 같은 시작(2,1)/목표(2,10), 장애물 높이만 다르다
    "base_map_h0.05":  (2.0, 10.0),
    "base_map_h0.3":   (2.0, 10.0),
    "base_map_h0.5":   (2.0, 10.0),
    # 비행 강제(nogap) · 좁은 틈(narrow) — spawn_positions.yaml 과 같은 목표
    "base_map_h0.5_nogap":   (2.0, 10.0),
    "base_map_h0.5_narrow":  (2.0, 10.0),
    "base_map_h0.5_narrow1": (2.0, 10.0),
    "base_map_h1":     (2.0, 10.0),
    "base_map_h1.8":   (2.0, 10.0),
    "base_map_h2.5":   (2.0, 10.0),
    "base_map_h0.5_nogap":   (2.0, 10.0),
    "base_map_h0.5_narrow":  (2.0, 10.0),
    "base_map_h0.5_narrow1": (2.0, 10.0),
    # 상황별 맵 (benchmark/four_planner_lab/scenario_defs.py 와 같은 값)
    "scn_open":         (19.0, 3.0),
    "scn_short_detour": (19.0, 3.0),
    "scn_blocked":      (19.0, 3.0),
    "scn_mixed":        (19.0, 3.0),
    "scn_loop":         (16.0, 1.5),
    "scn_tall":         (19.0, 3.0),
    "scn_detour":       (19.0, 2.0),
    "scn_mixed_wide":   (19.0, 5.0),
    "scn_sill":         (19.0, 2.0),
    "scn_curb":         (19.0, 2.0),
    "scn_mixed_step":   (19.0, 2.0),
    "scn_step_2cm":     (19.0, 2.0),
    "scn_step_3cm":     (19.0, 2.0),
    "scn_step_5cm":     (19.0, 2.0),
    "scn_step_6cm":     (19.0, 2.0),
    # 공개 맵 (benchmark/world_collection/worlds.json 과 같은 값)
    "scn_wc_sc4":                     (18.3, 11.1),
    "scn_wc_sc8":                     (28.7, 19.0),
    "scn_wc_sc2a":                    (29.6, 12.1),
    "scn_wc_sc3":                     (21.2, 18.2),
    "scn_wc_maze_perfect":            (18.85, 18.85),
    "scn_wc_maze_braid50":            (18.85, 18.85),
    "scn_wc_sc7a":                    (28.2, 21.2),
    "scn_wc_sc7b":                    (28.2, 21.2),
    "scn_wc_rp2":                     (53.8, 33.0),
    "scn_wc_sc4_blocked":             (18.3, 11.1),
    "scn_wc_sc8_blocked":             (28.7, 19.0),
    "scn_wc_sc2a_blocked":            (29.6, 12.1),
    "scn_wc_sc3_blocked":             (21.2, 18.2),
    "scn_wc_maze_perfect_blocked":    (18.85, 18.85),
    "scn_wc_maze_braid50_blocked":    (18.85, 18.85),
    "scn_wc_rp2_lowered":             (53.8, 33.0),
    "scn_wc_sc8_x15_low":             (43.05, 28.5),
    "scn_wc_sc8_x15_l2l2":            (43.05, 28.5),
    "scn_wc_sc8_x15_sp2l2":           (43.05, 28.5),
    "scn_wc_sc7b_steps":              (28.2, 21.2),
    # 지형 시험 (2026-12-07) — 경사 · 거칠기 판정 확인용 (scenario_defs.py 의 _ramp_room · _rough_room)
    "scn_ramp_10":      (19.0, 2.0),
    "scn_ramp_15":      (19.0, 2.0),
    "scn_ramp_20":      (19.0, 2.0),
    "scn_rough_mild":   (19.0, 2.0),
    "scn_rough_strong": (19.0, 2.0),
    "scn_ramp_cliff":   (19.0, 2.0),
    "scn_alt_gap_2":    (19.0, 2.0),
    "scn_alt_gap_4":    (19.0, 2.0),
    "scn_alt_gap_5":    (19.0, 2.0),
    "scn_alt_gap_6":    (19.0, 2.0),
    "scn_alt_gap_7":    (19.0, 2.0),
    "scn_alt_gap_8":    (19.0, 2.0),
    "scn_alt_gap_10":   (19.0, 2.0),
}

# Nav2 가 성공을 낸 뒤 로봇이 지상 모드로 돌아오기를 기다리는 상한 (s) — wait_until_grounded.
# 물리 비행의 착륙점 위 정지 · 하강 · 로버 변신이 10 s 안팎이다.
LANDING_WAIT_S = 60.0
# mode_manager 의 /mode_state 중 '지상에 있고 전환 중이 아닌' 상태 (switch_tracker.py)
GROUND_STATE = "GROUND"

# 비행 전력 시계열을 남기는 간격 (s). energy_logger 는 20 Hz 로 낸다 — 적분은 전부 쓰고
# 기록만 솎는다 (그림·로터가 돈 시간 계산용).
AIR_SERIES_DT = 0.1

# 팔 관절 넷 (로버 0 rad <-> 드론 1.5708 rad) — drobot_controller/transform_manager.py 의 ARM_JOINTS 와 같다.
# 변신하는 동안의 실제 각도를 남겨, 3D 재생(benchmark/four_planner_lab/render_run_3d.py)이 Gazebo 의 변신을
# 그대로 다시 그리게 한다. 측정 · 집계에는 쓰지 않는다.
ARM_JOINTS = ("lf_arm_rev", "lr_arm_rev", "rf_arm_rev", "rr_arm_rev")
ARM_MIN_STEP_RAD = 0.005      # 어느 팔이든 이만큼 넘게 바뀐 때만 적는다 (가만히 있는 동안은 쌓지 않는다)

LATCHED = QoSProfile(depth=1,
                     reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class Recorder(Node):
    def __init__(self, world: str, goal_xy, timeout: float, energy_set: str | None = None,
                 planner: str | None = None):
        super().__init__("drobot_run_recorder")
        # 노드 시계만 sim time 으로 — 비행 에너지(/energy/air_power) 적분용. 벽시계로 적분하면
        # RTF < 1 일 때 같은 비행에 에너지가 부풀려진다. 나머지 기록(time.time())은 그대로 벽시계다.
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", rclpy.parameter.Parameter.Type.BOOL, True)])
        self.world = world
        self.goal_xy = goal_xy
        self.timeout = timeout
        # 이 실행에 쓴 에너지 세트 이름 (launch 의 energy:=). 여기서는 적어 두기만 한다 —
        # 실행 에너지를 어느 계수로 매길지 나중에 알 수 있게.
        self.energy_set = energy_set
        self.planner = planner      # 어느 방식으로 돌렸나 (RUN 3-F) — 기록에 남긴다

        self.plan = []            # 플래너가 낸 마지막 계획
        self.plan_history = 0     # 재계획 횟수 — 몇 번 다시 짰는지
        self.odom = []            # 실제 주행 궤적 [(t, x, y, yaw, z)]
        self.switches = []        # 마지막으로 받은 '비어 있지 않은' 전환 계획
        self.n_plans = 0          # 받은 전환 계획 수
        self.n_plans_switch = 0   # 그중 전환점이 있던 것
        self.mode_timeline = []   # [(t, 상태)] — 실제로 수행된 전이
        self.takeoff_plans = []   # [{t, switches}] — 이륙할 때마다 그때 유효하던 전환 계획
        self.mode_now = None
        self.cmd = []             # 컨트롤러 명령 [(t, vx, wz)]
        self.arm_joints = []      # 팔 관절 각도 [(t, lf, lr, rf, rr)] — 바뀔 때만 (ARM_MIN_STEP_RAD)
        self.t_goal = None        # 목표를 보낸 시각
        # Nav2 가 결과를 낸 시각 (기록 시작 기준 s). 비행 중에 성공이 나면 기록은 착륙까지 이어지므로
        # duration_s 와 다르다 — 그 차이가 '목표 위에 온 뒤 내려와 로버로 돌아오는 데 든 시간' 이다.
        self.nav_result_s = None
        self.grounded_at_end = None   # 끝날 때 지상 모드였나 (mode_manager 가 없었으면 None)
        self.planner_time = None  # 목표 -> 첫 계획까지 걸린 시간
        self.plan_msg = None
        self.t0 = time.time()
        self.result = None
        # 비행 전력 실측(시뮬 로터) 적분 — energy_logger(air_source: rotor_sim) 의 /energy/air_power
        self.air_j = 0.0
        self.air_seen = False
        self.plan_flight_wh = None    # 마지막 비어 있지 않은 계획의 total_flight_energy
        self._air_last = None
        self.air_power = []           # [(t, W)] — AIR_SERIES_DT 간격 (t 는 다른 기록과 같은 벽시계)
        # 비행을 어떻게 수행했나 — mode_manager 의 backend 값 (query_flight_backend 가 채운다).
        # 운동학 재생(sim)과 물리 비행(gz_multicopter)의 기록을 나중에 섞지 않으려고 남긴다.
        self.flight_backend = None

        self.create_subscription(Path, "/plan", self._on_plan, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 20)
        # mode_manager 가 실제로 뭘 했는지. 계획과 실행은 다를 수 있다.
        self.create_subscription(String, "/mode_state", self._on_mode, 10)
        self.create_subscription(Float32, "/energy/air_power", self._on_air, 10)
        if JointState is not None:
            self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        if ModeSwitchPlan is not None:
            self.create_subscription(ModeSwitchPlan, "/mode_switch_points",
                                     self._on_switch, LATCHED)

        self.ac = ActionClient(self, NavigateToPose, "navigate_to_pose")

    # ---- 콜백 ----
    def _on_plan(self, msg: Path):
        self.plan = [(p.pose.position.x, p.pose.position.y, p.pose.position.z)
                     for p in msg.poses]
        self.plan_msg = msg          # --hold 로 재발행할 원본
        self.plan_history += 1
        # 첫 계획까지의 시간만 센다. 이후는 재계획이라 성격이 다르다.
        if self.t_goal is not None and self.planner_time is None:
            self.planner_time = time.time() - self.t_goal

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y ** 2 + q.z ** 2))
        # z 는 끝에 붙인다 — 예전 기록(4 칸)을 읽는 쪽이 칸 번호로 읽으므로 그대로 돈다.
        self.odom.append((round(time.time() - self.t0, 3),
                          round(p.x, 4), round(p.y, 4), round(yaw, 4), round(p.z, 4)))

    def _on_cmd(self, msg: Twist):
        """컨트롤러가 실제로 뭘 시켰는지 남긴다.

        왜 필요한가: 로봇이 안 가는 이유가 "명령을 안 줘서"인지
        "명령은 줬는데 안 움직여서"인지, odom 만으로는 안 갈린다.
        base_map 주행에서 로봇이 반지름 0.12 m 원을 1.9 바퀴 돈 적이 있는데,
        그게 제자리 회전 명령인지 곡선 주행 명령인지 구분하려면 이게 있어야 한다.
        """
        self.cmd.append((round(time.time() - self.t0, 3),
                         round(msg.linear.x, 4), round(msg.angular.z, 4)))

    def _on_joints(self, msg):
        """팔 관절 넷의 각도 — 처음 한 번과, 그 뒤로는 바뀔 때만 남긴다."""
        try:
            pos = [float(msg.position[msg.name.index(j)]) for j in ARM_JOINTS]
        except (ValueError, IndexError):
            return                # 팔 관절이 들어 있지 않은 메시지
        last = self.arm_joints[-1][1:] if self.arm_joints else None
        if last is None or max(abs(a - b) for a, b in zip(pos, last)) >= ARM_MIN_STEP_RAD:
            self.arm_joints.append((round(time.time() - self.t0, 3), *(round(v, 4) for v in pos)))

    def _on_air(self, msg: Float32):
        """비행 전력(W)을 실험 내내 적분한다. 지상에서는 로터가 멈춰 0 이다."""
        t, p = self.get_clock().now().nanoseconds * 1e-9, float(msg.data)
        if self._air_last is not None:
            t0, p0 = self._air_last
            if 0.0 < t - t0 < 1.0:
                self.air_j += 0.5 * (p0 + p) * (t - t0)
        self._air_last = (t, p)
        self.air_seen = True
        tw = round(time.time() - self.t0, 3)
        if not self.air_power or tw - self.air_power[-1][0] >= AIR_SERIES_DT:
            self.air_power.append((tw, round(p, 1)))

    def _on_mode(self, msg: String):
        """mode_manager 의 상태 전이를 기록한다.

        왜 필요한가: 계획(/mode_switch_points)과 실행은 다르다. 계획에
        전환점이 있어도 실행이 안 될 수 있고, 반대로 실행이 끝난 뒤
        계획이 비어 올 수도 있다. 실제로 몇 번 전환했는지는 이쪽이 진실이다.
        """
        if msg.data != self.mode_now:
            t = round(time.time() - self.t0, 3)
            self.mode_timeline.append((t, msg.data))
            if msg.data == "TAKING_OFF":
                # 이 이륙에 쓰인 계획을 따로 남긴다. self.switches 는 '마지막으로 받은' 계획이라
                # 착륙 뒤 재계획에서 스쳐 간 다른 계획으로 바뀐다 — scn_blocked 기록의
                # mode_switches 는 실제로 넘은 바리케이드가 아니라 목표 앞 0.2 m 짜리였다.
                # 실행 에너지의 고도 항은 여기 남긴 계획의 비행 고도로 매긴다.
                self.takeoff_plans.append({"t": t, "switches": list(self.switches)})
            self.mode_now = msg.data

    def _on_switch(self, msg):
        self.n_plans += 1
        if not msg.switch_points:
            # 빈 계획으로 덮지 않는다. Nav2 가 재계획하면서 마지막에 전환점
            # 없는 계획을 내면, 그걸 저장해 "비행을 안 썼다" 로 기록된다.
            # 실제로 비행을 하고도 0 회로 적힌 적이 있다.
            return
        self.n_plans_switch += 1
        self.switches = [{
            "x": s.position.x, "y": s.position.y,
            "altitude": s.flight_altitude,
            "type": int(s.switch_type),
            "energy_wh": s.estimated_energy_cost,
            "pair_id": int(s.pair_id),
        } for s in msg.switch_points]
        # 순항까지 더한 계획 비행 에너지. 이착륙점의 energy_wh 는 전환 비용만이다
        # (hybrid_astar_planner.cpp — 순항은 total_flight_energy 에만 들어 있다).
        self.plan_flight_wh = float(msg.total_flight_energy)

    # ---- 실행 ----
    def query_flight_backend(self, timeout: float = 3.0) -> str | None:
        """mode_manager 가 실제로 쓰는 비행 백엔드를 물어 본다. 못 물으면 None.

        인자로 받지 않고 묻는 이유: 백엔드는 mode_manager 를 띄운 쪽이 정한다 (sync.sh 의
        DROBOT_FLIGHT_BACKEND, 또는 손으로 준 -p backend:=...). 여기서 따로 받으면 둘이
        어긋나도 모른다. 떠 있는 노드에 묻는 것이 실제로 돈 값이다.
        """
        cli = self.create_client(GetParameters, "/mode_manager/get_parameters")
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                return None
            fut = cli.call_async(GetParameters.Request(names=["backend"]))
            rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
            res = fut.result()
            if res is None or not res.values:
                return None
            self.flight_backend = res.values[0].string_value or None
            return self.flight_backend
        finally:
            self.destroy_client(cli)

    def send_goal(self) -> bool:
        self.get_logger().info("navigate_to_pose 액션 서버 대기 중...")
        if not self.ac.wait_for_server(timeout_sec=30.0):
            self.get_logger().error("액션 서버가 안 뜬다 — Nav2 가 활성화됐는지 확인할 것")
            return False

        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = "map"
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = float(self.goal_xy[0])
        g.pose.pose.position.y = float(self.goal_xy[1])
        g.pose.pose.orientation.w = 1.0

        self.get_logger().info(f"목표 전송 {self.goal_xy}")
        self.t_goal = time.time()
        fut = self.ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("목표가 거부됐다")
            return False

        res_fut = handle.get_result_async()
        deadline = time.time() + self.timeout
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if res_fut.done():
                # 완료 != 성공. 예전에 이걸 구분 안 해서 bt_navigator 가
                # "Goal failed" 를 냈는데도 JSON 에 succeeded 로 적혔다.
                # 실패한 실행을 성공으로 기록하면 결과 해석이 통째로 틀어진다.
                st = res_fut.result().status
                ok = st == GoalStatus.STATUS_SUCCEEDED
                self.nav_result_s = round(time.time() - self.t0, 3)
                self.result = {
                    GoalStatus.STATUS_SUCCEEDED: "succeeded",
                    GoalStatus.STATUS_ABORTED: "aborted",
                    GoalStatus.STATUS_CANCELED: "canceled",
                }.get(st, f"status_{st}")
                if ok:
                    self.get_logger().info("목표 도달")
                    if not self.wait_until_grounded():
                        # 목표 위에는 왔지만 내려오지 못했다 — 성공으로 적지 않는다
                        self.result = "timeout"
                        self.get_logger().error(
                            f"목표 위에 왔지만 지상 모드로 돌아오지 못했다 (상태 {self.mode_now}) — timeout 으로 적는다")
                else:
                    self.get_logger().error(f"목표 실패 — {self.result}")
                if self.mode_now is not None:
                    self.grounded_at_end = self.mode_now == GROUND_STATE
                return True
        self.result = "timeout"
        if self.mode_now is not None:
            self.grounded_at_end = self.mode_now == GROUND_STATE
        self.get_logger().warn(f"{self.timeout}초 안에 도달하지 못했다 "
                               f"(그래도 기록한 궤적은 저장한다)")
        return True

    def wait_until_grounded(self, limit: float = LANDING_WAIT_S) -> bool:
        """Nav2 가 성공을 냈는데 아직 비행 구간 안이면, 지상 모드로 돌아올 때까지 기록을 잇는다.

        물리 비행(backend gz_multicopter)에서는 로봇이 목표 위(수평 xy_goal_tolerance 0.30 m 안)에
        오는 순간 Nav2 가 성공을 낸다 — 아직 떠 있는데도. 2026-11-30 scn_blocked · drone_only:
        50.8 s 에 성공, 그때 높이 0.80 m, 상태 TAKING_OFF. 거기서 기록을 끝내면 착륙이 빠지고
        (실행 에너지가 이 비행을 '확인되지 않은 이륙' 으로 읽어 0 으로 매겼다) 다음 실행이 떠 있는
        로봇째로 시뮬을 끈다. 임무는 내려와서 로버로 돌아와야 끝난 것이다.

        운동학 재생에서는 착륙점에 옮겨 놓는 순간이 곧 도착이라 이 구간이 로버 변신 3 s 쯤뿐이다.
        지상으로 도착한 실행은 이미 GROUND 라 바로 돌아간다. mode_manager 가 없으면(상태를 받은 적이
        없으면) 기다리지 않는다.
        """
        if self.mode_now in (None, GROUND_STATE):
            return True
        self.get_logger().info(
            f"아직 {self.mode_now} — 내려와 지상 모드로 돌아올 때까지 기록을 잇는다 (최대 {limit:.0f} s)")
        t_end = time.time() + limit
        while rclpy.ok() and time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.mode_now == GROUND_STATE:
                self.get_logger().info(
                    f"지상 모드 복귀 — 목표 도달 뒤 {time.time() - self.t0 - self.nav_result_s:.1f} s")
                return True
        return False

    def dump(self, path: str):
        data = {
            "world": self.world,
            "energy_set": self.energy_set,
            "planner": self.planner,
            # 비행 백엔드 — sim(운동학 재생) | gz_multicopter(물리 비행). mode_manager 가 없었으면 None
            "flight_backend": self.flight_backend,
            "goal": list(self.goal_xy),
            "result": self.result,
            "n_replans": self.plan_history,
            "plan": self.plan,
            "odom": self.odom,
            "cmd_vel": self.cmd,
            "mode_switches": self.switches,
            "plan_flight_energy_wh": self.plan_flight_wh,
            "n_plans": self.n_plans,
            "n_plans_with_switches": self.n_plans_switch,
            "mode_timeline": self.mode_timeline,
            "takeoff_plans": self.takeoff_plans,
            # 시뮬 로터로 잰 비행 에너지 (Wh). 토픽이 없었으면 None — 0 과 구분한다.
            "flight_energy_sim_wh": (round(self.air_j / 3600.0, 4) if self.air_seen else None),
            # 그 전력의 시계열 [(t, W)] — 0.1 s 간격. 토픽이 없었으면 빈 목록
            "air_power": self.air_power,
            # 팔 관절 각도 (rad) — 3D 재생용. 토픽이 없었으면 samples 가 빈 목록이다
            "arm_joints": {"names": list(ARM_JOINTS), "samples": self.arm_joints},
            "duration_s": round(time.time() - self.t0, 2),
            # Nav2 가 결과를 낸 시각과, 끝날 때 지상 모드였는지 (wait_until_grounded)
            "nav_result_s": self.nav_result_s,
            "grounded_at_end": self.grounded_at_end,
            "planner_time_s": (round(self.planner_time, 3)
                               if self.planner_time is not None else None),
        }
        with open(path, "w") as f:
            json.dump(data, f)
        print(f"\n저장 {path}")
        print(f"  계획 경로 {len(self.plan)}점 · 재계획 {self.plan_history}회")
        print(f"  주행 궤적 {len(self.odom)}점 · {data['duration_s']}초")
        if self.cmd:
            # 전진 없이 회전만 시킨 비율. 높으면 컨트롤러가 제자리에서 맴돈 것이다.
            spin = sum(1 for _, vx, wz in self.cmd if abs(vx) < 0.01 and abs(wz) > 0.05)
            still = sum(1 for _, vx, wz in self.cmd if abs(vx) < 0.01 and abs(wz) <= 0.05)
            vmax = max(abs(v) for _, v, _ in self.cmd)
            print(f"  속도 명령 {len(self.cmd)}개 · 최대 전진 {vmax:.3f} m/s · "
                  f"회전만 {100*spin/len(self.cmd):.0f}% · 정지 {100*still/len(self.cmd):.0f}%")
        # 계획과 실행을 따로 적는다 — 둘이 다를 수 있다
        takeoffs = sum(1 for _, m in self.mode_timeline if m == "TAKING_OFF")
        print(f"  전환 계획 {len(self.switches)}점 "
              f"(계획 {self.n_plans}건 중 {self.n_plans_switch}건에 전환점 있음)")
        if self.mode_timeline:
            print(f"  실제 수행 이륙 {takeoffs}회 · 상태 전이 "
                  f"{' -> '.join(m for _, m in self.mode_timeline)}")
        else:
            print("  실제 수행 — /mode_state 를 못 받음 (mode_manager 가 떠 있었나?)")
        print(f"  비행 백엔드 {self.flight_backend}"
              + (f" · 시뮬 로터 에너지 {data['flight_energy_sim_wh']} Wh "
                 "(가상 로터 회전 속도로 잰 값 — 시뮬 기체의 것이다)" if self.air_seen else ""))
        print(f"  결과 {self.result}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True, choices=sorted(GOALS))
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=180.0)
    ap.add_argument("--hold", action="store_true",
                    help="기록 후 계획 경로를 latch 토픽으로 계속 발행 (RViz 캡처용)")
    ap.add_argument("--summary", default="/app/data/trial_summary.csv",
                    help="한 줄 요약을 덧붙일 CSV ('' 로 두면 안 씀)")
    ap.add_argument("--planner", default="proposed", choices=trial_summary.PLANNERS,
                    help="어느 플래너(방식)로 돌렸는지 — 요약 표의 비교 축. "
                         "./sync.sh run <world> <planner> 가 넘긴다")
    ap.add_argument("--goal", type=float, nargs=2, metavar=("X", "Y"), default=None,
                    help="목표를 직접 준다 (기본: 월드별 GOALS). 특정 상황 재현용")
    ap.add_argument("--energy", default=None, metavar="SET",
                    help="이 실행에 쓴 에너지 세트 이름 — launch 의 energy:= 와 같은 값 "
                         "(default | derived | estimated_v0 | estimated_v1). JSON 에 남기고 "
                         "요약의 에너지 칸을 이 세트의 계수로 채운다 (모델 값, 측정 아님). "
                         "안 주면 에너지 칸은 빈다")
    a = ap.parse_args()

    rclpy.init()
    goal = tuple(a.goal) if a.goal else GOALS[a.world]
    node = Recorder(a.world, goal, a.timeout, a.energy, a.planner)

    # Nav2 가 뜨고 초기 위치가 잡힐 때까지 잠깐 받아둔다
    node.get_logger().info("토픽 수신 대기 (5초)")
    t = time.time()
    while time.time() - t < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    backend = node.query_flight_backend()
    node.get_logger().info(
        f"비행 백엔드: {backend}" if backend
        else "비행 백엔드를 알 수 없다 (mode_manager 가 떠 있나?) — 기록에는 None 으로 남는다")

    ok = node.send_goal()
    node.dump(a.out)

    # 실행 에너지 — 플래너의 에너지 모델을 실제로 간 궤적에 적용한 값 (측정 아님).
    # 계획에 비행이 있었어도 이륙하지 않았으면 비행 에너지는 0 이다.
    energy, why = executed_energy.energy_for_run(json.load(open(a.out)))
    if energy is not None:
        print(f"  모델 에너지 [{energy.set_name}] {executed_energy.describe(energy)}"
              "  (측정 아님)")
        for note in energy.executed.notes:
            print(f"    · {note}")
    else:
        print(f"  모델 에너지 — 계산 안 함: {why}")

    if a.summary:
        # 요약은 실패한 run 도 남긴다. 실패가 몇 번이었는지가
        # 결과 해석에 필요한 정보이기 때문이다.
        row = trial_summary.record(json.load(open(a.out)),
                                   FsPath(a.summary), a.planner)
        print(f"  요약 추가 -> {a.summary}  (trial {row['trial_id']})")

    if a.hold:
        # Nav2 의 /plan 은 latch 가 아니라, 목표가 끝나면 발행이 멈춘다.
        # 그러면 나중에 RViz 를 켰을 때 아무것도 안 보인다.
        # 마지막으로 받은 계획을 transient_local 로 다시 내보내 붙잡아둔다.
        if node.plan_msg is None:
            node.get_logger().error("붙잡아둘 계획이 없다 (/plan 을 한 번도 못 받음)")
        else:
            pub = node.create_publisher(Path, "/viz/plan_latched", LATCHED)
            pub.publish(node.plan_msg)
            print(f"\n/viz/plan_latched 로 {len(node.plan_msg.poses)}점 붙잡아뒀다.")
            print("RViz 에서 Path 디스플레이로 이 토픽을 추가하면 언제 켜도 보인다.")
            print("(Durability Policy 를 Transient Local 로 둘 것)")
            print("Ctrl+C 로 종료.")
            try:
                rclpy.spin(node)
            except KeyboardInterrupt:
                pass

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
