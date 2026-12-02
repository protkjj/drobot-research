#!/usr/bin/env python3
"""모드 전환 관리자 — 계획에 적힌 이·착륙 지점을 실제 전환으로 옮긴다.

왜 이 노드가 필요한가
    B(플래너)가 /mode_switch_points 로 "여기서 이륙, 저기서 착륙" 을 낸다.
    그런데 그걸 실행하는 주체가 없어서, 지금 로봇은 비행 구간을 만나면
    지상 컨트롤러(DWB)로 장애물을 통과하려다 실패한다. 이 노드가 그 빈칸이다.

PX4 는 아직 없다 — 확인한 사실
    시뮬에 PX4 SITL 도 멀티콥터 물리도 없다 (Gazebo 플러그인이 DiffDrive).
    px4_msgs·px4-ros2-interface-lib 서브모듈도 체크아웃되지 않았다.
    그래서 빌드 매니페스트의 "PX4 이착륙" 은 Phase 2 실물용으로 두고,
    지금은 같은 표의 C 완료 기준인 "시뮬 전환" 을 만든다.

이 파일이 하는 일 / 안 하는 일
    한다    ROS 배선 — 토픽 구독, TF 조회, 파라미터 로드, 자세 전송, 로그
    안 한다 전환 판정   switch_tracker.py   (ROS 를 모름)
            비행 타이밍 flight_profile.py   (ROS 도 Gazebo 도 모름)
            이착륙 실행 backends.py         (전송 방식을 주입받음)
            구간 순서   flight_sequence.py  (변신 → 비행 → 복귀 변신, ROS 를 모름)
            암 회전     transform_manager   (drobot_controller, 서비스로 부른다)

    나눈 이유: 전환이 안 됐을 때 "지점을 잘못 집었나 / 타이밍이 틀렸나 /
    못 띄웠나 / 전송이 실패했나 / 변신이 안 됐나" 를 갈라내기 위해서다.
    덤으로 시뮬 없이 맥북에서 ROS 를 모르는 넷이 전부 검증된다.

변신 (2026-11-20 부터)
    이륙 직전에 /transform_to_drone, 착륙 직후에 /transform_to_rover 를 부른다.
    순서와 실패 처리는 flight_sequence.py 참고. 예전에는 mode_switch_executor 가
    같은 전환점을 따로 판정해 불렀다 — 두 노드가 서로를 몰라 순서가 보장되지
    않았다 (documents/REQUIREMENTS_TRACE.md D-6).

자세 전송
    ros_gz_interfaces/srv/SetEntityPose 를 먼저 쓰고, 없으면 gz CLI 로
    떨어진다. 서비스는 bridge 설정이 필요한데 그 파일이 bringup(공동)이라
    없을 수도 있기 때문이다. 떨어질 때는 style 을 hop 으로 낮춘다
    (CLI 는 프로세스를 매번 띄워서 20Hz 를 못 낸다).
"""
from __future__ import annotations

import math
import threading
import time
from pathlib import Path

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry, Path as NavPath
from rcl_interfaces.msg import ParameterType
from sensor_msgs.msg import BatteryState
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

import tf2_ros

from drobot_msgs.msg import ModeSwitchPlan

from drobot_mode_manager.backends import cli_sender, make_backend
from drobot_mode_manager.flight_controller import Command, State
from drobot_mode_manager.flight_profile import (
    FlightSegment, Pose, air_route_from_path, join_route, landing_reset_pose)
from drobot_mode_manager.flight_sequence import TakeoffAttempts, run_segment
from drobot_mode_manager.switch_tracker import GROUND, STOPPING, SwitchPoint, SwitchTracker

try:
    from robot_localization.srv import SetPose
except ImportError:
    SetPose = None

try:
    from slam_toolbox.srv import Pause as SlamPause
except ImportError:
    SlamPause = None

try:
    from ros_gz_interfaces.srv import SetEntityPose
except ImportError:          # bridge 패키지가 없으면 CLI 로 간다
    SetEntityPose = None

# 플래너가 rclcpp::QoS(1).transient_local() 로 낸다
# (hybrid_astar_planner.cpp:130). 늦게 뜬 이 노드도 마지막 계획을 받아야
# 하므로 정확히 맞춰야 한다. 안 맞으면 연결 자체가 안 된다.
LATCHED = QoSProfile(depth=1,
                     reliability=QoSReliabilityPolicy.RELIABLE,
                     durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class ModeManager(Node):
    def __init__(self):
        # 이름이 config 의 최상위 키와 같아야 --params-file 이 적용된다.
        # 예전 이름 "drobot_mode_manager" 로는 mode_switch_params.yaml 이 통째로
        # 무시되고 아래 fallback 기본값만 쓰였다 (2026-11-20 확인 — 기본값이 yaml 과
        # 같아서 겉으로는 드러나지 않았다).
        super().__init__("mode_manager")

        # 값은 yaml, 코드엔 fallback 기본값만 — 패키지 가이드 06 절.
        # 진실의 출처는 config/mode_switch_params.yaml 이다.
        p = self.declare_parameter
        self.backend = p("backend", "sim").value
        # 저장소 전체가 base_footprint 를 쓴다 (ekf.yaml, slam_params.yaml).
        # 인터페이스 규약 ① 을 base_footprint 로 개정하기로 했다
        # (2026-11-20, documents/REQUIREMENTS_TRACE.md D-4).
        self.base_frame = p("base_frame", "base_footprint").value
        self.map_frame = p("map_frame", "map").value

        self.tracker = SwitchTracker(
            arrival_radius=p("arrival_radius", 0.35).value,
            velocity_threshold=p("velocity_threshold", 0.05).value,
            cooldown_after_landing=p("cooldown_after_landing", 3.0).value,
            max_flight_distance=p("max_flight_distance", 15.0).value,
            min_ceiling_clearance=p("min_ceiling_clearance", 0.5).value,
            battery_emergency_threshold=p("battery_emergency_threshold", 15.0).value,
            battery_safety_margin=p("battery_safety_margin", 1.2).value,
            battery_capacity_wh=p("battery_capacity_wh", 100.0).value,
            # INA226 이 아직 없다. 시뮬에서는 배터리를 몰라도 진행한다.
            # 실물에서는 True 로 올린다 — 그때는 '모르면 안 띄운다'가 맞다.
            require_battery=p("require_battery", False).value,
            # 이륙점에 닿아 정지를 기다리는 최대 시간. 넘으면 경고하고 이륙한다.
            stop_timeout=p("stop_timeout", 3.0).value,
            stop_radius=p("stop_radius", 0.10).value,
        )
        self.warned_tf = False
        self.warned_batt = False
        self.yaw = 0.0                 # 자세를 쓸 때 방향을 보존하려고 추적
        self.flight_result: bool | None = None   # 백엔드 스레드가 채운다
        self.flight_rover_ready = True           # 구간이 끝났을 때 로버 형태인가
        self.flight_up: SwitchPoint | None = None   # 진행 중인 구간의 이륙점
        # 같은 이륙 자리에서 이만큼 실패하면 거기서는 더 시도하지 않는다 (0 = 제한 없음)
        self.attempts = TakeoffAttempts(int(p("max_takeoff_attempts", 3).value))
        self.flight_seg: FlightSegment | None = None

        # ---- 비행 실행 설정 ----
        self.world = p("world", "base_map_h0.5").value
        self.model = p("model_name", "drobot").value
        self.style = p("flight_style", "animate").value
        self.dt = float(p("flight_dt", 0.05).value)
        # energy_params.yaml 과 같아야 하는 값들. 중복이라 시작할 때 대조한다.
        self.takeoff_time = float(p("takeoff_time", 5.0).value)
        self.landing_time = float(p("landing_time", 4.0).value)
        self.flight_speed = float(p("flight_speed", 0.5).value)
        # 비행 중 지상 컨트롤러를 묶어두는 비율 (%). 0 은 쓸 수 없다 —
        # Nav2 에서 speed_limit 0.0 은 NO_SPEED_LIMIT, 즉 '제한 해제' 다.
        self.flight_speed_pct = float(p("flight_speed_limit_pct", 1.0).value)
        self.speed_topic = p("speed_limit_topic", "/speed_limit").value
        # 비행 뒤 위치추정을 새 자리로 다시 잡는다.
        # 빌드 매니페스트의 C 완료 기준 "SLAM 재개" 에 해당한다.
        self.reset_loc = bool(p("reset_localization_after_flight", True).value)
        self.ekf_srv = p("ekf_set_pose_service", "/set_pose").value
        # 재설정은 계획 착륙점이 아니라 그때 /odom 측정 자세로 (landing_reset_pose 주석).
        # 측정이 계획 착륙점에서 이보다 멀면(실기체 바퀴 odom 등) 계획값을 쓴다.
        self.reset_meas_dist = float(p("reset_from_odom_max_dist", 0.5).value)
        self.odom_meas = None          # (x, y, yaw, 시각) — /odom 원본 측정
        # 비행 중 SLAM 정지 — 인터페이스 규약 ① 의 "비행 중 정지, 착륙 후 재보정"
        self.pause_slam = bool(p("pause_slam_during_flight", True).value)
        self.slam_srv = p("slam_pause_service",
                          "/slam_toolbox/pause_new_measurements").value

        # 변신 — 이륙 직전·착륙 직후 (flight_sequence.py)
        self.use_transform = bool(p("use_transform", True).value)
        # False(시뮬): 변신이 실패해도 경고하고 계속한다. 암이 마찰 때문에 목표각에
        #   늘 못 미쳐 transform_manager 가 매번 timeout 을 돌려주기 때문이다.
        # True(실물): 실패하면 뜨지 않는다. 착륙 뒤 복귀가 실패하면 지상 속도
        #   제한을 풀지 않는다 — 드론 형태로 바퀴 주행을 하지 않게.
        self.require_transform = bool(p("require_transform_success", False).value)
        self.transform_timeout = float(p("transform_timeout", 15.0).value)
        to_drone = p("transform_to_drone_service", "/transform_to_drone").value
        to_rover = p("transform_to_rover_service", "/transform_to_rover").value
        self.to_drone_cli = self.to_rover_cli = None
        if self.use_transform:
            self.to_drone_cli = self.create_client(Trigger, to_drone)
            self.to_rover_cli = self.create_client(Trigger, to_rover)

        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)

        self.create_subscription(ModeSwitchPlan, "/mode_switch_points",
                                 self._on_plan, LATCHED)
        # 물리 비행 백엔드가 읽는 최신 상태 (/odom 마다 갱신, 비행 중에도)
        self.latest_state: State | None = None
        self.create_subscription(Odometry, "/odom", self._on_odom, 20)
        # 비행 전력 실측(시뮬 로터) — energy_logger(air_source: rotor_sim) 가 낸다 (F-4).
        # 비행 구간 동안 적분해 계획 에너지와 나란히 찍는다.
        self.flight_j: float | None = None        # 진행 중인 비행의 누적 J (None = 안 잼)
        self.plan_flight_wh = float("nan")        # 마지막 계획의 total_flight_energy
        self.plan_n_pairs = 0
        self.flight_plan_wh = float("nan")        # 진행 중인 비행과 비교할 계획 에너지
        self._air_last: tuple[float, float] | None = None
        self.create_subscription(Float32, "/energy/air_power", self._on_air_power, 10)
        # 플래너의 실제 경로 — 비행을 이착륙점 직선이 아니라 공중 경로대로 하려고 (2026-11-29)
        self.last_plan_poses: list[tuple[float, float, float]] = []
        self.plan_path_seq = 0           # /plan 을 받은 횟수 — 이륙을 미룬 뒤 새 /plan 이 왔는지 본다
        # 이륙하려는데 /plan 에 이 비행의 공중 경로가 없으면 새 /plan 을 이만큼 기다린다 (s, 0 = 안 기다림).
        # 왜: 출발점이 곧 이륙점이면(drone_only) 계획(/mode_switch_points)을 받은 바로 다음 /odom 에서
        #   이륙한다. 플래너는 전환점을 경로보다 먼저 내므로, 그때 planner_server 가 같은 계획의 /plan 을
        #   아직 내지 않았을 수 있다. 그러면 벽을 돌아가는 공중 경로 대신 이착륙점 직선으로 날았다
        #   (2026-12-02 public_20261202 scn_wc_sc3_blocked drone_only r2 — 벽 쪽으로 밀려 옆 오차 0.6 m
        #   로 비행 중단, 목표 실패. 이번 배치들에서 직선 비행 4 회, 모두 drone_only).
        self.air_route_wait = float(p("air_route_wait", 2.0).value)
        self.pending_flight = None       # (이륙점, x0, y0, 미룰 때의 plan_path_seq, 마감 시각)
        self.create_subscription(NavPath, "/plan", self._on_plan_path, 10)
        # 인터페이스 규약 C -> C: energy_logger 가 내고 여기서 받는다
        self.create_subscription(BatteryState, "/battery_state",
                                 self._on_battery, 10)
        self.state_pub = self.create_publisher(String, "/mode_state", 10)
        # 비행 중 지상 컨트롤러 묶기. 목표를 취소하는 대신 속도 상한을 내린다 —
        # 취소하면 목표를 보낸 쪽(record_run)이 'canceled' 로 받아 실험이 끊긴다.
        self.speed_pub = self.create_publisher(SpeedLimit, self.speed_topic, 10)

        t = self.tracker
        self.get_logger().info(
            f"모드 관리자 시작 — 백엔드 {self.backend} · "
            f"도달반경 {t.arrival_radius} m · 정지판정 {t.velocity_threshold} m/s")
        # SLAM 정지 클라이언트
        self.slam_cli = None
        self.slam_param_cli = None
        self.slam_paused = False
        if self.pause_slam and SlamPause is not None:
            try:
                self.slam_cli = self.create_client(SlamPause, self.slam_srv)
                # 서비스를 가진 노드 = 이름에서 마지막 토막을 뗀 것 (/slam_toolbox)
                slam_node = self.slam_srv.rsplit("/", 1)[0] or "/slam_toolbox"
                self.slam_param_cli = AsyncParameterClient(self, slam_node)
            except Exception as e:
                self.get_logger().warn(f"SLAM 서비스 클라이언트 생성 실패 ({e})")

        # EKF 재설정 클라이언트. 없으면 경고만 하고 넘어간다.
        self.ekf_cli = None
        if self.reset_loc and SetPose is not None:
            try:
                self.ekf_cli = self.create_client(SetPose, self.ekf_srv)
            except Exception as e:
                self.get_logger().warn(f"EKF 서비스 클라이언트 생성 실패 ({e})")

        self._check_ssot()
        self._setup_backend()
        # 비행 스레드 결과를 메인 스레드에서 회수한다 (tracker 를 한 쪽에서만 건드리려고)
        self.create_timer(0.1, self._finish_flight)

    # ---------- SSOT ----------
    def _check_ssot(self):
        """energy_params.yaml 과 겹치는 값이 어긋나지 않았는지 본다.

        takeoff_time·landing_time·비행 속도는 B 의 비용 모델과 C 의 실행이
        같은 값을 써야 한다. 다르면 "계획은 5초로 계산했는데 실행은 8초"
        같은 상태가 조용히 생긴다. 패키지 가이드 06 절이 경고하는 바로 그것이라,
        고치지는 않고 어긋났다는 사실만 시끄럽게 알린다.
        """
        try:
            import yaml
            from ament_index_python.packages import get_package_share_directory
            f = (Path(get_package_share_directory("drobot_hybrid_planner"))
                 / "config" / "energy_params.yaml")
            ep = yaml.safe_load(open(f))["energy_model"]["ros__parameters"]
        except Exception as e:
            self.get_logger().info(f"energy_params 대조 건너뜀 ({type(e).__name__})")
            return

        for label, mine, theirs in (
                ("takeoff_time", self.takeoff_time, ep["mode_switch"]["takeoff_time"]),
                ("landing_time", self.landing_time, ep["mode_switch"]["landing_time"]),
                ("flight_speed", self.flight_speed, ep["air_mode"]["speed"])):
            if abs(float(mine) - float(theirs)) > 1e-6:
                self.get_logger().warn(
                    f"SSOT 불일치 {label}: 여기 {mine} vs energy_params {theirs} "
                    f"— 계획과 실행이 다른 값을 쓴다")

    # ---------- 백엔드 ----------
    def _setup_backend(self):
        """자세 전송 경로를 고르고 백엔드를 만든다."""
        if self.backend == "gz_multicopter":
            self._setup_physical_backend()
            return
        if self.backend not in ("sim", "gazebo"):
            self.be = make_backend(self.backend)
            self.get_logger().info(f"백엔드 {self.be.name} — 로봇을 움직이지 않는다")
            return

        srv = f"/world/{self.world}/set_pose"
        self.pose_cli = None
        if SetEntityPose is not None:
            try:
                self.pose_cli = self.create_client(SetEntityPose, srv)
                if not self.pose_cli.wait_for_service(timeout_sec=3.0):
                    self.pose_cli = None
            except Exception as e:
                # ROS 이름 규칙은 영숫자와 '_' 만 허용한다. 월드 이름에 '.' 이
                # 들어가면(base_map_h0.5) 서비스 경로를 만들 수 없다.
                # Gazebo 쪽은 '.' 을 허용하므로 CLI 로는 부를 수 있다.
                self.get_logger().warn(
                    f"서비스 이름 {srv} 를 쓸 수 없다 ({type(e).__name__}) — gz CLI 로 간다")
                self.pose_cli = None

        if self.pose_cli is not None:
            send, style = self._send_via_service, self.style
            self.get_logger().info(f"자세 전송: ROS 서비스 {srv}")
        else:
            # CLI 는 호출마다 프로세스를 띄운다. animate(20Hz)는 무리라
            # hop 으로 낮춘다 — 느린데 그대로 두면 비행이 늘어져 깨진다.
            send, style = cli_sender(self.world, self.model), "hop"
            self.get_logger().warn(
                f"ROS 서비스 {srv} 없음 — gz CLI 로 떨어진다. "
                f"style 을 {self.style} -> hop 으로 낮춘다. "
                f"(서비스를 쓰려면 ros_gz_bridge 에 set_pose 를 등록해야 하는데 "
                f"그 설정은 bringup 소유다)")

        self.be = make_backend(self.backend, send, style, self.dt)
        self.get_logger().info(
            f"백엔드 {self.be.name}:{style} — 월드 {self.world} · 모델 {self.model}")

    def _setup_physical_backend(self):
        """가상 로터 물리 비행 (FLIGHT_SIM_PLAN F-2). 자세를 쓰지 않고 속도 명령을 낸다.

        /drobot/cmd_vel  geometry_msgs/Twist — 몸체 프레임 속도 (gz MulticopterVelocityControl)
        /drobot/enable   std_msgs/Bool       — 모터 켜기/끄기
        둘 다 drobot_bringup/config/common/ros_gz_bridge.yaml 이 Gazebo 로 넘긴다.
        """
        p = self.declare_parameter
        cmd_topic = p("flight_cmd_topic", "/drobot/cmd_vel").value
        en_topic = p("flight_enable_topic", "/drobot/enable").value
        rate = float(p("flight_control_rate", 50.0).value)
        self.flight_cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.flight_en_pub = self.create_publisher(Bool, en_topic, 10)

        def send(c: Command):
            t = Twist()
            t.linear.x, t.linear.y, t.linear.z = c.vx, c.vy, c.vz
            t.angular.z = c.yaw_rate
            self.flight_cmd_pub.publish(t)

        def set_enable(on: bool):
            # 한 번만 보내면 브리지가 놓칠 수 있어 몇 번 보낸다 (Bool 은 상태라 중복이 무해하다)
            for _ in range(3):
                self.flight_en_pub.publish(Bool(data=bool(on)))
                time.sleep(0.02)

        self.be = make_backend(
            "gz_multicopter", send=send, get_state=self._flight_state,
            set_enable=set_enable, now=self._now, wall_sleep=time.sleep, rate_hz=rate)
        self.get_logger().info(
            f"백엔드 {self.be.name} — 가상 로터 물리 비행 · 명령 {cmd_topic} · "
            f"모터 {en_topic} · {rate:.0f} Hz")

    def _flight_state(self) -> State | None:
        """물리 비행 백엔드가 읽는 상태 (map 프레임).

        /odom 은 odom 프레임이다. map->odom 을 TF 로 얻어 2D 로 옮긴다 (비행 중에는 SLAM 을
        멈추므로 그 변환이 고정이다). TF 가 없으면 항등으로 본다 — slam:=false 시뮬에서는
        map->odom 이 항등이라 같다.
        """
        s = self.latest_state
        if s is None:
            return None
        try:
            tf = self.tf_buf.lookup_transform(self.map_frame, "odom", Time())
            tr, q = tf.transform.translation, tf.transform.rotation
            th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        except Exception:
            return s
        c, sn = math.cos(th), math.sin(th)
        return State(t=s.t, x=tr.x + c * s.x - sn * s.y, y=tr.y + sn * s.x + c * s.y,
                     z=s.z + tr.z, yaw=s.yaw + th,
                     vx=c * s.vx - sn * s.vy, vy=sn * s.vx + c * s.vy, vz=s.vz, tilt=s.tilt)

    def _send_via_service(self, p: Pose) -> bool:
        req = SetEntityPose.Request()
        req.entity.name = self.model
        req.entity.type = 2                      # ros_gz_interfaces: MODEL
        req.pose.position.x, req.pose.position.y, req.pose.position.z = p.x, p.y, p.z
        qz, qw = p.quat_zw
        req.pose.orientation.z, req.pose.orientation.w = qz, qw
        fut = self.pose_cli.call_async(req)
        # 비행 스레드에서 부르므로 여기서 spin 하면 안 된다.
        # 메인 스레드의 executor 가 돌려주길 기다린다.
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 1.0:
            time.sleep(0.002)
        if not fut.done():
            self.be.last_error = "서비스 응답 시간 초과"
            return False
        return bool(fut.result() and fut.result().success)

    # ---------- 계획 ----------
    def _on_plan(self, msg: ModeSwitchPlan):
        pts = [SwitchPoint(x=s.position.x, y=s.position.y,
                           switch_type=int(s.switch_type),
                           flight_altitude=s.flight_altitude,
                           energy_wh=s.estimated_energy_cost,
                           pair_id=int(s.pair_id))
               for s in msg.switch_points]

        if not self.tracker.set_plan(pts):
            self.get_logger().warn(
                f"비행 중({self.tracker.state})에 새 계획 {len(pts)}개 도착 "
                f"— 무시하고 현재 것을 유지한다")
            return

        self.get_logger().info(
            f"계획 수신 — 전환점 {len(pts)}개 · "
            f"예상 비행 에너지 {msg.total_flight_energy:.2f} Wh")
        # 비행 에너지 실측과 비교할 계획값 (F-4). 이착륙점의 estimated_energy_cost 는
        # 전환 비용만이고 순항은 total_flight_energy 에만 들어 있다 (hybrid_astar_planner.cpp).
        self.plan_flight_wh = float(msg.total_flight_energy)
        self.plan_n_pairs = len({p.pair_id for p in pts})
        # 수준마다 다른 줄에서 찍는다. rclpy 는 같은 줄(호출 위치)에서 수준을 바꿔 찍으면
        # ValueError('Logger severity cannot be changed between calls.') 를 낸다. 예전에는
        # 한 줄에서 log[level](...) 로 찍어, info 만 나오던 중 '1회 비행거리 초과' warn 이
        # 처음 나오는 순간 노드가 죽었다 (2026-11-20 4 회차, 돌아오는 목표에서).
        for level, text in self.tracker.validate():
            if level == "error":
                self.get_logger().error("  " + text)
            elif level == "warn":
                self.get_logger().warn("  " + text)
            else:
                self.get_logger().info("  " + text)

    def _on_battery(self, msg: BatteryState):
        """배터리 상태를 판정기에 넘긴다.

        present=False 로 오면 '모른다'로 들어간다. 0% 로 넣지 않는 이유는
        '방전'과 '측정 장비 없음'이 전혀 다른 상황이기 때문이다.
        """
        self.tracker.set_battery(msg.percentage, msg.present)
        if not msg.present and not self.warned_batt:
            self.get_logger().warn(
                "배터리 상태 미상 (INA226 없음) — "
                f"require_battery={self.tracker.require_battery}")
            self.warned_batt = True

    # ---------- 위치 ----------
    def _robot_xy(self, odom: Odometry) -> tuple[float, float]:
        """로봇 위치를 map 기준으로. TF 가 없으면 odom 으로 떨어진다.

        전환점은 map 좌표인데 /odom 은 odom 좌표다. 원래는 TF 로 변환해야
        맞다. 그런데 지금 저장소에는 map 프레임이 없어서(A 트랙 미완)
        조회가 실패한다. 그때는 odom 을 그대로 쓰되 한 번 경고한다.
        map→odom 이 항등에 가까운 초기에는 오차가 작지만 SLAM 이 보정을
        시작하면 어긋나므로, 조용히 넘어가면 안 된다.
        """
        try:
            tf = self.tf_buf.lookup_transform(
                self.map_frame, self.base_frame, Time(),
                timeout=Duration(seconds=0.05))
            return tf.transform.translation.x, tf.transform.translation.y
        except Exception:
            if not self.warned_tf:
                self.get_logger().warn(
                    f"TF {self.map_frame}→{self.base_frame} 없음 — /odom 좌표로 "
                    f"대체한다. (map 프레임 발행은 slam_toolbox = A 트랙 몫)")
                self.warned_tf = True
            return odom.pose.pose.position.x, odom.pose.pose.position.y

    def _on_plan_path(self, msg: NavPath):
        self.last_plan_poses = [(p.pose.position.x, p.pose.position.y, p.pose.position.z)
                                for p in msg.poses]
        self.plan_path_seq += 1
        if self.pending_flight is not None:
            self._resume_pending_flight()

    def _on_odom(self, msg: Odometry):
        self.state_pub.publish(String(data=self.tracker.state))

        # 자세를 쓸 때 방향을 보존하려고 현재 yaw 를 들고 있는다.
        # 안 그러면 비행 뒤 로봇이 엉뚱한 쪽을 보고 착륙해 Nav2 가 헤맨다.
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y ** 2 + q.z ** 2))
        self.latest_state = self._odom_state(msg)
        p0 = msg.pose.pose.position
        self.odom_meas = (p0.x, p0.y, self.yaw, self._now())

        # 공중 경로를 기다리며 미뤄 둔 이륙 (air_route_wait). 상태는 TAKING_OFF 라 Nav2 는 멈춰 있다.
        # 새 /plan 이 오지 않아도 마감이 지나면 여기서 이륙한다.
        if self.pending_flight is not None:
            self._resume_pending_flight()
            return

        # 비행 중에는 전환 판정을 멈춘다. 백엔드가 자세를 쓰고 있어서
        # 위치가 계속 바뀌고, 그걸 '도달' 로 잘못 읽으면 안 된다.
        if self.flight_seg is not None:
            return

        x, y = self._robot_xy(msg)
        v = msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        t = self.get_clock().now().nanoseconds * 1e-9

        ev = self.tracker.update(t, x, y, speed)
        if ev is None:
            return

        if ev.skipped:
            self.get_logger().warn(
                f"{ev.point.label}점에 닿았는데 상태가 {ev.state_from} 다 — 건너뛴다")
            return

        if ev.point.is_takeoff and not self.attempts.allowed(ev.point.x, ev.point.y):
            # 이미 포기한 자리다 (실패할 때 한 번 알렸다). update() 가 TAKING_OFF 로
            # 올린 상태를 되돌리고 조용히 넘어간다 — 안 그러면 20 Hz 로 로그가 쌓인다.
            self.tracker.state = GROUND
            return

        if ev.blocked is not None:
            # 전환점은 그대로 둔다. 배터리가 회복되거나(충전) 파라미터가
            # 바뀌면 다음 도달에서 다시 판정된다.
            self.get_logger().error(
                f"이륙 금지 ({ev.point.x:.2f}, {ev.point.y:.2f}) — {ev.blocked}")
            return

        if ev.stopping:
            # 아직 이륙하지 않는다. /mode_state 가 STOPPING 이 되면 Nav2 컨트롤러가
            # 0 속도를 낸다 (drobot_nav2_plugins). 멈추면 다음 update 가 TAKING_OFF 를 준다.
            self.get_logger().info(
                f"[{ev.index + 1}/{ev.total}] {ev.point.label}점 도달 "
                f"({ev.point.x:.2f}, {ev.point.y:.2f})  오차 {ev.error_m:.2f} m · "
                f"속도 {ev.speed:.3f} m/s — 정지 중")
            return

        if ev.state_from == STOPPING:
            if ev.stop_timed_out:
                self.get_logger().warn(
                    f"  {ev.stop_time:.1f} s 안에 서지 않았다 (속도 {ev.speed:.3f} m/s) — "
                    f"그대로 이륙한다. Nav2 컨트롤러가 ModeAwareController 인지 확인할 것")
            else:
                self.get_logger().info(
                    f"  정지 확인 ({ev.stop_time:.1f} s, 속도 {ev.speed:.3f} m/s) — "
                    f"실제 위치 ({ev.x:.2f}, {ev.y:.2f}), 이륙점과 {ev.error_m:.2f} m")
        else:
            self.get_logger().info(
                f"[{ev.index + 1}/{ev.total}] {ev.point.label}점 도달 "
                f"({ev.point.x:.2f}, {ev.point.y:.2f})  오차 {ev.error_m:.2f} m · "
                f"속도 {ev.speed:.3f} m/s · 정지함")

        if ev.point.is_takeoff:
            self._start_flight(ev.point, ev.x, ev.y)
        else:
            # 착륙점 도달은 비행이 이미 끝난 뒤에만 일어난다
            # (비행 구간 전체를 백엔드가 한 번에 수행하기 때문).
            after = self.tracker.complete(t)
            self.get_logger().info(f"  → {after}")

    def _on_air_power(self, msg: Float32):
        """비행 구간 동안만 전력을 적분한다 (사다리꼴, sim time)."""
        t, p = self._now(), float(msg.data)
        if self.flight_j is not None and self._air_last is not None:
            t0, p0 = self._air_last
            if 0.0 < t - t0 < 1.0:
                self.flight_j += 0.5 * (p0 + p) * (t - t0)
        self._air_last = (t, p)

    @staticmethod
    def _odom_state(msg: Odometry) -> State:
        """/odom -> State (odom 프레임). twist 는 몸체(child) 프레임이라 회전해서 넣는다."""
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        w, x, y, z = q.w, q.x, q.y, q.z
        # 쿼터니언 회전행렬 (몸체 -> odom)
        r00, r01, r02 = 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)
        r10, r11, r12 = 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)
        r20, r21, r22 = 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)
        yaw = math.atan2(r10, r00)
        tilt = math.acos(max(-1.0, min(1.0, r22)))      # 몸체 z 축과 연직의 각
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return State(t=t, x=p.x, y=p.y, z=p.z, yaw=yaw,
                     vx=r00 * v.x + r01 * v.y + r02 * v.z,
                     vy=r10 * v.x + r11 * v.y + r12 * v.z,
                     vz=r20 * v.x + r21 * v.y + r22 * v.z, tilt=tilt)

    def _limit_ground_speed(self, pct: float | None):
        """지상 컨트롤러 속도 상한을 건다. None 이면 해제.

        왜 목표 취소가 아닌가
            비행 중에도 controller_server 는 /cmd_vel 을 계속 낸다. 가만히
            두면 DiffDrive 가 로봇을 이륙점에서 밀어낸다. 그렇다고 목표를
            취소하면 목표를 보낸 쪽(record_run)이 canceled 를 받고 실험이
            거기서 끝나버린다. 속도 상한은 목표를 살려둔 채 로봇만 묶는다.

        왜 0 이 아니라 1% 인가
            Nav2 에서 speed_limit 0.0 은 NO_SPEED_LIMIT — '제한 없음' 이다
            (nav2_costmap_2d::NO_SPEED_LIMIT). 0 을 보내면 묶이는 게 아니라
            풀린다. 그래서 0 에 가까운 양수를 쓴다.
        """
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = True
        msg.speed_limit = 0.0 if pct is None else float(pct)
        self.speed_pub.publish(msg)
        self.get_logger().info(
            "  지상 속도 제한 해제" if pct is None
            else f"  지상 속도 {pct:.1f}% 로 제한 (비행 중)")

    # ---------- 비행 실행 ----------
    def _resume_pending_flight(self):
        """미뤄 둔 이륙을 시작한다 — 미룬 뒤 새 /plan 이 왔거나 기다릴 시간이 다했으면."""
        up, x0, y0, seq, deadline = self.pending_flight
        if self.plan_path_seq == seq and self._now() < deadline:
            return
        self.pending_flight = None
        self._start_flight(up, x0, y0, waited=True)

    def _start_flight(self, up: SwitchPoint, x0: float = math.nan, y0: float = math.nan,
                      waited: bool = False):
        """이륙점에서 짝 착륙점까지를 한 번에 수행한다.

        (x0, y0) 는 로봇이 실제로 멈춘 자리다. 비행은 거기서 시작한다 — 예전에는
        계획상의 이륙점에서 시작해, 0.35 m 떨어진 곳에 있던 로봇을 set_pose 가
        계획점으로 옮겨 놓았다 (실제 비행이면 생길 수 없는 점프).

        왜 한 번에 하나: 이륙과 착륙을 따로 돌리면 그 사이에 로봇이
        '공중에 있는데 Nav2 가 지상 주행을 명령하는' 상태가 생긴다.
        비행 구간 전체를 백엔드가 쥐고 있다가 지면에 내려놓는 편이 안전하다.
        """
        down = next((q for q in self.tracker.points
                     if q.pair_id == up.pair_id and not q.is_takeoff), None)
        if down is None:
            self.get_logger().error(
                f"  쌍 {up.pair_id} 의 착륙점이 없다 — 비행을 건너뛴다")
            self.tracker.complete(self._now())
            return

        if math.isnan(x0) or math.isnan(y0):
            x0, y0 = up.x, up.y
        # 플래너의 공중 경로를 따른다. 못 찾으면 예전처럼 직선 (air_route_from_path 주석)
        waypoints, landing_yaw = air_route_from_path(
            self.last_plan_poses, (up.x, up.y), (down.x, down.y))
        if not waypoints and not waited and self.air_route_wait > 0.0:
            # 이 계획의 /plan 이 아직 안 왔을 수 있다 (air_route_wait 주석). 직선으로 날기 전에 기다린다.
            self.pending_flight = (up, x0, y0, self.plan_path_seq, self._now() + self.air_route_wait)
            self.get_logger().info(
                f"  /plan 에 이 비행의 공중 경로가 아직 없다 — 새 /plan 을 최대 "
                f"{self.air_route_wait:.1f} s 기다린다")
            return
        found = bool(waypoints)
        if found:
            # 선 자리에서 경로에 비스듬히 합류한다 — 계획 이륙점으로 옆걸음하지 않게 (join_route 주석)
            waypoints = join_route(waypoints, (x0, y0))
        seg = FlightSegment(
            x0=x0, y0=y0, x1=down.x, y1=down.y,
            altitude=up.flight_altitude, yaw=self.yaw,
            takeoff_time=self.takeoff_time, landing_time=self.landing_time,
            speed=self.flight_speed,
            waypoints=waypoints, landing_yaw=landing_yaw)
        if found:
            self.get_logger().info(
                f"  공중 경로 {len(waypoints)} 점을 따라 {seg.distance:.2f} m"
                + ("" if landing_yaw is None else
                   f", 착륙 방향 {math.degrees(landing_yaw):.0f}°"))
        else:
            self.get_logger().warn(
                "  /plan 에서 이 비행의 공중 경로를 못 찾았다 — 이착륙점을 직선으로 잇는다"
                + (" (새 /plan 을 기다린 뒤)" if waited else ""))
        if seg.distance > self.tracker.max_flight_distance + 1e-6:
            self.get_logger().warn(
                f"  실제 비행 거리 {seg.distance:.2f} m — 1 회 비행 한계 "
                f"{self.tracker.max_flight_distance} m 를 넘는다")
        self.flight_seg = seg
        self.flight_up = up
        self.flight_result = None
        self.flight_j = 0.0                       # 비행 에너지 적분 시작 (변신 포함)
        # 쌍이 하나인 계획이면 total_flight_energy 가 곧 이 구간의 계획 에너지다.
        # 여럿이면 구간별 순항 에너지가 메시지에 없어 비교하지 않는다.
        self.flight_plan_wh = self.plan_flight_wh if self.plan_n_pairs == 1 else float("nan")
        self._limit_ground_speed(self.flight_speed_pct)
        # 스캔이 점프하기 전에 멈춰야 한다 (위 함수 주석 참고)
        if self.pause_slam:
            self._set_slam_paused(True)

        # 백엔드는 구간 길이만큼(여기선 약 15초) 잠든다.
        # 콜백에서 그냥 부르면 노드 전체가 멈추므로 스레드로 뺀다.
        threading.Thread(target=self._run_flight, args=(seg,), daemon=True).start()

    def _run_flight(self, seg: FlightSegment):
        r = run_segment(
            to_drone=lambda: self._call_transform(self.to_drone_cli, "드론"),
            fly=lambda: self._fly(seg),
            to_rover=lambda: self._call_transform(self.to_rover_cli, "로버"),
            require_transform=self.require_transform)
        for w in r.warnings:
            self.get_logger().warn(f"  {w}")
        if not r.flew:
            self.get_logger().error("  변신 실패 — 이륙하지 않는다")
        self.get_logger().info(f"  구간 순서: {' → '.join(r.steps)}")
        # rover_ready 를 먼저 채운다. 메인 스레드는 flight_result 를 보고 회수한다.
        self.flight_rover_ready = r.rover_ready
        self.flight_result = r.ok

    def _fly(self, seg: FlightSegment) -> bool:
        try:
            return self.be.execute(seg, self.get_logger(), time.sleep)
        except Exception as e:                      # 스레드에서 죽으면 조용히 멈춘다
            self.get_logger().error(f"  비행 중 예외 — {type(e).__name__}: {e}")
            return False

    def _call_transform(self, cli, label: str) -> tuple[bool, str]:
        """변신 서비스를 부르고 끝날 때까지 기다린다 (비행 스레드에서 부른다).

        응답 콜백은 메인 스레드의 rclpy.spin 이 처리하므로 여기서 기다려도
        노드가 멈추지 않는다.
        """
        if cli is None:
            return True, "변신 꺼짐 (use_transform: false)"
        if not cli.wait_for_service(timeout_sec=2.0):
            return False, f"{cli.srv_name} 서비스가 없다 — transform_manager 를 띄웠나"
        self.get_logger().info(f"  {label} 변신 요청 ({cli.srv_name})")
        fut = cli.call_async(Trigger.Request())
        deadline = time.monotonic() + self.transform_timeout
        while not fut.done():
            if time.monotonic() > deadline:
                return False, f"{cli.srv_name} 응답 없음 ({self.transform_timeout:.0f} s)"
            time.sleep(0.05)
        res = fut.result()
        if res is None:
            return False, f"{cli.srv_name} 호출 실패"
        return res.success, res.message

    def _finish_flight(self):
        """비행 스레드 결과를 메인 스레드에서 회수한다.

        tracker 를 스레드 두 곳에서 건드리지 않으려고 이렇게 나눴다.
        """
        if self.flight_seg is None or self.flight_result is None:
            return
        ok, seg = self.flight_result, self.flight_seg
        self.flight_seg = None
        self.flight_result = None
        self._log_flight_energy(seg)

        # 성공이든 실패든 되돌린다. 안 풀면 로봇이 영영 1% 속도로 기어다니거나
        # SLAM 이 멈춘 채로 남아, 원인을 찾기 어려운 상태가 된다.
        # 예외 하나: 변신을 필수로 둔 설정(실물)에서 로버로 못 돌아왔으면 묶어 둔다.
        #   드론 형태로 바퀴 주행을 하는 것보다 멈춰 있는 편이 낫다.
        if self.require_transform and not self.flight_rover_ready:
            self.get_logger().error(
                "  로버 형태로 돌아오지 못했다 — 지상 속도 제한을 유지한다 (수동 확인 필요)")
        else:
            self._limit_ground_speed(None)
        if not ok and self.pause_slam and self.slam_paused:
            self._set_slam_paused(False)

        if not ok:
            # 실패를 성공으로 넘기지 않는다. 전환점을 그대로 두면
            # 로봇이 다시 그 자리에 올 때 재시도한다.
            up = self.flight_up
            n = self.attempts.failed(up.x, up.y) if up is not None else 0
            lim = self.attempts.limit
            if lim > 0 and n >= lim:
                self.get_logger().error(
                    f"  같은 이륙 자리에서 {n} 번 실패 — 여기서는 더 시도하지 않는다 "
                    f"(노드를 다시 띄우면 초기화된다)")
            else:
                self.get_logger().error(
                    f"  비행 실패 ({n}/{lim if lim > 0 else '∞'}) — 상태를 GROUND 로 되돌린다")
            self.tracker.state = GROUND
            return

        # TAKING_OFF -> FLYING 까지만 넘긴다.
        # 착륙은 다음 /odom 에서 '착륙점 도달' 로 정상 판정된다 — 백엔드가
        # 로봇을 이미 그 자리에 놓았기 때문이다. 여기서 억지로 GROUND 까지
        # 밀면 도달 판정을 건너뛰어, 실제 위치와 상태가 어긋나도 모르게 된다.
        after = self.tracker.complete(self._now())
        self.get_logger().info(
            f"  비행 완료 → {after}  "
            f"({seg.x1:.2f}, {seg.y1:.2f}) · {seg.total_time:.1f} s")

        # 순서가 중요하다.
        #   1) EKF 를 착륙 지점으로 다시 맞춘다 (odom->base_footprint)
        #   2) 그다음 SLAM 을 재개한다 — 고쳐진 자세에서 다시 매칭하게
        # 반대로 하면 SLAM 이 옛 자세 기준으로 스캔을 받아 더 틀어진다.
        # 물리 비행(gz_multicopter)도 같은 길이다 — 측정 자세가 곧 실제로 날아온 자리라
        # 재설정해도 그대로다. 운동학 재생(sim)·실기체는 landing_reset_pose 가 고른다.
        if self.reset_loc:
            meas = None
            if self.odom_meas is not None and self._now() - self.odom_meas[3] <= 0.5:
                meas = self.odom_meas[:3]
            rx, ry, ryaw, src = landing_reset_pose(
                (seg.x1, seg.y1), seg.final_yaw, meas, self.reset_meas_dist)
            dyaw = math.atan2(math.sin(ryaw - seg.final_yaw), math.cos(ryaw - seg.final_yaw))
            self.get_logger().info(
                f"  위치추정 재설정 자세: {src} ({rx:.2f}, {ry:.2f}, {math.degrees(ryaw):.1f}°) "
                f"· 계획 방향과 {math.degrees(dyaw):+.1f}°")
            self._reset_localization(rx, ry, ryaw)
        if self.pause_slam:
            self._set_slam_paused(False)

    def _log_flight_energy(self, seg: FlightSegment):
        """비행 한 구간의 실측(시뮬 로터) 에너지를 계획값과 나란히 찍는다."""
        j, self.flight_j = self.flight_j, None
        if j is None:
            return
        planned = self.flight_plan_wh
        switch_wh = self.tracker.pair_energy_wh(self.flight_up) if self.flight_up else float("nan")
        if self._air_last is None:
            self.get_logger().info(
                "  비행 에너지 — /energy/air_power 가 없다 (energy_logger 를 air_source: rotor_sim 으로)")
            return
        wh = j / 3600.0
        if planned == planned and planned > 1e-9:          # NaN 이 아니면
            cmp = (f"계획(에너지 모델, 순항+이착륙) {planned:.2f} Wh · 실측/계획 {wh / planned:.2f}배 "
                   f"(그중 이착륙 전환 {switch_wh:.2f} Wh)")
        else:
            cmp = (f"계획 비교 안 함 — 비행 쌍이 여럿이라 이 구간의 순항 에너지가 계획 메시지에 없다 "
                   f"(이착륙 전환 {switch_wh:.2f} Wh)")
        self.get_logger().info(f"  비행 에너지 실측(시뮬 로터) {wh:.2f} Wh · {cmp}")

    def _set_slam_paused(self, want: bool):
        """SLAM 의 새 스캔 처리를 멈추거나 재개한다.

        왜 필요한가 — 실측으로 확인한 것
            set_pose 로 로봇을 2.3 m 옮기면 라이다 스캔이 그만큼 점프한다.
            slam_toolbox 는 그걸 매칭하지 못하고 갱신을 멈추는데, 그 뒤로도
            map->odom 을 '옛 타임스탬프 그대로' 계속 재발행한다. 그러면 TF 가
                TF_OLD_DATA ignoring data from the past for frame odom at time 31.8
            로 거부하고, Nav2 전체가 변환을 못 얻어 목표를 포기한다.

            인터페이스 규약 ① 이 map->odom 에 "비행 중 정지, 착륙 후 재보정"
            이라고 적어둔 게 이 상황이다.

        pause_new_measurements 는 토글이고, 응답의 status 는 상태가 아니라 늘 true 다
        (slam_toolbox 소스: resp->status = true). 그래서 status 로 판단하면 안 된다 —
        2026-11-20 4 회차에서 '재개' 가 status true 를 '아직 정지' 로 읽고 다시 부르기를
        끝없이 되풀이해 (launch 로그 "Toggled to" 77 만 줄) 첫 착륙 뒤 SLAM 이 반쯤만
        스캔을 받았고 map->odom 이 1.37 m 틀어졌다.

        대신 slam_toolbox 가 토글할 때마다 적어 두는 파라미터 paused_new_measurements 를
        먼저 읽고, 원하는 상태와 다를 때만 정확히 한 번 토글한다. 다시 부르는 고리가
        없으므로 핑퐁이 생길 수 없다. 파라미터를 못 읽으면 여기서 기억한 상태를 믿는다.
        """
        if self.slam_cli is None or not self.slam_cli.service_is_ready():
            if want:
                self.get_logger().warn(
                    "  SLAM 을 멈추지 못했다 — 비행 뒤 map->odom 이 옛 시각에 "
                    "고정돼 Nav2 가 TF 를 못 얻을 수 있다")
            return

        def toggled(fut):
            try:
                fut.result()
            except Exception as e:
                self.get_logger().warn(f"  SLAM 정지/재개 실패 — {type(e).__name__}: {e}")
                return
            self.slam_paused = want
            self.get_logger().info(f"  SLAM {'정지' if want else '재개'}")

        def decide(current):
            if current == want:
                self.slam_paused = want
                self.get_logger().info(
                    f"  SLAM 이미 {'정지' if want else '재개'} 상태 — 토글하지 않는다")
                return
            self.slam_cli.call_async(SlamPause.Request()).add_done_callback(toggled)

        def got_param(fut):
            current = self.slam_paused
            try:
                v = fut.result().values[0]
                if v.type == ParameterType.PARAMETER_BOOL:
                    current = v.bool_value
            except Exception:
                pass   # 못 읽으면 기억한 상태로
            decide(current)

        pc = self.slam_param_cli
        if pc is not None and pc.services_are_ready():
            pc.get_parameters(["paused_new_measurements"]).add_done_callback(got_param)
        else:
            decide(self.slam_paused)

    def _reset_localization(self, x: float, y: float, yaw: float):
        """비행 뒤 위치추정을 착륙 지점으로 다시 잡는다.

        왜 필요한가 — 실제로 겪은 것
            set_pose 로 로봇을 옮기면 Gazebo 모델은 새 자리로 가는데,
            EKF 는 따라오지 못한다. 순간이동은 IMU 에 아무 가속도도 남기지
            않아서, EKF 입장에서는 말이 안 되는 점프로 보이기 때문이다.
            그 결과 TF 가 옛 자리를 가리키고(RViz 에서 로봇이 벽에 박힌 채로
            보인다), Nav2 는 로봇이 아직 거기 있다고 믿고 계속 몰아붙이다
            목표를 포기한다.

            빌드 매니페스트의 C 완료 기준 "SLAM 재개" 가 이 단계다.

        한계
            EKF 만 다시 잡는다. slam_toolbox 의 map->odom 은 그대로라
            지도 기준 위치에 오차가 남을 수 있다. 실물(PX4)에서는 비행 중
            SLAM 을 멈췄다가 착륙 후 재보정하는 게 규약(인터페이스 규약 ①)
            이므로, 그때 같이 처리해야 한다.
        """
        if self.ekf_cli is None:
            self.get_logger().warn(
                "  위치추정을 다시 잡지 못했다 — robot_localization 서비스 없음. "
                "TF 가 옛 자리를 가리켜 Nav2 가 헤맬 수 있다")
            return
        if not self.ekf_cli.service_is_ready():
            self.get_logger().warn(
                f"  {self.ekf_srv} 가 아직 안 떴다 — 위치추정 재설정 생략")
            return

        req = SetPose.Request()
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        # 공분산 대각만 채운다. 착륙 지점은 계획이 지정한 좌표라
        # 꽤 믿을 만하지만, 운동학 재생이라 완전히 확신하지는 않는다.
        for i, v in ((0, 0.05), (7, 0.05), (35, 0.05)):   # x, y, yaw
            msg.pose.covariance[i] = v
        req.pose = msg

        # 응답을 여기서 기다리면 안 된다.
        # 이 함수는 메인 스레드 타이머에서 불리는데, 거기서 막으면
        # 응답을 처리할 executor 자체가 멈춰 영원히 안 온다.
        # (처음에 그렇게 짜서 "응답 없음" 이 떴다. 서비스는 멀쩡했다.)
        fut = self.ekf_cli.call_async(req)
        fut.add_done_callback(
            lambda f, px=x, py=y: self._on_reset_done(f, px, py))
        self.get_logger().info(f"  위치추정 재설정 요청 → ({x:.2f}, {y:.2f})")

    def _on_reset_done(self, fut, x: float, y: float):
        try:
            fut.result()
            self.get_logger().info(f"  위치추정 재설정 완료 ({x:.2f}, {y:.2f})")
        except Exception as e:
            self.get_logger().warn(f"  위치추정 재설정 실패 — {type(e).__name__}: {e}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 전환점을 못 잡았으면 왜 못 잡았는지 숫자로 남긴다.
        # "도달반경이 작아서" 인지 "로봇이 거기까지 못 가서" 인지 갈린다.
        t = node.tracker
        if t.points and not t.done:
            node.get_logger().warn(
                f"미처리 전환점 {t.remaining}개 — 다음 지점까지 최소 접근 "
                f"{t.closest:.2f} m (도달반경 {t.arrival_radius} m)")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
