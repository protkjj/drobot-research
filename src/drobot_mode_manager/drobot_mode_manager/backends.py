"""이착륙을 실제로 수행하는 쪽 — "어떻게 띄울지".

"언제 띄울지" 는 switch_tracker, "언제 어디에 있을지" 는 flight_profile,
"실제로 옮기기" 가 여기다. 셋을 나눈 이유는 전환이 실패했을 때
어디가 틀렸는지 갈라내기 위해서다.

왜 set_pose 인가 — 대안을 다 못 쓴다
    시뮬 로봇은 Gazebo DiffDrive 지상 차량이다. 멀티콥터 물리도 PX4 SITL 도
    없고(px4_msgs 서브모듈도 체크아웃 안 됨), /cmd_vel 로는 뜰 방법이 없다.
    남는 건 모델 자세를 직접 쓰는 것뿐이다.

    ★ 이것은 비행 시뮬레이션이 아니다 ★
    추력도 자세 제어도 없이 로봇을 그 자리에 놓는 운동학 재생이다.
    보고서에 "비행을 시뮬레이션했다" 고 쓰면 안 된다.
    "계획된 비행 구간을 실행한 것으로 간주하고 로봇을 이동시켰다" 가 맞다.
    에너지 수치는 여기서 나오지 않고 energy_params 모델에서 나온다.

두 가지 방식
    animate  프로파일을 따라 dt 마다 자세를 다시 박는다. 기본값.
    hop      이륙 대기 -> 착륙점으로 한 번 -> 착륙 대기. 자세를 2번만 쓴다.

    animate 를 기본으로 둔 이유는 보기 좋아서가 아니다. hop 으로 가만히
    기다리는 동안 Nav2 컨트롤러가 /cmd_vel 을 계속 내보내서 DiffDrive 가
    로봇을 이륙점에서 밀어낸다. 매 스텝 자세를 다시 쓰면 그게 덮인다.
    hop 은 전송이 느릴 때(CLI) 쓰는 대비책이다.

전송은 주입받는다
    set_pose 를 어떻게 보내는지는 이 파일이 모른다. 호출자가 함수를 넘긴다.
        ROS 서비스  ros_gz_interfaces/srv/SetEntityPose (빠름, 기본)
        gz CLI      subprocess 로 gz service 호출 (느림, 대비책)
    이렇게 둔 이유: 20Hz 로 자세를 쓰려면 프로세스를 띄우면 안 되는데,
    ROS 서비스를 쓰려면 bridge 설정이 필요하고 그건 bringup(공동)이다.
    둘 중 되는 쪽을 골라 쓸 수 있어야 한다. 테스트에서는 가짜를 넣는다.
"""
from __future__ import annotations

import math
import shutil
import subprocess
from pathlib import Path

from drobot_mode_manager.flight_controller import (
    Command, DONE, FlightController, Gains, Limits)
from drobot_mode_manager.flight_profile import FlightSegment, Pose, pose_at, sample

GZ_BIN = "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"


class Backend:
    """공통 인터페이스. execute() 가 True 면 전환이 끝난 것으로 본다."""

    name = "base"

    def execute(self, seg: FlightSegment, log, sleep) -> bool:
        raise NotImplementedError


class NullBackend(Backend):
    """아무것도 하지 않는다 — 단계 1 의 동작.

    전환 지점 판정만 보고 싶을 때 쓴다. 로봇은 제자리에 있고,
    상태만 GROUND -> FLYING -> GROUND 로 넘어간다.
    """

    name = "null"

    def execute(self, seg: FlightSegment, log, sleep) -> bool:
        log.info(f"  [null] 실제로 움직이지 않음 "
                 f"(고도 {seg.altitude:.2f} m · 거리 {seg.distance:.2f} m · "
                 f"{seg.total_time:.1f} s 상당)")
        return True


class GazeboBackend(Backend):
    """Gazebo 모델 자세를 직접 써서 옮긴다.

    send: Callable[[Pose], bool]  — 자세 하나를 실제로 보내는 함수.
          True 를 돌려주면 성공으로 본다. 호출자가 넘긴다.
    """

    name = "gazebo"

    def __init__(self, send, style: str = "animate", dt: float = 0.05):
        self.send = send
        self.style = style
        self.dt = dt
        self.last_error = ""

    def execute(self, seg: FlightSegment, log, sleep) -> bool:
        log.info(f"  [gazebo:{self.style}] 고도 {seg.altitude:.2f} m · "
                 f"거리 {seg.distance:.2f} m · {seg.total_time:.1f} s")

        if self.style == "hop":
            # 비행 시간만큼 이륙점에 그대로 두고, 끝에 한 번만 착륙점으로 옮긴다.
            #
            # 왜 중간에 공중으로 올리지 않나 — 실측으로 확인한 것
            #   예전에는 이륙 대기 뒤 로봇을 공중(z=0.8)으로 옮기고 순항
            #   시간만큼 거기 뒀다. 그러면 Nav2 가 "로봇이 지도 밖 허공에
            #   있다" 는 상태로 돌아간다. 0.3초 만에 이렇게 죽었다:
            #     controller: Could not find a legal trajectory: No valid
            #                 trajectories out of 819!
            #     behavior:   Running backup -> Pose Goes Off Grid -> backup failed
            #     bt:         Goal failed
            #     local_costmap: Sensor origin at (2.13, 1.42) is out of map
            #                    bounds (0.15, 2.10) to (4.12, 6.08)
            #   costmap 창은 새 위치를 따라갔는데 센서 원점은 옛 위치라
            #   내부 상태가 모순이 된 것이다.
            #
            #   자세를 한 번만 바꾸면 그 모순 구간이 사라진다. 그 직후
            #   호출자가 EKF 를 다시 맞추고 SLAM 을 재개한다.
            #   보기에는 순간이동이지만, 소요 시간과 도착 위치라는
            #   '실험에 쓰는 값' 은 같다. animate 는 연속으로 옮긴다.
            sleep(seg.total_time)
            if not self._put(pose_at(seg, seg.total_time), log):
                return False
            return True

        poses = sample(seg, self.dt)
        for i, p in enumerate(poses):
            if not self._put(p, log, i + 1, len(poses)):
                return False
            sleep(self.dt)
        return True

    def _put(self, p: Pose, log, i: int = 0, n: int = 0) -> bool:
        if self.send(p):
            return True
        where = f" ({i}/{n})" if n else ""
        log.error(f"  자세 전송 실패{where} — {self.last_error or '응답 없음'}")
        return False


class GzMulticopterBackend(Backend):
    """가상 로터로 실제로 난다 — 물리 비행 (documents/FLIGHT_SIM_PLAN.md F-2).

    운동학 재생(GazeboBackend)과 달리 로봇 자세를 쓰지 않는다. 추력은 Gazebo 의
    MulticopterMotorModel 이, 자세·속도는 MulticopterVelocityControl 이 맡고,
    여기서는 flight_controller 로 위치를 붙잡아 속도 명령을 낸다.

    입출력은 주입받는다 (GazeboBackend 의 send 와 같은 원칙 — 테스트에서는 가짜)
        get_state()      -> State | None   최신 상태 (map 프레임, sim time)
        send(Command)                      /drobot/cmd_vel (몸체 프레임 속도)
        set_enable(bool)                   /drobot/enable
        now()            -> float          sim time [s]
        wall_sleep(s)                      실제로 잠깐 쉬는 함수 (time.sleep)

    시간은 sim time 으로 잰다. execute() 가 받는 sleep(벽시계)을 쓰면 RTF < 1 일 때
    제어 주기와 단계 시간이 어긋난다.
    """

    name = "gz_multicopter"
    physical = True        # 자세를 실제로 날아서 바꾼다 — 착륙 뒤 위치추정 재설정이 필요 없다

    def __init__(self, get_state, send, set_enable, now, wall_sleep,
                 rate_hz: float = 50.0, gains: Gains | None = None,
                 limits: Limits | None = None, state_timeout: float = 1.0):
        self.get_state = get_state
        self.send = send
        self.set_enable = set_enable
        self.now = now
        self.wall_sleep = wall_sleep
        self.period = 1.0 / rate_hz
        self.gains = gains
        self.limits = limits
        self.state_timeout = state_timeout      # s (sim) — 상태가 이만큼 안 오면 잃은 것으로 본다
        self.last: FlightController | None = None   # 마지막 비행 (기록·테스트용)

    def _wait_until(self, t_target: float, wall_cap: float = 2.0) -> bool:
        """sim time 이 t_target 이 될 때까지 기다린다. 시뮬이 멈춰 있으면 False."""
        waited = 0.0
        while self.now() < t_target:
            self.wall_sleep(0.002)
            waited += 0.002
            if waited > wall_cap:
                return False
        return True

    def execute(self, seg: FlightSegment, log, sleep) -> bool:
        s0 = self.get_state()
        if s0 is None:
            log.error("  [gz_multicopter] 상태(/odom)가 없다 — 뜨지 않는다")
            return False
        ctrl = FlightController(seg, s0, self.gains, self.limits)
        self.last = ctrl
        log.info(f"  [gz_multicopter] ({seg.x0:.2f}, {seg.y0:.2f}) -> ({seg.x1:.2f}, {seg.y1:.2f}) · "
                 f"고도 {seg.altitude:.2f} m (출발 z {s0.z:+.2f}) · 경유점 {len(seg.waypoints)} · "
                 f"계획 {seg.total_time:.1f} s")
        self.set_enable(True)
        noted = 0
        t_next = self.now()
        last_stamp, lost_since = s0.t, None
        while True:
            s = self.get_state()
            if s is None or s.t <= last_stamp:
                # 새 상태가 안 왔다. 잠깐은 기다리고, 오래면 잃은 것으로 본다.
                lost_since = self.now() if lost_since is None else lost_since
                if self.now() - lost_since > self.state_timeout:
                    return self._blind_land(seg, ctrl, log)
                if not self._wait_until(self.now() + self.period):
                    return self._blind_land(seg, ctrl, log, why="시뮬 시간이 멈췄다")
                continue
            lost_since, last_stamp = None, s.t

            cmd = ctrl.step(s)
            for line in ctrl.notes[noted:]:
                log.info(f"  [gz_multicopter] {line}")
            noted = len(ctrl.notes)

            if not cmd.enable:                      # 착지 확인 — 이제 꺼도 된다
                self.send(Command(enable=False))
                self.set_enable(False)
                break
            self.send(cmd)
            t_next += self.period
            if not self._wait_until(t_next):
                return self._blind_land(seg, ctrl, log, why="시뮬 시간이 멈췄다")

        if ctrl.phase == DONE:
            e = math.hypot(seg.x1 - s.x, seg.y1 - s.y)
            log.info(f"  [gz_multicopter] 착지 ({s.x:.2f}, {s.y:.2f}) · 착륙점과 {e:.2f} m · "
                     f"순항 최대 오차 {ctrl.max_err:.2f} m (옆 {ctrl.max_cross:.2f} m @ t={ctrl.max_cross_at[0]:.1f} s, "
                     f"뒤처짐 {ctrl.max_along:.2f} m) · {s.t - ctrl.t0:.1f} s")
            return True
        log.error(f"  [gz_multicopter] 중단하고 그 자리에 내렸다 — {ctrl.reason}")
        return False

    def _blind_land(self, seg, ctrl, log, why: str = "상태(/odom)를 잃었다") -> bool:
        """상태 없이 내린다 — 천천히 내려가는 명령을 충분히 보낸 뒤 끈다."""
        log.error(f"  [gz_multicopter] {why} — 제자리 하강 후 모터를 끈다")
        lim = ctrl.lim
        t_down = (seg.altitude - ctrl.z0) / lim.descend_slow + 3.0
        t_end = self.now() + t_down
        waited = 0.0
        while self.now() < t_end and waited < t_down * 3:
            self.send(Command(vz=-lim.descend_slow))
            self.wall_sleep(self.period)
            waited += self.period
        self.send(Command(enable=False))
        self.set_enable(False)
        return False


def cli_sender(world: str, model: str = "drobot", gz_bin: str = GZ_BIN,
               timeout_ms: int = 2000):
    """gz service CLI 로 자세를 보내는 함수를 만든다 (대비책).

    프로세스를 매번 띄우므로 animate(20Hz)에는 못 쓴다. hop 전용이다.
    """
    bin_ = gz_bin if Path(gz_bin).exists() else (shutil.which("gz") or "gz")

    def send(p: Pose) -> bool:
        qz, qw = p.quat_zw
        req = (f'name: "{model}", '
               f'position: {{x: {p.x:.4f}, y: {p.y:.4f}, z: {p.z:.4f}}}, '
               f'orientation: {{x: 0, y: 0, z: {qz:.6f}, w: {qw:.6f}}}')
        cmd = [bin_, "service", "-s", f"/world/{world}/set_pose",
               "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
               "--timeout", str(timeout_ms), "--req", req]
        try:
            r = subprocess.run(cmd, capture_output=True, text=True,
                               timeout=timeout_ms / 1000.0 + 2.0)
        except (subprocess.TimeoutExpired, FileNotFoundError):
            return False
        return "true" in (r.stdout or "").lower()

    return send


class Px4Backend(Backend):
    """Phase 2 실물. 아직 비어 있다.

    px4_msgs · px4-ros2-interface-lib 서브모듈이 체크아웃되지 않았고
    시뮬에도 PX4 SITL 이 없다. 여기를 채우는 것이 실물 단계의 일이다.
    """

    name = "px4"

    def execute(self, seg: FlightSegment, log, sleep) -> bool:
        log.error("  [px4] 미구현 — px4_msgs 서브모듈과 SITL 이 필요하다")
        return False


def make_backend(name: str, send=None, style: str = "animate",
                 dt: float = 0.05, **io) -> Backend:
    """name: sim|gazebo -> Gazebo(운동학 재생), gz_multicopter -> 물리 비행,
    px4 -> PX4(미구현), 그 외 -> 아무것도 안 함.

    gz_multicopter 는 io 로 get_state·send·set_enable·now·wall_sleep 를 받는다.
    """
    if name == "gz_multicopter":
        return GzMulticopterBackend(send=send, **io)
    if name in ("sim", "gazebo"):
        if send is None:
            raise ValueError("gazebo 백엔드에는 자세 전송 함수가 필요하다")
        return GazeboBackend(send, style, dt)
    if name == "px4":
        return Px4Backend()
    return NullBackend()
