"""SpaceMouse 두 대로 RB-Y1 양팔 관절 목표를 만드는 LeRobot teleoperator. 로봇 명령은 공식 로봇 플러그인(rby1)이 보낸다.

    lerobot-teleoperate --robot.type=rby1 --robot.address=127.0.0.1:50051 --robot.use_gripper=false \
        --robot.move_to_ready_on_connect=false --robot.joint_min_time=0.1 --robot.joint_startup_ramp_duration=0 \
        --robot.joint_position_cutoff_frequency=50 --teleop.type=rby1_3d_mouse --teleop.address=127.0.0.1:50051

connect()에서 로봇을 settings.yaml의 레디자세로 옮긴 뒤로는 읽기 전용이다. get_action()마다 지난 호출 뒤 흐른 시간만큼
관절 IK를 10 ms 단위로 풀고(main.py와 같은 계산), 관절 .pos [rad]와 그리퍼 .pos(1 열림, 0 닫힘)를 낸다.
미러링·트래킹·정렬 키와 모니터 창은 이 경로에서 쓰지 않는다.
"""

import time

import numpy as np
from lerobot.teleoperators.teleoperator import Teleoperator

from . import settings
from .config_rby1_3d_mouse import Rby13DMouseConfig, Rby13DMouseReplayConfig
from .config_spacemouse4rby1 import SpaceMouse4Rby1Config
from .events import EventBus, LogMessage
from .main import RunLog, print_log_messages
from .replay import SCENARIOS, SIMULATOR_ADDRESSES, ReplayInput, action_for, twist_at
from .robot import MAX_DT_S, SIDES, Rby1Controller
from .spacemouse4rby1 import SpaceMouse4Rby1

# 첫 get_action에서 실제 팔 관절이 레디자세(연결 때 옮긴 자세)에서 이보다 벗어나 있으면 멈춘다.
READY_TOLERANCE_RAD = np.radians(2.0)


class Rby13DMouse(Teleoperator):
    config_class = Rby13DMouseConfig
    name = "rby1_3d_mouse"

    def __init__(self, config):
        super().__init__(config)
        self.config = config
        self.events = EventBus()
        self.events.subscribe(print_log_messages)
        self._input = self._make_input()
        self._controller = Rby1Controller(self.events, config.address, read_only=True)
        self._run_log = None
        self._last_time = None
        self._pending_s = 0.0

    def _make_input(self):
        return SpaceMouse4Rby1(SpaceMouse4Rby1Config(), self.events)

    @property
    def action_features(self):
        features = {f"{side}_arm_{joint}.pos": float for side in SIDES for joint in range(7)}
        features.update({f"{side}_gripper_0.pos": float for side in SIDES})
        return features

    @property
    def feedback_features(self):
        return {}

    @property
    def is_connected(self):
        return self._controller.is_connected

    @property
    def is_calibrated(self):
        return self._input.is_calibrated

    def connect(self, calibrate=True):
        self._input.connect(calibrate)

        try:
            self._controller.connect()
        except BaseException:
            self._input.disconnect()
            raise

        if settings.LOG_ENABLED:
            self._run_log = RunLog(settings.LOG_DIR)
            self.events.subscribe(self._run_log.on_event)
            print(f"실행 기록: {self._run_log.path}", flush=True)

        self._last_time = None
        self._pending_s = 0.0

    def calibrate(self):
        self._input.calibrate()

    def configure(self):
        pass

    def get_action(self):
        now = time.perf_counter()

        if self._last_time is None:
            offset = self._controller.command_offset()

            if offset > READY_TOLERANCE_RAD:
                raise RuntimeError(
                    f"로봇 팔이 레디자세에서 {np.degrees(offset):.1f}° 벗어나 있습니다. 공식 로봇이 자기 레디자세로 옮겼을 수 있으니 "
                    "--robot.move_to_ready_on_connect=false로 실행하세요."
                )
        else:
            # 저장 등으로 길게 멈춘 뒤에는 MAX_DT_S만큼만 따라간다(main.py 제어 주기와 같은 상한).
            self._pending_s = min(self._pending_s + now - self._last_time, MAX_DT_S)

        self._last_time = now
        mouse_action = self._input.get_action()
        steps = int(self._pending_s / settings.CONTROL_PERIOD_S + 1e-9)
        self._pending_s -= steps * settings.CONTROL_PERIOD_S

        for _ in range(steps):
            self._controller.send_action(mouse_action, dt=settings.CONTROL_PERIOD_S)

        self._input.send_feedback(self._controller.get_feedback())

        if self._run_log is not None and steps > 0:
            self._run_log.write(self._input, self._controller)

        command = self._controller.arm_command
        action = {f"{side}_arm_{joint}.pos": float(command[side][joint]) for side in SIDES for joint in range(7)}
        action.update({f"{side}_gripper_0.pos": 0.0 if self._input.gripper_closed[side] else 1.0 for side in SIDES})
        return action

    def send_feedback(self, feedback):
        pass

    def disconnect(self):
        try:
            self._input.disconnect()
            self._controller.disconnect()
        finally:
            if self._run_log is not None:
                self._run_log.close()
                print(f"실행 기록 저장: {self._run_log.path}", flush=True)
                self._run_log = None


class _ReplaySource(ReplayInput):
    """마우스 자리에 넣는 재생 입력. 첫 get_action부터 흐른 시간으로 구간의 twist를 고르고, 끝나면 0을 낸다."""

    def __init__(self, scenario, side, events):
        super().__init__()
        self._steps = SCENARIOS[scenario][1]
        self._scenario = scenario
        self._side = side
        self._events = events
        self._start = None
        self.is_calibrated = False

    def connect(self, calibrate=True):
        self.is_calibrated = True

    def calibrate(self):
        self.is_calibrated = True

    def get_action(self):
        if self._start is None:
            self._start = time.perf_counter()
            self._events.emit(LogMessage(f"재생 구간: {self._scenario}"))

        twist = twist_at(self._steps, time.perf_counter() - self._start)
        return action_for(self._side, np.zeros(6) if twist is None else twist)

    def send_feedback(self, feedback):
        pass

    def disconnect(self):
        self.is_calibrated = False


class Rby13DMouseReplay(Rby13DMouse):
    """시뮬레이터 시험용 rby1_3d_mouse. 마우스 대신 재생 구간 하나를 넣는다. 시뮬레이터 주소가 아니면 만들지 않는다."""

    config_class = Rby13DMouseReplayConfig
    name = "rby1_3d_mouse_replay"

    def __init__(self, config):
        if config.address not in SIMULATOR_ADDRESSES:
            raise ValueError(f"rby1_3d_mouse_replay는 시뮬레이터({', '.join(SIMULATOR_ADDRESSES)})에서만 씁니다: {config.address}")

        if config.scenario not in SCENARIOS or config.side not in SIDES:
            raise ValueError(f"scenario는 {list(SCENARIOS)}, side는 {list(SIDES)} 중 하나여야 합니다.")

        super().__init__(config)

    def _make_input(self):
        return _ReplaySource(self.config.scenario, self.config.side, self.events)
