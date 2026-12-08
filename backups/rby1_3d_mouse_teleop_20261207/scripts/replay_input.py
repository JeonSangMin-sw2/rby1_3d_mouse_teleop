"""마우스 없이 정해진 입력을 시뮬레이터 로봇에 넣고 실행 기록을 남긴다. 같은 조건으로 반복 비교하려고 쓴다.

    python scripts/replay_input.py                       # 모든 구간, 메인 팔
    python scripts/replay_input.py --scenarios free_x limit_x --side left

settings.yaml 값을 쓰고(속도, 선행 한도, 위치/임피던스 등, --set으로 이번 재생에만 바꿀 수 있음), robot_address가 시뮬레이터(127.0.0.1:50051,
localhost:50051)가 아니면 실행하지 않는다. 구간마다 레디자세에서 시작하고, 구간 시작을 "재생 구간: 이름" 로그로 남긴다.
기록은 log_enabled와 상관없이 logs/에 남기며, 지표는 scripts/lead_metrics.py로 본다.
입력은 마우스 감도 커브를 지난 뒤의 base 기준 twist(-1~1)다. 끝까지 민 입력은 1.
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from lerobot_teleoperator_spacemouse4rby1 import settings  # noqa: E402
from lerobot_teleoperator_spacemouse4rby1.events import EventBus, LogMessage  # noqa: E402
from lerobot_teleoperator_spacemouse4rby1.main import RunLog, print_log_messages  # noqa: E402
from lerobot_teleoperator_spacemouse4rby1.robot import SIDES, Rby1Controller, RobotStopped  # noqa: E402

SIMULATOR_ADDRESSES = ("127.0.0.1:50051", "localhost:50051")
TWIST_KEYS = ("x", "y", "z", "rx", "ry", "rz")
AXIS = {key: np.eye(6)[index] for index, key in enumerate(TWIST_KEYS)}


def back_and_forth(axis):
    """레디 위치 기준 ±7 cm(회전이면 ±0.35 rad) 안에서 오가고 제자리로 온다. 손 뗌 3번, 곧바로 반대로 밀기 1번."""
    u = AXIS[axis]
    return [(0.5, 0 * u), (0.7, u), (0.6, 0 * u), (1.4, -u), (0.6, 0 * u), (0.7, u), (0.6, 0 * u), (0.5, u), (0.5, -u), (1.0, 0 * u)]


# 이름: (설명, [(시간 s, twist), ...])
SCENARIOS = {
    "free_x": ("앞뒤(x) 자유 이동", back_and_forth("x")),
    "free_z": ("위아래(z) 자유 이동", back_and_forth("z")),
    "rotate_z": ("z축 회전", back_and_forth("rz")),
    # 앞으로 4초(최대 40 cm) 밀어 팔꿈치가 거의 펴지는 한도·특이점까지 간 뒤 곧바로 되돌린다.
    "limit_x": ("앞으로 한도까지 밀었다 되돌리기", [(0.5, np.zeros(6)), (4.0, AXIS["x"]), (1.5, -AXIS["x"]), (1.0, np.zeros(6))]),
    # limit_y는 오른팔 바깥쪽(-y)이다. 왼팔로 돌리면 몸 안쪽으로 민다.
    "limit_y": ("옆(-y)으로 한도까지 밀었다 되돌리기", [(0.5, np.zeros(6)), (4.0, -AXIS["y"]), (1.5, AXIS["y"]), (1.0, np.zeros(6))]),
    "limit_z": ("위(z)로 한도까지 밀었다 되돌리기", [(0.5, np.zeros(6)), (4.0, AXIS["z"]), (1.5, -AXIS["z"]), (1.0, np.zeros(6))]),
}


class ReplayInput:
    """RunLog가 읽는 teleoperator 값. 마우스가 없으므로 원래 축 값은 0, 모드는 일반이다."""

    arm_mode = "normal"

    def __init__(self):
        self.raw_axes = {side: np.zeros(6) for side in SIDES}
        self.raw_fresh = {side: False for side in SIDES}
        self.locks = {side: "normal" for side in SIDES}
        self.frames = {side: "base" for side in SIDES}
        self.gripper_closed = {side: False for side in SIDES}


def action_for(side, twist):
    action = {f"{arm}_ee.{key}": 0.0 for arm in SIDES for key in TWIST_KEYS}
    action.update({f"{side}_ee.{key}": float(value) for key, value in zip(TWIST_KEYS, twist)})
    action.update({f"{arm}_ee.wrist_only": 0.0 for arm in SIDES})
    action.update({f"{arm}_gripper.closed": 0.0 for arm in SIDES})
    action["follow.mode"] = 0.0
    return action


def run_steps(robot, run_log, teleop, side, steps):
    next_time = time.perf_counter()

    for duration, twist in steps:
        end = time.perf_counter() + duration

        while time.perf_counter() < end:
            robot.send_action(action_for(side, twist))
            run_log.write(teleop, robot)
            next_time += settings.CONTROL_PERIOD_S
            delay = next_time - time.perf_counter()

            if delay > 0:
                time.sleep(delay)
            else:
                next_time = time.perf_counter()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenarios", nargs="+", choices=list(SCENARIOS), default=list(SCENARIOS))
    parser.add_argument("--side", choices=SIDES, default=settings.MAIN_ARM)
    parser.add_argument("--set", nargs="+", default=[], metavar="KEY=VALUE",
                        help="이번 재생에만 settings.yaml 값을 바꾼다 (파일은 그대로). 예: --set command_lead_enabled=true max_target_lead_m=0.03")
    args = parser.parse_args()

    for item in args.set:
        key, _, value = item.partition("=")

        if key not in settings.KEYS or key == "robot_address":
            print(f"--set {item}: 설정 키가 아니거나 바꿀 수 없는 키입니다 (robot_address는 바꿀 수 없음).")
            return 1

        setattr(settings, key.upper(), yaml.safe_load(value))
        print(f"이번 재생 설정: {key} = {getattr(settings, key.upper())!r}", flush=True)

    if settings.ROBOT_ADDRESS not in SIMULATOR_ADDRESSES:
        print(f"robot_address {settings.ROBOT_ADDRESS}는 시뮬레이터가 아니어서 실행하지 않습니다. 실기 재생은 이 스크립트로 하지 않습니다.")
        return 1

    events = EventBus()
    events.subscribe(print_log_messages)
    run_log = RunLog(settings.LOG_DIR)
    events.subscribe(run_log.on_event)
    teleop = ReplayInput()
    robot = Rby1Controller(events)
    print(f"실행 기록: {run_log.path}", flush=True)

    try:
        robot.connect()

        for number, name in enumerate(args.scenarios):
            description, steps = SCENARIOS[name]

            if number > 0:
                robot.return_to_ready()

            print(f"{name}: {description} ({sum(d for d, _ in steps):.1f} s, {args.side})", flush=True)
            events.emit(LogMessage(f"재생 구간: {name}"))
            run_steps(robot, run_log, teleop, args.side, steps)
    except RobotStopped as exc:
        print(f"로봇이 제어를 멈춰 재생을 중단합니다: {exc}", flush=True)
        return 1
    finally:
        robot.disconnect()
        run_log.close()
        print(f"실행 기록 저장: {run_log.path}", flush=True)
        print(f"지표: python scripts/lead_metrics.py {run_log.path}", flush=True)

    return 0


if __name__ == "__main__":
    sys.exit(main())
