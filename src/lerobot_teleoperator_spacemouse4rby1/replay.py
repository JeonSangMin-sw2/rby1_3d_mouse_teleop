"""마우스 없이 넣는 정해진 입력(재생 구간). scripts/replay_input.py와 LeRobot 시험용 rby1_3d_mouse_replay가 쓴다.

입력은 마우스 감도 커브를 지난 뒤의 base 기준 twist(-1~1)다. 끝까지 민 입력은 1.
"""

import numpy as np

from .robot import SIDES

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


def twist_at(steps, elapsed):
    """재생 구간 steps에서 시작 뒤 elapsed [s]의 twist. 끝난 뒤면 None."""
    for duration, twist in steps:
        if elapsed < duration:
            return twist

        elapsed -= duration

    return None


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
    """Rby1Controller.send_action에 넣을 행동. side 팔에만 twist를 넣는다."""
    action = {f"{arm}_ee.{key}": 0.0 for arm in SIDES for key in TWIST_KEYS}
    action.update({f"{side}_ee.{key}": float(value) for key, value in zip(TWIST_KEYS, twist)})
    action.update({f"{arm}_ee.wrist_only": 0.0 for arm in SIDES})
    action.update({f"{arm}_gripper.closed": 0.0 for arm in SIDES})
    action["follow.mode"] = 0.0
    return action
