"""3D 마우스(SpaceMouse) 두 대로 RB-Y1 양팔을 텔레옵한다. 이 파일 하나로 실행한다.

    python rby1_3d_mouse_teleop.py --address 127.0.0.1:50051 --mode position --no_gripper   # 시뮬레이터
    python rby1_3d_mouse_teleop.py --address 192.168.30.1:50051 --mode impedance            # 실물 (로봇 UPC에서)

순서: 마우스 초기화 → 로봇 연결·전원 → 그리퍼 → 레디자세 → 100 Hz 텔레옵 + 터미널 모니터(20 Hz).
마우스를 처음 쓰면 README.md의 "3D 마우스 준비"를 먼저 하고 check_mouse.py로 확인한다.
값은 아래 "사용자 설정"에서 바꾼다. 키: r 레디자세, i 재초기화(로봇이 멈췄을 때), Ctrl+C 종료.
"""

import argparse
import csv
import json
import re
import select
import shutil
import signal
import sys
import threading
import time
import unicodedata
import xml.etree.ElementTree as ElementTree
from collections import deque
from contextlib import ExitStack, suppress
from pathlib import Path

import numpy as np
import pyspacemouse
import rby1_sdk as rby
from rby1_sdk import upc
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

# 사용자 설정: 여기부터 DEADZONE까지 바꿔서 쓴다.

# 필터 스위치. 하나씩 확인하려고 모두 껐다(2026-12-16 사용자 결정). 모두 끈 상태는 시뮬레이터에서만 쓴다.
# 모두 꺼도 남는 것: 관절 한도, URDF 최대 관절 속도, 목표 앞섬 한도(MAX_TARGET_LEAD_*), 마우스 데드존.
FILTERS = {
    "joint_speed_cap": False,  # 1. 관절 속도가 URDF 한도의 30%를 넘으면 손 전체를 느리게
    "accel_limit": False,  # 2. 관절 속도가 급히 변하지 않게 (가속도 한도)
    "joint_limit_slowdown": False,  # 3. 관절 한도에 다가갈수록 그 관절을 느리게
    "singular_damping": False,  # 4. 특이점 바로 앞에서 관절이 튀지 않게
    "singular_slowdown": False,  # 5. 특이점(어깨·팔꿈치·손목)에 다가가는 관절을 느리게. 손목이 arm_5 = 0°를 못 넘는다
    "elbow_retract": False,  # 6. 팔이 거의 펴졌을 때 당기면 팔꿈치부터 굽히기
    "posture": False,  # 7. 남는 자유도로 팔꿈치를 돌려 한도·특이점을 피하고 편한 자세로
    "settle": False,  # 8. 손을 뗀 뒤 목표에 닿지 못하면 그 자리에서 멈추기
    "joint_lead": False,  # 9. 임피던스 전용: 관절 명령이 토크 한도로 낼 수 있는 것보다 앞서지 않게
    "axis_filter": False,  # 10. 마우스에서 작게 밀린 축 무시
    "curve": False,  # 11. 조금 밀면 더 천천히 (감도 곡선)
}

# --- 로봇 ---
ROBOT_ADDRESS = "127.0.0.1:50051"  # --address를 안 줄 때 쓰는 주소 (시뮬레이터)
UNLIMITED_MODE = False  # control manager를 unlimited로 켤지 (켤 때 관절 범위를 검사하지 않음)
READY_POSE_DEG = {  # rby1-sdk 예제의 A/M 기본 레디자세
    "torso": [0.0, 45.0, -90.0, 45.0, 0.0, 0.0],
    "right_arm": [0.0, -5.0, 0.0, -120.0, 0.0, 70.0, 0.0],
    "left_arm": [0.0, 5.0, 0.0, -120.0, 0.0, 70.0, 0.0],
}
READY_MINIMUM_TIME_S = 5.0
TCP_OFFSET_M = [0.0, 0.0, -0.11]  # 손이 움직이고 도는 기준점. 그리퍼 몸통(ee) 좌표계 [m]
MAX_GRIPPER_OPEN = 1000  # 그리퍼를 열었을 때 벌어지는 정도 0~1000

# --- 손 속도와 명령 ---
LINEAR_VELOCITY = 0.1  # 끝까지 밀었을 때 손 이동 속도 [m/s]
ANGULAR_VELOCITY = 0.5  # 끝까지 비틀었을 때 손 회전 속도 [rad/s]
# 관절 명령 하나가 목표까지 가는 최소 시간 [s]. 0.1에서는 끝까지 밀어도 손이 최대 속도의 71%만 나왔다(시뮬레이터 12/12).
# 대신 0.05는 반대로 민 뒤 옆 흔들림이 는다(free_z 12→22 mm/s). 움직임이 끊기거나 떨리면 0.1로 되돌린다.
COMMAND_MINIMUM_TIME_S = 0.05
# 목표가 실제 손보다 앞설 수 있는 거리·각도. 임피던스는 힘을 낼 만큼 앞서야 해서 따로 둔다.
MAX_TARGET_LEAD_M = 0.01
MAX_TARGET_LEAD_RAD = 0.35
IMPEDANCE_MAX_TARGET_LEAD_M = 0.05
IMPEDANCE_MAX_TARGET_LEAD_RAD = 0.5
# 마우스를 떼면 목표를 그 순간의 실제 손 자세로 맞춰 그 자리에 멈춘다. 2026-12-16 사용자: "뗄 때 고정하는건 기본으로 해놔"
# 대신 늦어 있던 만큼 덜 가고(임피던스 K150, 75 mm 밀기에서 23 mm 짧음), 멈추며 3~7 mm 더 나갔다 돌아온다. False면 목표까지 간다.
HOLD_ON_RELEASE = True

# --- 임피던스 게인 (--mode impedance) ---
ARM_STIFFNESS = [150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0]
ARM_TORQUE_LIMIT = [40.0, 40.0, 40.0, 30.0, 30.0, 30.0, 30.0]
ARM_DAMPING_RATIO = 1.0
# 속도 보상: 명령 손 속도 × 이 시간만큼 손 공간 직선으로 앞선 자세를 보낸다. 0이면 끈다. 로봇 지연보다 크면 멈출 때 넘어간다.
# 2026-12-16 사용자: "네, 0.3으로". 시뮬레이터 K150에 맞춘 값이라 실물에서는 지연을 재고 다시 맞춘다(README).
IMPEDANCE_LINEAR_LEAD_S = 0.3
IMPEDANCE_ANGULAR_LEAD_S = 0.3

# --- 관절 한도 ---
ELBOW_LIMIT_RAD = [-2.6, -0.1745]  # 팔꿈치(arm_3). 상한 -10°: -1°에서는 다 펴진 자세에 갇혀 뒤로 못 빠져나왔다
ARM_2_INWARD_LIMIT_RAD = 1.571  # 위팔 돌림(arm_2)이 몸 안쪽으로 갈 수 있는 각. 오른팔 상한, 왼팔 하한(부호 반대)
# 팔꿈치가 어깨→손목 축 둘레에서 머물 쪽. "down"은 아래쪽 반, "up"은 위쪽 반(경계는 수평), None이면 끈다. 손 목표가 먼저다.
# 2026-12-16 사용자: "팔꿈치가 너무 위로 안올라가게, 아예 위에서만 돌거나 아래에서만 돌거나", "ELBOW_SIDE 만 먼저"
ELBOW_SIDE = "down"

# --- 필터 값 (위에서 켠 필터에만 쓰인다) ---
ACCELERATION_LIMIT_SCALING = 0.8  # accel_limit: URDF 가속도 한도(10 rad/s²) × 이 값. 0~1
IMPEDANCE_JOINT_LEAD_RATIO = 1.0  # joint_lead: 앞설 수 있는 각 = 이 값 × ARM_TORQUE_LIMIT ÷ ARM_STIFFNESS
AXIS_FILTER_RATIO = 0.3  # axis_filter: 가장 크게 민 축의 이 비율 이하인 축은 무시
TRANSLATION_CURVE_TEMPERATURE = 10.0  # curve: 클수록 조금 밀 때 더 천천히. 10이면 절반 밀 때 23%
ROTATION_CURVE_TEMPERATURE = 6.0
# posture: 팔꿈치 돌림각(어깨→손목 축 둘레)을 아래 비용이 줄어드는 쪽으로 바꾼다. 손 목표가 먼저다.
IK_SWIVEL_SPEED_RAD_S = 0.3  # 돌림각을 바꾸는 최대 속도
IK_LIMIT_MARGIN_RAD = 0.17  # 관절 한도 여유 (약 10°). elbow_retract도 이 안에서 시작한다
IK_SINGULAR_MARGIN_RAD = 0.52  # 특이점 여유 (약 30°)
IK_MARGIN_WEIGHT = 1.0  # 여유 안으로 들어온 만큼의 비용
IK_SWIVEL_READY_WEIGHT = 0.3  # 레디자세 돌림각에서 벗어난 만큼의 비용
IK_COMFORT_RANGE_DEG = {2: [0.0, 90.0], 4: [-90.0, 0.0]}  # 편한 관절 범위 (오른팔 기준, 왼팔은 대칭)
IK_COMFORT_RANGE_WEIGHT = 2.0
IK_ELBOW_RISE_WEIGHT = 1.0  # 팔꿈치가 레디자세보다 올라간 만큼의 비용

# --- IK 기본값, 마우스 ---
IK_POSTURE_WEIGHT = [1.0] * 7  # 관절마다 덜 움직이려는 정도. 위치 오차 1000/m, 회전 오차 100/rad 기준
DEADZONE = 0.05  # 이보다 작은 마우스 입력은 무시

# 고정값 (보통 바꾸지 않는다)
SIDES = ("right", "left")
SIDE_NAMES = {"right": "오른팔", "left": "왼팔"}
EE_LINKS = {"right": "ee_right", "left": "ee_left"}
SWIVEL_LINKS = ("arm_1", "arm_3", "arm_5")  # 팔꿈치 돌림각을 재는 점: 어깨, 팔꿈치, 손목 링크 원점
TWIST_KEYS = ("x", "y", "z", "rx", "ry", "rz")
SUPPORTED_MODELS = ("a", "m")
SIMULATOR_ADDRESSES = ("127.0.0.1:50051", "localhost:50051")
LOG_DIR = Path(__file__).resolve().parent / "logs"
FILTER_NAMES = {
    "joint_speed_cap": "관절 속도 상한",
    "accel_limit": "가속도 제한",
    "joint_limit_slowdown": "관절 한도 감속",
    "singular_damping": "특이점 감쇠",
    "singular_slowdown": "특이점 감속",
    "elbow_retract": "팔꿈치 굽혀 빼기",
    "posture": "팔 모양 조정",
    "settle": "멈춤 정리",
    "joint_lead": "관절별 앞섬 제한",
    "axis_filter": "마우스 축 필터",
    "curve": "감도 곡선",
}

CONTROL_PERIOD_S = 0.01  # 제어 주기 100 Hz
MONITOR_HZ = 20.0
MAX_DT_S = 0.05  # 한 주기가 늦어져도 목표는 이 시간만큼만 옮긴다
STREAM_HOLD_TIME_S = 30.0
INPUT_TIMEOUT_S = 0.1  # 이보다 오래된 마우스 축 입력은 0으로 본다
COMBO_WINDOW_S = 0.4  # 두 버튼을 이 시간 안에 함께 누르면 그리퍼 토글


class SpaceMouse:
    """SpaceMouse 두 대를 열어 왼팔·오른팔에 나누고, 팔마다 base 기준 입력(-1~1)과 버튼 상태를 만든다."""

    AXES = ("x", "y", "z", "roll", "pitch", "yaw")
    LOCKS = ("normal", "position_lock", "rotation_lock")  # 왼쪽 버튼으로 바꾸는 락
    LOCK_NAMES = {"normal": "없음", "position_lock": "포지션락", "rotation_lock": "회전락"}
    # 왼쪽·오른쪽 버튼의 HID 위치 (report, byte, bit). 버튼 번호는 장치 설정마다 다르지만(동글은 오른쪽이 14번) 이 위치는 같다.
    BUTTON_BITS = ((3, 1, 0), (3, 1, 1))
    # 초기화: 수평으로 이 크기 넘게 HOLD_S 동안 밀면 그 방향을 로봇 앞(+X)으로 정한다.
    PUSH_THRESHOLD = 0.3
    HOLD_S = 0.5
    RELEASE_THRESHOLD = 0.08
    MAX_AXIS_ERROR_DEG = 30.0  # 민 방향이 마우스 축에서 이보다 벗어나면(대각선) 다시 잰다
    DEVICE_AXES = (
        ((0.0, 1.0), "앞(+Y)"),
        ((0.0, -1.0), "뒤(-Y)"),
        ((1.0, 0.0), "오른쪽(+X)"),
        ((-1.0, 0.0), "왼쪽(-X)"),
    )

    def __init__(self, say=print):
        self.say = say
        self._stack = ExitStack()
        self._devices = {}
        self._paths = {}  # 팔 → 장치 경로
        self._device_to_base = {}  # 팔 → 장치 벡터를 base 벡터로 바꾸는 회전 행렬
        self._buttons = {side: ButtonTracker(COMBO_WINDOW_S) for side in SIDES}
        self.locks = {side: self.LOCKS[0] for side in SIDES}
        self.gripper_closed = {side: False for side in SIDES}
        # 실행 기록용: 마지막으로 읽은 6축 원래 값과, 그 값이 오래되지 않았는지
        self.raw_axes = {side: np.zeros(6) for side in SIDES}
        self.raw_fresh = {side: False for side in SIDES}

    def connect(self):
        detected = pyspacemouse.get_connected_devices_by_path()

        if len(detected) < len(SIDES):
            raise ConnectionError(
                f"SpaceMouse가 {len(SIDES)}개 필요하지만 {len(detected)}개만 감지되었습니다. "
                "README.md의 '3D 마우스 준비'를 보고 check_mouse.py로 확인하세요."
            )

        for path in sorted(detected):
            # HID_Z_UP: +X 오른쪽, +Y 앞쪽, +Z 위쪽
            self._devices[path] = self._stack.enter_context(
                pyspacemouse.open_by_path(path, nonblocking=True, axis_convention=pyspacemouse.AxisConvention.HID_Z_UP)
            )

    def disconnect(self):
        self._stack.close()
        self._devices = {}

    @classmethod
    def button_indices(cls, device):
        """장치 버튼 목록에서 왼쪽·오른쪽 버튼의 번호."""
        specs = [(spec.channel, spec.byte, spec.bit) for spec in device.info.button_specs]

        if not all(bits in specs for bits in cls.BUTTON_BITS):
            raise ValueError(f"{device.info.name}에서 왼쪽·오른쪽 버튼(report 3, byte 1, bit 0·1)을 찾지 못했습니다.")

        return tuple(specs.index(bits) for bits in cls.BUTTON_BITS)

    @classmethod
    def read_latest(cls, device):
        """대기 중인 입력 report(최대 64개)를 모두 처리하고 마지막 상태를 복사해 반환한다."""
        last_t = None

        for _ in range(64):
            state = device.read()

            if state.t == last_t:
                break

            last_t = state.t

        result = {axis: float(getattr(state, axis)) for axis in cls.AXES}
        result["buttons"] = tuple(state.buttons[index] for index in cls.button_indices(device))  # (왼쪽, 오른쪽)
        result["t"] = float(state.t)
        return result

    def calibrate(self):
        """터미널 안내에 따라 마우스를 오른팔·왼팔에 정하고, 민 방향을 로봇 앞(+X)으로 맞춘다."""
        for side in SIDES:
            name = SIDE_NAMES[side]
            remaining = [path for path in self._devices if path not in self._paths.values()]

            while True:
                print(f"\n[{name}] {name} 마우스를 로봇이 앞으로 가길 원하는 방향으로 밀고 유지하세요.", flush=True)
                path, direction = self._wait_push(remaining)
                print(f"  {name} 마우스: {path}")
                print("  확인했습니다. 마우스에서 손을 떼주세요.", flush=True)

                while not all(
                    max(abs(state[axis]) for axis in ("x", "y", "z")) < self.RELEASE_THRESHOLD
                    for state in (self.read_latest(self._devices[p]) for p in remaining)
                ):
                    time.sleep(0.01)

                try:
                    matrix, axis_name, error_deg = self.x_axis_to_matrix(direction)
                except ValueError as exc:
                    print(f"  {exc} 마우스 축 방향으로 똑바로 밀어 다시 측정합니다.")
                    continue

                print(f"  {name} 축 설정 완료: 마우스 {axis_name} = 로봇 앞(+X) (민 방향과 {error_deg:.1f}도 차이)")
                self._paths[side], self._device_to_base[side] = path, matrix
                break

    def _wait_push(self, paths):
        """한 마우스만 수평으로, 위아래보다 크게 HOLD_S 동안 밀릴 때까지 기다린다. (경로, 평균 방향)."""
        held_path, held_since, samples, warned = None, None, [], False

        while True:
            pushes = {}

            for path in paths:
                state = self.read_latest(self._devices[path])
                vector = np.array([state["x"], state["y"]])
                magnitude = np.linalg.norm(vector)

                if magnitude > self.PUSH_THRESHOLD and magnitude > abs(state["z"]):
                    pushes[path] = vector

            now = time.monotonic()

            if len(pushes) == 1:
                path, vector = next(iter(pushes.items()))

                if path != held_path:
                    held_path, held_since, samples = path, now, []

                samples.append(vector)

                if now - held_since >= self.HOLD_S:
                    return held_path, np.mean(samples, axis=0)
            else:
                if len(pushes) > 1 and not warned:
                    print("  두 마우스가 함께 움직였습니다. 한 마우스만 움직여주세요.")
                    warned = True

                held_path = None

            time.sleep(0.01)

    @classmethod
    def x_axis_to_matrix(cls, x_dir):
        """민 수평 방향에 가장 가까운 마우스 축을 로봇 +X로 하는 (장치 → base 회전 행렬, 축 이름, 벗어난 각 [deg])."""
        x_dir = np.asarray(x_dir, dtype=float) / np.linalg.norm(x_dir)
        axis, name = max(cls.DEVICE_AXES, key=lambda item: np.dot(item[0], x_dir))
        error_deg = float(np.degrees(np.arccos(np.clip(np.dot(axis, x_dir), -1.0, 1.0))))

        if error_deg > cls.MAX_AXIS_ERROR_DEG:
            raise ValueError(f"민 방향이 마우스 {name} 축에서 {error_deg:.1f}도 벗어나 어느 축인지 애매합니다.")

        base_x = np.array([axis[0], axis[1], 0.0])
        base_z = np.array([0.0, 0.0, 1.0])
        # 각 행은 장치 좌표로 표현한 base 축이다. +Z는 항상 마우스를 들어올리는 쪽이라 +Y는 저절로 정해진다.
        return np.array([base_x, np.cross(base_z, base_x), base_z]), name, error_deg

    def read(self):
        """팔마다 락·필터를 적용한 base 기준 입력 (x, y, z, rx, ry, rz)을 반환하고 버튼을 처리한다."""
        twists = {}

        for side in SIDES:
            state = self.read_latest(self._devices[self._paths[side]])
            now = time.perf_counter()
            fresh = now - state["t"] <= INPUT_TIMEOUT_S
            self.raw_axes[side] = np.array([state[axis] for axis in self.AXES])
            self.raw_fresh[side] = fresh
            axes = self.raw_axes[side] if fresh else np.zeros(6)
            # 락은 축 필터 전에 건다. 그러지 않으면 회전락 중에도 기울기가 가장 큰 축으로 잡혀 작은 이동 입력이 사라진다.
            twists[side] = self.to_base(self.apply_lock(axes, self.locks[side]), self._device_to_base[side])

            for event in self._buttons[side].update(state["buttons"], now):
                self._handle_button(side, event)

        return twists

    def _handle_button(self, side, event):
        if event == ButtonTracker.COMBO:
            self.gripper_closed[side] = not self.gripper_closed[side]
            self.say(f"{SIDE_NAMES[side]} 그리퍼 {'닫기' if self.gripper_closed[side] else '열기'}")
        elif event == ButtonTracker.LEFT:
            self.locks[side] = self.LOCKS[(self.LOCKS.index(self.locks[side]) + 1) % len(self.LOCKS)]
            self.say(f"{SIDE_NAMES[side]} 락: {self.LOCK_NAMES[self.locks[side]]}")

    @staticmethod
    def apply_lock(axes, lock):
        axes = np.array(axes, dtype=float)

        if lock == "position_lock":
            axes[:3] = 0.0
        elif lock == "rotation_lock":
            axes[3:] = 0.0

        return axes

    @classmethod
    def to_base(cls, axes, device_to_base):
        """마우스 6축 값에 데드존·축 필터·감도 곡선을 적용해 base 기준 입력으로 바꾼다."""
        axes = np.clip(np.asarray(axes, dtype=float), -1.0, 1.0)
        # 데드존 바깥 구간을 다시 0~1로 편다.
        axes = np.sign(axes) * np.maximum(np.abs(axes) - DEADZONE, 0.0) / (1.0 - DEADZONE)
        largest = np.max(np.abs(axes))

        # 축 필터는 마우스 자체 축에 건다. base로 바꾼 뒤에 걸면 마우스를 비스듬히 놓았을 때 대각선 이동이 잘린다.
        if FILTERS["axis_filter"] and largest > 0.0:
            axes[np.abs(axes) <= AXIS_FILTER_RATIO * largest] = 0.0

        parts = []

        for vector, temperature in ((axes[:3], TRANSLATION_CURVE_TEMPERATURE), (axes[3:], ROTATION_CURVE_TEMPERATURE)):
            vector = vector / max(1.0, np.linalg.norm(vector))  # 대각선 입력에서도 크기가 1을 넘지 않게
            parts.append(device_to_base @ (cls.curve(vector, temperature) if FILTERS["curve"] else vector))

        return np.concatenate(parts)

    @staticmethod
    def curve(vector, temperature):
        """벡터 길이(0~1)에만 지수 곡선을 건다. 축마다 걸면 대각선 입력이 큰 축 쪽으로 휜다. 0이면 그대로다."""
        length = np.linalg.norm(vector)

        if length == 0.0 or temperature <= 0.0:
            return vector

        return vector * (np.expm1(np.log1p(temperature) * length) / temperature / length)


class ButtonTracker:
    """두 버튼을 window_s 안에 함께 누르면 COMBO, 아니면 단독 누름으로 본다.

    단독 누름은 그 버튼을 뗄 때, 또는 누른 채 window_s가 지날 때 확정한다(그만큼 늦게 나온다).
    이벤트를 낸 뒤에는 모두 뗄 때까지 새 입력을 받지 않는다.
    """

    LEFT, RIGHT, COMBO = "left", "right", "combo"

    def __init__(self, window_s):
        self.window_s = window_s
        self._previous = (False, False)
        self._pending = None  # (먼저 누른 버튼 번호, 누른 시각)
        self._wait_release = False

    def update(self, buttons, now):
        pressed = (bool(buttons[0]), bool(buttons[1]))
        rising = [i for i in (0, 1) if pressed[i] and not self._previous[i]]
        self._previous = pressed
        events = []

        if self._wait_release:
            self._wait_release = any(pressed)
            return events

        if self._pending is None:
            if len(rising) == 2:
                events.append(self.COMBO)
                self._wait_release = True
            elif rising:
                self._pending = (rising[0], now)

            return events

        button, pressed_at = self._pending

        if 1 - button in rising and now - pressed_at <= self.window_s:
            events.append(self.COMBO)
            self._pending = None
            self._wait_release = True
        elif not pressed[button] or now - pressed_at > self.window_s:
            events.append(self.LEFT if button == 0 else self.RIGHT)
            self._pending = None
            self._wait_release = any(pressed)

        return events


class ArmIk:
    """한 팔의 손 목표(target)를 한 주기씩 관절 명령(command)으로 푼다.

    문제 꼴은 가중 최소제곱 + 관절별 상하한이고(rby1-sdk rb::OptimalControl과 같음), scipy lsq_linear(BVLS)로 푼다.
    실제 각도가 아니라 직전에 보낸 관절 명령에서 이어 푼다. 필터는 FILTERS로 켜고 끈다.
    """

    # rby1 ROS2 드라이버와 같은 가중치: 위치 [1/m], 회전 [1/rad]
    POSITION_WEIGHT = 1000.0
    ROTATION_WEIGHT = 100.0
    MIN_STEP_WIDTH = 1e-9  # lsq_linear는 하한 < 상한이어야 한다
    # 특이점: (축 a, 트리거 관절, 축 b). 트리거 관절 각에 따라 회전축 a와 b가 겹친다 (어깨 arm_1, 팔꿈치 arm_3, 손목 arm_5).
    SINGULAR_PAIRS = ((0, 1, 2), (2, 3, 4), (4, 5, 6))
    CAUSES = tuple(f"arm_{joint} 한도" for joint in range(7)) + (
        "어깨 특이점(arm_1)", "팔꿈치 특이점(arm_3)", "손목 특이점(arm_5)", "임피던스 토크 한도",
    )
    LEAD_CAUSE = 10
    MIRRORED_JOINTS = (1, 2, 4, 6)  # 왼팔은 오른팔과 이 관절들의 부호가 반대다

    # joint_speed_cap: URDF 속도 한도 × 이 값 (팔꿈치 등 3.14 rad/s 관절은 약 54°/s)
    JOINT_SPEED_FRACTION = 0.3
    # accel_limit: 느려질 때는 가속도 한도의 이 배까지 허용한다
    DECELERATION_FACTOR = 3.0
    # joint_limit_slowdown·singular_slowdown: 다가가는 속도 ≤ 이 값 × 남은 각 [1/s] (20° 앞 100°/s, 10° 앞 50°/s)
    GOVERNOR_RATE = 5.0
    # singular_damping: 자코비안 최소 특이값이 SIGMA보다 작아지면 자세 유지 가중치에 최대 MAX까지 더한다.
    # SIGMA 0.05는 팔꿈치 -40°부터 걸려 뒤로 빼는 속도가 3~4 mm/s로 떨어졌다(11/19 기록). 0.008은 약 -18°부터.
    DAMPING_SIGMA = 0.008
    DAMPING_MAX = 50.0
    # elbow_retract: arm_3를 굽히는 최대 속도와, 여유를 벗어난 뒤 속도를 서서히 올리는 폭 [rad].
    # 바로 풀면 빠져나올 때 손이 튀었다(시뮬레이터 limit_x 반대쪽 튐 41 → 8~17 mm/s).
    ELBOW_RETRACT_SPEED = 0.5
    RETRACT_RELEASE_BAND_RAD = 0.2
    # posture
    SWIVEL_WEIGHT = 30.0
    POSTURE_GAIN = 1.0
    ELBOW_RISE_SCALE_M = 0.1
    PRIORITY_TOLERANCE = 0.05  # 돌림각 항 때문에 손 이동이 이만큼(한 주기 최대 이동 대비) 넘게 바뀌면 돌림각을 줄인다
    # ELBOW_SIDE: 이미 반대쪽에 있으면 이 속도 [rad/s]로 되돌린다. 팔꿈치가 축에서 이보다 가까우면(팔이 거의 펴짐) 돌림각이 의미 없어 건너뛴다.
    ELBOW_RETURN_SPEED = 0.3
    ELBOW_AXIS_MIN_M = 0.03
    # settle: 목표가 멈춘 뒤 (남은 거리 ÷ 손 최대 속도 + 이 시간) 안에 못 닿으면 지금 명령 자세에서 멈춘다.
    # 닿지 못하는 목표를 쫓느라 입력 0인 채 관절이 10초 동안 4.6° 움직였다(11/19 기록).
    SETTLE_TIME_S = 0.5
    SETTLE_LOG_ERROR = (0.001, np.radians(1.0))
    # 한도·특이점 때문에 입력 방향으로 이 비율도 못 가면 원인을 알리고, RELEASE 위로 돌아오면 다음에 다시 알린다
    SLOWDOWN_LOG_SCALE = 0.3
    SLOWDOWN_RELEASE_SCALE = 0.9
    # 속도 보상: 명령 손 속도를 이 시간으로 거른다. 관절 각속도로 앞서 보냈더니 방향이 바뀔 때 손 경로가 최대 75 mm 틀어졌다(12/16).
    LEAD_FILTER_S = 0.05

    def __init__(self, side, kinematics, limits, velocity_limit, acceleration_limit, impedance, say=print):
        self.side = side
        self.name = SIDE_NAMES[side]
        self.kinematics = kinematics
        self.lower, self.upper = limits
        self.velocity_limit = velocity_limit
        self.acceleration_limit = acceleration_limit
        self.impedance = impedance
        self.say = say
        self.comfort_ranges = self.side_ranges(IK_COMFORT_RANGE_DEG, side)
        self.target = None  # 손 목표 (base 기준 TCP 자세 4x4)
        self.command = None  # 보낼 관절 각도 [rad]
        self.command_pose = None  # 이번 주기 IK를 풀기 시작할 때의 명령 TCP 자세 (직전에 보낸 명령)
        self.trace = None  # 모니터·실행 기록용 IK 내부 상태

    def start(self, q, target):
        """레디자세에서 관절 명령과 목표를 다시 잡는다. 이어서 kinematics를 갱신하고 set_reference()를 부른다."""
        self.command = np.array(q, dtype=float)
        self.target = target.copy()
        self.command_pose = target.copy()
        self._previous_target = target.copy()
        self._previous_step = np.zeros(7)
        self._settle_time_left = 0.0
        self._settled = False
        self._slowed = False
        self._retracting = False
        self._hand_rate = np.zeros(6)
        self.lead = np.zeros(6)  # 속도 보상으로 앞서 보낸 손 이동 [위치 m; 회전 벡터 rad]
        self.sent = self.command  # 로봇에 보내는 관절 각도. 속도 보상이 꺼져 있으면 command와 같다

    def set_reference(self):
        """지금 자세(레디자세)의 팔꿈치 돌림각과 높이를 팔 모양 비용의 기준으로 삼는다."""
        points = self.kinematics.arm_points(self.side)[0]
        self._swivel_reference = self.swivel_angle(*points)
        self._elbow_rise_reference = float(points[1][2] - points[0][2])

    def step(self, actual_q):
        """한 주기 IK를 풀어 command를 갱신한다. kinematics는 두 팔의 지금 관절 명령으로 맞춰져 있어야 한다."""
        dt = CONTROL_PERIOD_S
        q, lower, upper = self.command, self.lower, self.upper
        scale = np.array([LINEAR_VELOCITY] * 3 + [ANGULAR_VELOCITY] * 3) * dt
        current = self.kinematics.tcp(self.side)
        self.command_pose = current
        jacobian = self.kinematics.jacobian(self.side)
        angles, rates = self.axis_pair_angles(jacobian[3:])
        # 팔 모양은 목표가 움직이는 주기에만 바꾼다. 남은 오차로 판단했더니 입력이 0인 채 손목이 7초에 9° 흘렀다(11/19 기록).
        moving = not np.allclose(self.target, self._previous_target)

        if FILTERS["settle"]:
            self._settle(moving, current, dt)

        self._previous_target = self.target.copy()
        error = self.pose_error(self.target, current, scale[0], scale[3])
        moving = moving and np.linalg.norm(error) > 1e-6
        swivel = self._swivel_request(jacobian, angles, rates, dt) if moving and FILTERS["posture"] else None

        # 한도·특이점에 다가가는 속도, 앞섬, 가속도는 관절별 상하한으로 IK에 넣는다(나머지 관절로 입력을 따르게).
        step_lower, step_upper, lower_cause, upper_cause = self.approach_bounds(q, lower, upper, angles, rates, dt)

        if self.impedance and FILTERS["joint_lead"]:
            lead = IMPEDANCE_JOINT_LEAD_RATIO * np.array(ARM_TORQUE_LIMIT) / np.array(ARM_STIFFNESS)
            lead_lower, lead_upper = self.lead_bounds(q, actual_q, lead)
            tighter = lead_lower > step_lower
            step_lower[tighter], lower_cause[tighter] = lead_lower[tighter], self.LEAD_CAUSE
            tighter = lead_upper < step_upper
            step_upper[tighter], upper_cause[tighter] = lead_upper[tighter], self.LEAD_CAUSE

        retract = 0

        if FILTERS["elbow_retract"]:
            retract = self._retract_elbow(moving, current, error, scale[0], dt, step_lower, step_upper)

        limit_lower, limit_upper = step_lower.copy(), step_upper.copy()
        max_change = self.acceleration_limit * dt**2
        accel_yield = 0

        # IK 뒤에서만 깎았더니 반대로 밀 때 명령 손 속도가 194 mm/s까지 튀어 IK 안에도 넣는다.
        # 다른 상하한과 겹치지 않으면 가속도를 양보해 가장 가까운 경계값으로 둔다.
        if FILTERS["accel_limit"]:
            accel_lower, accel_upper = self.acceleration_bounds(self._previous_step, max_change)
            accel_yield = int(np.sum((accel_lower > limit_upper) | (accel_upper < limit_lower)))
            step_lower = np.clip(accel_lower, limit_lower, limit_upper)
            step_upper = np.clip(accel_upper, limit_lower, limit_upper)

        sigma_min = np.linalg.svd(jacobian, compute_uv=False)[-1]
        damping = 0.0

        # 특이점 쪽으로 가는 해에만 걸었더니 판정이 주기마다 뒤집혀 ±120°/s로 튀었다(11/19 기록). 켜면 항상 건다.
        if FILTERS["singular_damping"]:
            damping = self.DAMPING_MAX * max(0.0, 1.0 - (sigma_min / self.DAMPING_SIGMA) ** 2)

        started = time.perf_counter()
        box = self.step_box(q, lower, upper, self.velocity_limit * dt, (step_lower, step_upper))
        solved, swivel_dropped = self.solve_prioritized(jacobian, error, box, scale, swivel, damping)
        solved, elbow_angle, elbow_state = self._keep_elbow_side(jacobian, error, box, scale, damping, solved)
        solve_ms = 1000.0 * (time.perf_counter() - started)

        soft_max_step = self.JOINT_SPEED_FRACTION * self.velocity_limit * dt
        speed_ratio = float(np.max(np.abs(solved) / soft_max_step))
        # 한 관절만 자르면 손 방향이 비틀려서 해 전체를 같은 비율로 줄인다.
        scaled = solved / speed_ratio if FILTERS["joint_speed_cap"] and speed_ratio > 1.0 else solved
        step = self.limit_acceleration(scaled, self._previous_step, max_change) if FILTERS["accel_limit"] else scaled
        # 관절 한도 밖으로는 나가지 않는다(이미 밖이면 더 나가지만 않는다).
        command = np.clip(q + step, np.minimum(lower, q), np.maximum(upper, q))
        self._previous_step = command - q
        self.command = command
        self._update_lead(jacobian, command - q, dt)

        at_upper = np.isclose(solved, limit_upper, atol=1e-9)
        at_lower = np.isclose(solved, limit_lower, atol=1e-9) & ~at_upper
        at_step = np.isclose(solved, step_lower, atol=1e-9) | np.isclose(solved, step_upper, atol=1e-9)
        self.trace = {
            "solved": solved / dt,
            "sigma_min": sigma_min,
            "pair_angles": angles,
            "damping": damping,
            "retract": retract,
            "swivel": 0 if swivel is None else 2 if swivel_dropped else 1,
            "speed_ratio": speed_ratio,
            "accel_clip": float(np.max(np.abs(step - scaled))) / dt,
            "accel_active": int(np.sum(at_step & ~at_upper & ~at_lower)),
            "accel_yield": accel_yield,
            "solve_ms": solve_ms,
            "settled": self._settled,
            "elbow_swivel": elbow_angle,
            "elbow_side": elbow_state,
            "bounds": [(j, "+", upper_cause[j]) for j in np.flatnonzero(at_upper)]
            + [(j, "-", lower_cause[j]) for j in np.flatnonzero(at_lower)],
        }
        self._report_slowdown(jacobian @ step / scale, error / scale, step, limit_lower, limit_upper, lower_cause, upper_cause)

    def _keep_elbow_side(self, jacobian, error, box, scale, damping, solved):
        """팔꿈치가 ELBOW_SIDE 쪽 반을 벗어나려 하면 경계(수평)로 맞추는 돌림각 항을 넣어 다시 푼다.

        (관절 변화량, 지금 돌림각 rad 또는 None, 상태)를 돌려준다. 상태 0 그대로, 1 맞춤, 2 손 이동이 바뀌어 맞추지 못함.
        """
        if ELBOW_SIDE is None:
            return solved, None, 0

        points, point_jacobians = self.kinematics.arm_points(self.side)
        angle = self.swivel_angle(*points)
        axis, out = points[2] - points[0], points[1] - points[0]

        if angle is None or np.linalg.norm(out - (out @ axis) / (axis @ axis) * axis) < self.ELBOW_AXIS_MIN_M:
            return solved, angle, 0

        row = self.swivel_jacobian(points, point_jacobians)
        current = self.wrap_angle(angle - (np.pi if ELBOW_SIDE == "down" else 0.0))
        predicted = current + float(row @ solved)

        if abs(predicted) <= np.pi / 2:
            return solved, angle, 0

        change = np.copysign(np.pi / 2, predicted) - current

        if abs(current) > np.pi / 2:
            limit = self.ELBOW_RETURN_SPEED * CONTROL_PERIOD_S
            change = float(np.clip(change, -limit, limit))

        held, dropped = self.solve_prioritized(jacobian, error, box, scale, (row, change), damping)
        return (solved, angle, 2) if dropped else (held, angle, 1)

    def _update_lead(self, jacobian, step, dt):
        """임피던스 속도 보상: 명령 손 속도 × 앞섬 시간만큼 손 공간에서 앞선 자세를 IK로 풀어 sent에 둔다.

        관절마다 앞서는 양은 관절 한도, URDF 최대 관절 속도 × 앞섬 시간, 토크 한도 ÷ 강성 안이다. 다음 주기 IK는 command에서 이어 푼다.
        """
        alpha = dt / (self.LEAD_FILTER_S + dt)
        self._hand_rate += alpha * (jacobian @ step / dt - self._hand_rate)
        lead_time = np.array([IMPEDANCE_LINEAR_LEAD_S] * 3 + [IMPEDANCE_ANGULAR_LEAD_S] * 3)

        if not self.impedance or not np.any(lead_time > 0.0):
            self.lead, self.sent = np.zeros(6), self.command
            return

        self.lead = lead_time * self._hand_rate
        unbounded = (np.full(7, -np.inf), np.full(7, np.inf))
        # 토크 한도 ÷ 강성보다 더 앞서면 토크만 포화된다. URDF 속도로만 묶었더니 limit_x에서 54°, limit_z에서 36°까지 앞섰다(12/16).
        max_lead = np.minimum(self.velocity_limit * lead_time.max(), np.asarray(ARM_TORQUE_LIMIT) / np.asarray(ARM_STIFFNESS))
        box = self.step_box(self.command, self.lower, self.upper, max_lead, unbounded)
        self.sent = self.command + self.solve(jacobian, self.lead, box, None, 0.0)

    def engaged_filters(self):
        """이번 주기에 실제로 명령을 바꾼 필터 이름 (모니터용)."""
        trace = self.trace
        # 굽혀 빼기는 arm_3 상하한을 바꿔 쓰므로, 그때 arm_3에 걸린 것은 관절 한도 감속으로 세지 않는다.
        causes = {cause for joint, _, cause in trace["bounds"] if not (trace["retract"] and joint == 3)}
        checks = {
            "joint_speed_cap": FILTERS["joint_speed_cap"] and trace["speed_ratio"] > 1.0,
            "accel_limit": trace["accel_active"] > 0 or trace["accel_clip"] > 1e-9,
            "joint_limit_slowdown": any(cause < 7 for cause in causes),
            "singular_damping": trace["damping"] > 0.0,
            "singular_slowdown": any(7 <= cause < 10 for cause in causes),
            "elbow_retract": trace["retract"] > 0,
            "posture": trace["swivel"] > 0,
            "settle": trace["settled"],
            "joint_lead": self.LEAD_CAUSE in causes,
        }
        return {name for name, engaged in checks.items() if engaged}

    def _settle(self, moving, current, dt):
        """목표가 멈춘 채 기한이 지나는 주기에 목표를 지금 명령 자세로 바꾼다. 목표가 움직이는 동안은 기한을 다시 잡는다."""
        left = self.pose_error(self.target, current, np.inf, np.inf)

        if moving:
            travel = max(np.linalg.norm(left[:3]) / LINEAR_VELOCITY, np.linalg.norm(left[3:]) / ANGULAR_VELOCITY)
            self._settle_time_left = travel + self.SETTLE_TIME_S
            self._settled = False
            return

        before = self._settle_time_left
        self._settle_time_left = before - dt

        if not before > 0.0 >= before - dt:
            return

        if np.linalg.norm(left[:3]) > self.SETTLE_LOG_ERROR[0] or np.linalg.norm(left[3:]) > self.SETTLE_LOG_ERROR[1]:
            self._settled = True
            self.say(
                f"{self.name} 목표에 닿지 못해 지금 자세에서 멈춥니다 "
                f"(남은 거리 {1000 * np.linalg.norm(left[:3]):.1f} mm, {np.degrees(np.linalg.norm(left[3:])):.1f}°)."
            )

        self.target = current.copy()

    def _swivel_request(self, jacobian, angles, rates, dt):
        """팔 모양 비용이 줄어드는 쪽으로 바꿀 (돌림각 자코비안 (7,), 이번 주기 돌림각 변화량). 정할 수 없으면 None."""
        points, point_jacobians = self.kinematics.arm_points(self.side)
        angle = self.swivel_angle(*points)

        if angle is None or self._swivel_reference is None:
            return None

        row = self.swivel_jacobian(points, point_jacobians)
        q = self.command
        gradient = IK_MARGIN_WEIGHT * self.margin_gradient(q, self.lower, self.upper, angles, rates)
        gradient += 2.0 * IK_SWIVEL_READY_WEIGHT * self.wrap_angle(angle - self._swivel_reference) * row
        gradient += 2.0 * IK_COMFORT_RANGE_WEIGHT * self.range_excess(q, self.comfort_ranges)
        rise = points[1][2] - points[0][2] - self._elbow_rise_reference

        if rise > 0.0:
            gradient += (
                2.0 * IK_ELBOW_RISE_WEIGHT * rise / self.ELBOW_RISE_SCALE_M**2
                * (point_jacobians[1][2] - point_jacobians[0][2])
            )

        # 손을 안 바꾸는 관절 방향으로 잰 비용 기울기를 돌림각 기준으로 바꾼다.
        nullspace = np.linalg.svd(jacobian)[2][-1]
        rate = row @ nullspace

        if abs(rate) < 1e-3:
            return row, 0.0

        speed = np.clip(-self.POSTURE_GAIN * (gradient @ nullspace) / rate, -IK_SWIVEL_SPEED_RAD_S, IK_SWIVEL_SPEED_RAD_S)
        return row, dt * float(speed)

    def _retract_elbow(self, moving, current, error, max_position_step, dt, step_lower, step_upper):
        """팔꿈치가 상한까지 IK_LIMIT_MARGIN_RAD 안이고 손을 어깨 쪽으로 당기면, arm_3를 굽히는 값으로 묶고 1을 돌려준다.
        여유를 벗어난 뒤 RETRACT_RELEASE_BAND_RAD 안에서는 굽히는 최대 속도를 서서히 올리며 2를 돌려준다."""
        room = self.upper[3] - self.command[3] - IK_LIMIT_MARGIN_RAD
        band = self.RETRACT_RELEASE_BAND_RAD

        if room >= (band if self._retracting else 0.0):
            self._retracting = False
            return 0

        outward = current[:3, 3] - self.kinematics.arm_points(self.side)[0][0]
        inward = -float(error[:3] @ (outward / np.linalg.norm(outward))) if moving else 0.0

        if inward <= 0.0:
            return 0

        bend = -self.ELBOW_RETRACT_SPEED * dt * min(inward / max_position_step, 1.0)

        if room >= 0.0:
            # 경계에서 바로 풀자 IK가 arm_3를 -28→-54°/s로 뛰게 하고 손이 튀었다(11/30 limit_x).
            cap = self.JOINT_SPEED_FRACTION * self.velocity_limit[3]
            step_lower[3] = max(step_lower[3], bend * (1.0 + room / band * (cap / self.ELBOW_RETRACT_SPEED - 1.0)))
            step_upper[3] = min(step_upper[3], 0.0)
            return 2

        step_lower[3], step_upper[3] = bend, bend

        if not self._retracting:
            self._retracting = True
            self.say(f"{self.name} 팔꿈치가 거의 펴져 있어 팔꿈치를 굽히며 당깁니다.")

        return 1

    def _report_slowdown(self, reached, wanted, step, step_lower, step_upper, lower_cause, upper_cause):
        """입력 방향으로 거의 못 가면, 상하한에 걸린 관절로 어느 한도·특이점 때문인지 한 번 알린다."""
        if wanted @ wanted < 0.01:  # 목표 거리가 한 주기 최대 이동의 10%도 안 되면 판단하지 않는다
            return

        progress = reached @ wanted / (wanted @ wanted)

        if progress < self.SLOWDOWN_LOG_SCALE and not self._slowed:
            at_lower = np.flatnonzero(np.isclose(step, step_lower, atol=1e-9))
            at_upper = np.flatnonzero(np.isclose(step, step_upper, atol=1e-9))
            causes = sorted({self.CAUSES[i] for i in [*lower_cause[at_lower], *upper_cause[at_upper]]})

            if causes:
                self._slowed = True
                self.say(f"{self.name} {', '.join(causes)}에 가까워 그 방향으로 느려집니다. 반대쪽으로는 그대로 움직입니다.")
        elif progress > self.SLOWDOWN_RELEASE_SCALE:
            self._slowed = False

    @classmethod
    def approach_bounds(cls, q, lower, upper, pair_angles, pair_rates, dt):
        """경계에 다가가는 속도 ≤ GOVERNOR_RATE × 남은 거리가 되게 하는 한 주기 관절 변화량 (하한, 상한, 하한 원인, 상한 원인).

        원인 번호: 0~6 관절 한도, 7~9 회전축 쌍(0-2, 2-4, 4-6). 멀어지는 움직임은 막지 않는다.
        해 전체의 속도를 줄였더니 한도 앞에서 팔이 갇혀(11/19 기록, 뒤로 1초에 1 mm) 관절별로 건다.
        """
        rate = cls.GOVERNOR_RATE * dt
        step_lower, step_upper = np.full(len(q), -np.inf), np.full(len(q), np.inf)
        lower_cause, upper_cause = np.arange(len(q)), np.arange(len(q))

        if FILTERS["joint_limit_slowdown"]:
            step_lower = -rate * np.maximum(q - lower, 0.0)
            step_upper = rate * np.maximum(upper - q, 0.0)

        if not FILTERS["singular_slowdown"]:
            return step_lower, step_upper, lower_cause, upper_cause

        for pair, ((_, trigger, _), angle, change) in enumerate(zip(cls.SINGULAR_PAIRS, pair_angles, pair_rates)):
            if abs(change) < 1e-9:
                continue

            allowed = rate * angle / abs(change)  # 트리거 관절이 사이 각을 줄이는 쪽으로 갈 수 있는 최대

            if change > 0.0 and -allowed > step_lower[trigger]:
                step_lower[trigger], lower_cause[trigger] = -allowed, len(q) + pair
            elif change < 0.0 and allowed < step_upper[trigger]:
                step_upper[trigger], upper_cause[trigger] = allowed, len(q) + pair

        return step_lower, step_upper, lower_cause, upper_cause

    @staticmethod
    def lead_bounds(q, actual, max_lead):
        """관절 명령 q가 실제 각보다 max_lead 넘게 앞서지 않게 하는 변화량 범위. 돌아오는 쪽은 막지 않는다."""
        return np.minimum(actual - max_lead - q, 0.0), np.maximum(actual + max_lead - q, 0.0)

    @classmethod
    def acceleration_bounds(cls, previous_step, max_change):
        """limit_acceleration이 허용하는 이번 주기 관절 변화량 범위 (하한, 상한)."""
        lower = previous_step - np.where(previous_step > 0.0, cls.DECELERATION_FACTOR, 1.0) * max_change
        upper = previous_step + np.where(previous_step < 0.0, cls.DECELERATION_FACTOR, 1.0) * max_change
        return lower, upper

    @classmethod
    def limit_acceleration(cls, step, previous_step, max_change):
        """관절 속도 변화를 한 주기 max_change [rad]까지로 제한한다. 느려지는 쪽은 DECELERATION_FACTOR배까지 허용한다."""
        change = step - previous_step
        slowing = np.sign(change) == -np.sign(previous_step)
        allowed = np.where(slowing, cls.DECELERATION_FACTOR * max_change, max_change)
        return previous_step + np.clip(change, -allowed, allowed)

    @classmethod
    def step_box(cls, q, lower, upper, max_step, step_bounds):
        """관절 한도·최대 변화량·step_bounds를 합친 한 주기 관절 변화량의 (하한, 상한). 이미 한도 밖이면 안쪽으로만 간다."""
        step_lower = np.maximum(np.minimum(lower - q, 0.0), -max_step)
        step_upper = np.minimum(np.maximum(upper - q, 0.0), max_step)
        step_lower = np.maximum(step_lower, step_bounds[0])
        step_upper = np.maximum(np.minimum(step_upper, step_bounds[1]), step_lower + cls.MIN_STEP_WIDTH)
        return step_lower, step_upper

    @classmethod
    def solve(cls, jacobian, error, box, swivel, damping):
        """error만큼 TCP를 옮기는 관절 변화량 [rad]. jacobian은 6×7 ([선속도; 각속도], base 방향)."""
        weights = np.array([cls.POSITION_WEIGHT] * 3 + [cls.ROTATION_WEIGHT] * 3)
        matrix = np.vstack([weights[:, None] * jacobian, np.diag(np.asarray(IK_POSTURE_WEIGHT, dtype=float) + damping)])
        vector = np.concatenate([weights * error, np.zeros(jacobian.shape[1])])

        if swivel is not None:
            row, change = swivel
            matrix = np.vstack([matrix, cls.SWIVEL_WEIGHT * row[None, :]])
            vector = np.append(vector, cls.SWIVEL_WEIGHT * change)

        return lsq_linear(matrix, vector, bounds=box, method="bvls").x

    @classmethod
    def solve_prioritized(cls, jacobian, error, box, scale, swivel, damping):
        """손 목표가 먼저인 IK. (관절 변화량, 돌림각 항을 버렸는지).

        돌림각 항이 손 이동을 PRIORITY_TOLERANCE 넘게 바꾸면 낼 수 있는 만큼으로 잘라 다시 풀고, 그래도 넘으면 버린다.
        """
        task = cls.solve(jacobian, error, box, None, damping)

        if swivel is None:
            return task, False

        row, change = swivel

        for limited in (False, True):
            # 처음부터 자르면 낼 수 있는 범위가 점이 돼 free_z에서 arm_6이 40°/s 되돌았다(12/07).
            request = cls.reachable_swivel(jacobian, task, row, change, box) if limited else change
            full = cls.solve(jacobian, error, box, (row, request), damping)

            if np.linalg.norm(jacobian @ (full - task) / scale) <= cls.PRIORITY_TOLERANCE:
                return full, False

        return task, True

    @staticmethod
    def reachable_swivel(jacobian, task, row, change, box):
        """돌림각 변화량을, 해 task에서 손을 안 바꾸는 방향으로 상하한 안에서 낼 수 있는 범위로 자른다."""
        nullspace = np.linalg.svd(jacobian)[2][-1]
        low, high = -np.inf, np.inf

        for n, value, lo, hi in zip(nullspace, task, *box):
            if abs(n) > 1e-9:
                a, b = (lo - value) / n, (hi - value) / n
                low, high = max(low, min(a, b)), min(high, max(a, b))

        base, rate = float(row @ task), float(row @ nullspace)

        if not np.isfinite(low) or not np.isfinite(high) or low > high:
            return base

        ends = sorted((base + low * rate, base + high * rate))
        return float(np.clip(change, ends[0], ends[1]))

    @staticmethod
    def pose_error(target, current, max_position, max_rotation):
        """current에서 target까지의 [위치 m, 회전 벡터 rad] (base 기준). 한 주기에 갈 거리(max_*)를 넘으면 그만큼으로 줄인다."""
        position = target[:3, 3] - current[:3, 3]
        rotation = Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()

        for part, limit in ((position, max_position), (rotation, max_rotation)):
            norm = np.linalg.norm(part)

            if norm > limit:
                part *= limit / norm

        return np.concatenate([position, rotation])

    @classmethod
    def axis_pair_angles(cls, axes):
        """SINGULAR_PAIRS마다 회전축 a, b 사이 각 [rad] (0~π/2)와 트리거 관절이 돌 때 그 각의 변화율. axes: 3×7 회전축."""
        axes = np.asarray(axes, dtype=float) / np.linalg.norm(axes, axis=0)
        angles, rates = [], []

        for a, trigger, b in cls.SINGULAR_PAIRS:
            cos = float(axes[:, a] @ axes[:, b])
            angle = np.arccos(min(abs(cos), 1.0))
            dcos = float(axes[:, a] @ np.cross(axes[:, trigger], axes[:, b]))  # d(a·b)/dq = a·(트리거 축 × b)
            angles.append(angle)
            rates.append(-np.sign(cos) * dcos / max(np.sin(angle), 1e-9))

        return np.array(angles), np.array(rates)

    @classmethod
    def margin_gradient(cls, q, lower, upper, pair_angles, pair_rates):
        """여유 비용 Σ(1 - 남은 거리/여유)²의 관절 기울기 (7,). 여유 밖이면 0이다."""
        to_upper = np.clip(1.0 - (upper - q) / IK_LIMIT_MARGIN_RAD, 0.0, None)
        to_lower = np.clip(1.0 - (q - lower) / IK_LIMIT_MARGIN_RAD, 0.0, None)
        gradient = 2.0 * (to_upper - to_lower) / IK_LIMIT_MARGIN_RAD

        for (_, trigger, _), angle, rate in zip(cls.SINGULAR_PAIRS, pair_angles, pair_rates):
            closeness = max(1.0 - angle / IK_SINGULAR_MARGIN_RAD, 0.0)
            gradient[trigger] -= 2.0 * closeness * rate / IK_SINGULAR_MARGIN_RAD

        return gradient

    @classmethod
    def side_ranges(cls, ranges_deg, side):
        """오른팔 기준 {관절 번호: [하한, 상한] deg}를 그 팔 기준 {관절 번호: (하한, 상한) rad}로 바꾼다."""
        result = {}

        for joint, (lower, upper) in ranges_deg.items():
            lower, upper = np.radians(lower), np.radians(upper)
            result[joint] = (-upper, -lower) if side == "left" and joint in cls.MIRRORED_JOINTS else (lower, upper)

        return result

    @staticmethod
    def range_excess(q, ranges):
        """관절마다 범위를 벗어난 양 [rad]. 상한 위는 +, 하한 아래는 -, 안이면 0."""
        excess = np.zeros(len(q))

        for joint, (lower, upper) in ranges.items():
            excess[joint] = max(q[joint] - upper, 0.0) + min(q[joint] - lower, 0.0)

        return excess

    @staticmethod
    def wrap_angle(angle):
        return float((angle + np.pi) % (2.0 * np.pi) - np.pi)

    @staticmethod
    def swivel_angle(shoulder, elbow, wrist):
        """어깨→손목 축 둘레에서 팔꿈치가 있는 각 [rad]. 0은 위(base +z) 쪽. 축이 거의 수직이면 None."""
        axis = np.asarray(wrist, dtype=float) - shoulder
        axis /= np.linalg.norm(axis)
        up = np.array([0.0, 0.0, 1.0]) - axis[2] * axis

        if np.linalg.norm(up) < 1e-3:
            return None

        up /= np.linalg.norm(up)
        out = np.asarray(elbow, dtype=float) - shoulder
        out -= (out @ axis) * axis
        return float(np.arctan2(axis @ np.cross(up, out), up @ out))

    @classmethod
    def swivel_jacobian(cls, points, point_jacobians, step=1e-6):
        """돌림각의 관절 미분 (7,). points: (어깨, 팔꿈치, 손목), point_jacobians: 각 점의 3×7 위치 자코비안."""
        base = cls.swivel_angle(*points)
        columns = []

        for joint in range(point_jacobians[0].shape[1]):
            moved = [p + step * jacobian[:, joint] for p, jacobian in zip(points, point_jacobians)]
            columns.append(cls.wrap_angle(cls.swivel_angle(*moved) - base) / step)

        return np.array(columns)


class Kinematics:
    """한 관절 자세에서 두 팔의 TCP 자세·자코비안을 계산한다. set_q() 뒤에 쓴다."""

    def __init__(self, dynamics, model):
        self._dynamics = dynamics
        self.arm_idx = {"right": model.right_arm_idx, "left": model.left_arm_idx}
        # 링크 번호: 0 base, 1·2 ee(오른팔, 왼팔), 그 뒤로 팔마다 SWIVEL_LINKS 3개
        self.state = dynamics.make_state(
            ["base", *EE_LINKS.values(), *(f"link_{side}_{link}" for side in SIDES for link in SWIVEL_LINKS)],
            model.robot_joint_names,
        )
        self._tcp = np.eye(4)
        self._tcp[:3, 3] = TCP_OFFSET_M

    def set_q(self, q):
        self.state.set_q(q)
        self._dynamics.compute_forward_kinematics(self.state)

    def _pose(self, index):
        return np.array(self._dynamics.compute_transformation(self.state, 0, index))

    def _body_jacobian(self, side, index):
        return np.asarray(self._dynamics.compute_body_jacobian(self.state, 0, index))[:, self.arm_idx[side]]

    def tcp(self, side):
        """base 기준 TCP 자세 4x4."""
        return self._pose(SIDES.index(side) + 1) @ self._tcp

    def jacobian(self, side):
        """TCP 자코비안 6×7 ([선속도; 각속도], base 방향). SDK body 자코비안([ee 각속도; ee 원점 속도])을 바꾼 것이다."""
        index = SIDES.index(side) + 1
        rotation = self._pose(index)[:3, :3]
        body = self._body_jacobian(side, index)
        angular = rotation @ body[:3]
        # TCP 속도 = ee 원점 속도 + 각속도 × (ee 원점 → TCP)
        linear = rotation @ body[3:] + np.cross(angular.T, rotation @ np.asarray(TCP_OFFSET_M, dtype=float)).T
        return np.vstack([linear, angular])

    def arm_points(self, side):
        """어깨·팔꿈치·손목 위치(base 기준)와 각 점의 3×7 위치 자코비안."""
        first = 1 + len(SIDES) + SIDES.index(side) * len(SWIVEL_LINKS)
        points, jacobians = [], []

        for index in range(first, first + len(SWIVEL_LINKS)):
            pose = self._pose(index)
            points.append(pose[:3, 3])
            jacobians.append(pose[:3, :3] @ self._body_jacobian(side, index)[3:])

        return points, jacobians


class Gripper:
    """SDK 35번 예제처럼 /dev/rby1_gripper를 직접 쓴다. 로봇 UPC에서만 열리고, connect()의 homing에서 손가락이 양 끝까지 움직인다."""

    IDS = {"right": 0, "left": 1}
    BAUD_RATE = 2_000_000
    HOMING_TORQUE = 0.3
    HOLD_TORQUE = 5.0
    LOOP_PERIOD_S = 0.1
    HOMING_STILL_COUNT = 30  # 엔코더가 멈춘 주기가 이만큼 쌓이면 끝으로 본다 (35번 예제 값)
    HOMING_TIMEOUT_S = 15.0

    def __init__(self):
        self._bus = None
        self._ids = list(self.IDS.values())
        self._min_q = np.full(len(self._ids), np.inf)
        self._max_q = np.full(len(self._ids), -np.inf)
        self._target_q = None
        self._lock = threading.Lock()
        self._running = False
        self._thread = None

    def connect(self):
        self._bus = rby.DynamixelBus(upc.GripperDeviceName)

        if not self._bus.open_port():
            raise RuntimeError(
                f"그리퍼 포트를 열지 못했습니다: {upc.GripperDeviceName}. 그리퍼가 없거나 로봇 UPC가 아니면 --no_gripper로 실행하세요."
            )

        if not self._bus.set_baud_rate(self.BAUD_RATE):
            raise RuntimeError("그리퍼 baud rate를 설정하지 못했습니다.")

        self._bus.set_torque_constant([1.0] * len(self._ids))

        for side, dev_id in self.IDS.items():
            if not self._bus.ping(dev_id):
                raise RuntimeError(f"{SIDE_NAMES[side]} 그리퍼(Dynamixel ID {dev_id})가 응답하지 않습니다.")

        self._bus.group_sync_write_torque_enable([(i, 1) for i in self._ids])
        self._home()
        self._set_mode(rby.DynamixelBus.CurrentBasedPositionControlMode)
        self._bus.group_sync_write_send_torque([(i, self.HOLD_TORQUE) for i in self._ids])
        self.set_closed({side: False for side in self.IDS})
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _set_mode(self, mode):
        self._bus.group_sync_write_torque_enable([(i, 0) for i in self._ids])
        self._bus.group_sync_write_operating_mode([(i, mode) for i in self._ids])
        self._bus.group_sync_write_torque_enable([(i, 1) for i in self._ids])

    def _home(self):
        """양 방향으로 밀어 엔코더가 멈춘 곳을 이동 범위로 삼는다. 멈춘 주기는 누적으로 센다(연속이면 끝에서 흔들릴 때 안 끝난다)."""
        self._set_mode(rby.DynamixelBus.CurrentControlMode)
        q = np.zeros(len(self._ids))

        for direction in (1.0, -1.0):
            previous = None
            still = 0
            deadline = time.monotonic() + self.HOMING_TIMEOUT_S

            while still < self.HOMING_STILL_COUNT:
                if time.monotonic() > deadline:
                    self._bus.group_sync_write_send_torque([(i, 0.0) for i in self._ids])
                    raise RuntimeError(
                        f"그리퍼 homing이 {self.HOMING_TIMEOUT_S:.0f}초 안에 끝나지 않았습니다 "
                        f"(방향 {direction:+.0f}, 엔코더 {q.round(3).tolist()})."
                    )

                self._bus.group_sync_write_send_torque([(i, self.HOMING_TORQUE * direction) for i in self._ids])
                read = self._bus.group_fast_sync_read_encoder(self._ids)

                if read is not None:
                    for dev_id, encoder in read:
                        q[self._ids.index(dev_id)] = encoder

                self._min_q = np.minimum(self._min_q, q)
                self._max_q = np.maximum(self._max_q, q)

                if previous is not None and np.array_equal(previous, q):
                    still += 1

                previous = q.copy()
                time.sleep(0.1)

        self._bus.group_sync_write_send_torque([(i, 0.0) for i in self._ids])

        if not np.all(self._max_q > self._min_q):
            raise RuntimeError("그리퍼 homing에서 이동 범위를 얻지 못했습니다.")

    def set_closed(self, closed):
        """closed: 팔 → bool. 실물은 닫힘이 max 엔코더, 열림이 min 엔코더다. 열 때는 MAX_GRIPPER_OPEN만큼만 벌린다."""
        opening = np.array([0.0 if closed[side] else MAX_GRIPPER_OPEN / 1000.0 for side in self.IDS])

        with self._lock:
            self._target_q = self._max_q - opening * (self._max_q - self._min_q)

    def _loop(self):
        while self._running:
            with self._lock:
                target = self._target_q

            self._bus.group_sync_write_send_position([(dev_id, q) for dev_id, q in zip(self._ids, target.tolist())])
            time.sleep(self.LOOP_PERIOD_S)

    def disconnect(self):
        self._running = False

        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

        if self._bus is not None:
            # DynamixelBus(SDK 0.10)에는 close_port가 없다. 토크만 끄고 객체를 놓는다.
            try:
                self._bus.group_sync_write_torque_enable([(i, 0) for i in self._ids])
            finally:
                self._bus = None


class RobotStopped(RuntimeError):
    """로봇이 스스로 제어를 끝냈다(관절 상태 이상 등). reinitialize()로 다시 시작할 수 있다."""


class Robot:
    """RB-Y1 연결·레디자세·텔레옵 명령. step()마다 입력을 손 목표로 쌓고 IK를 풀어 관절 명령을 스트림으로 보낸다."""

    COLLISION_QUERY_COUNT = 5
    READY_NEAR_LINK_M = 0.01  # 레디자세 검사: 링크 사이가 이보다 가까우면 경고
    READY_NEAR_LIMIT_RAD = np.radians(5.0)  # 레디자세 검사: 한도까지 이보다 가까우면 경고
    # 레디자세 검사: 자코비안 최소 특이값이 이보다 작으면 특이점 근처 (팔꿈치 -29°에서 0.027, 기본 레디 0.172)
    READY_MIN_SIGMA = 0.05

    def __init__(self, address, impedance, use_gripper, say=print):
        self.address = address
        self.impedance = impedance
        self.use_gripper = use_gripper
        self.say = say
        self._robot = None
        self._model = None
        self._stream = None
        self._gripper = None
        self._gripper_closed = None
        self._actual = None  # 실제 관절 자세의 Kinematics
        self._command = None  # 관절 명령 자세의 Kinematics
        self.arms = None  # 팔 → ArmIk
        self.q = None
        self.last_cycle = None  # 모니터·실행 기록용: 이번 주기에 보낸 값과 읽은 값

    def connect(self):
        self._robot = rby.create_robot(self.address, self._detect_model())

        if not self._robot.connect():
            raise ConnectionError(f"로봇에 연결하지 못했습니다: {self.address}")

        self._setup_model()
        self._check_ready_pose()
        self.say("충돌 감지는 없습니다. 팔끼리·몸통과 부딪혀도 막지 않습니다.")
        self._power_on(UNLIMITED_MODE)

        if self.use_gripper:
            self.say("그리퍼 homing 중 (손가락이 양 끝까지 움직입니다)")
            self._ensure_tool_flange_12v()
            self._gripper = Gripper()
            self._gripper.connect()

        self.return_to_ready()

    def _detect_model(self):
        """로봇 정보에서 모델(a/m)을 읽는다."""
        probe = rby.create_robot_a(self.address)

        try:
            if not probe.connect(max_retries=1, timeout_ms=3000):
                raise ConnectionError(f"로봇에 연결하지 못했습니다: {self.address}")

            name = probe.get_robot_info().robot_model_name.strip().lower()
        finally:
            with suppress(Exception):
                probe.disconnect()

        if name[:1] not in SUPPORTED_MODELS:
            raise ValueError(f"지원하지 않는 로봇 모델입니다: {name!r} (A, M만 지원)")

        return name[:1]

    def _setup_model(self):
        """관절 한도를 좁힌 URDF로 계산용 모델을 만든다. 로봇 쪽 모델과 한도는 바꾸지 않는다."""
        self._model = self._robot.model()
        urdf = self.narrow_joint_limits(
            self._robot.get_robot_model(),
            {
                **{f"{side}_arm_3": ELBOW_LIMIT_RAD for side in SIDES},
                "right_arm_2": (None, ARM_2_INWARD_LIMIT_RAD),
                "left_arm_2": (-ARM_2_INWARD_LIMIT_RAD, None),
            },
        )
        dynamics = type(self._robot.get_dynamics())(rby.dynamics.load_robot_from_urdf_data(urdf, "base"))
        self._dynamics = dynamics
        self._actual = Kinematics(dynamics, self._model)
        self._command = Kinematics(dynamics, self._model)
        state = self._actual.state
        self._lower = np.asarray(dynamics.get_limit_q_lower(state))
        self._upper = np.asarray(dynamics.get_limit_q_upper(state))
        velocity = np.asarray(dynamics.get_limit_qdot_upper(state))
        acceleration = np.asarray(dynamics.get_limit_qddot_upper(state)) * ACCELERATION_LIMIT_SCALING
        self.arms = {
            side: ArmIk(side, self._command, (self._lower[idx], self._upper[idx]), velocity[idx], acceleration[idx],
                        self.impedance, self.say)
            for side, idx in self._actual.arm_idx.items()
        }

    @staticmethod
    def narrow_joint_limits(urdf, limits):
        """URDF 문자열에서 limits({관절 이름: (하한, 상한) [rad], None이면 그대로})의 관절 한도를 좁힌다. 넓히면 거부한다."""
        root = ElementTree.fromstring(urdf)

        for name, (lower, upper) in limits.items():
            limit = root.find(f"joint[@name='{name}']/limit")

            if limit is None:
                raise ValueError(f"URDF에 관절 한도가 없습니다: {name}")

            original = float(limit.get("lower")), float(limit.get("upper"))
            lower = original[0] if lower is None else lower
            upper = original[1] if upper is None else upper

            if not original[0] <= lower < upper <= original[1]:
                raise ValueError(f"{name} 한도 [{lower}, {upper}]가 URDF 원래 한도 {list(original)} 안의 좁힌 범위가 아닙니다.")

            limit.set("lower", repr(float(lower)))
            limit.set("upper", repr(float(upper)))

        return ElementTree.tostring(root, encoding="unicode")

    def _check_ready_pose(self):
        """READY_POSE_DEG를 움직이기 전에 검사한다. 한도 밖이거나 링크가 겹치면 멈추고, 위험하면 경고만 남긴다."""
        q = np.asarray(self._robot.get_state().position, dtype=float).copy()
        q[self._model.torso_idx] = np.deg2rad(READY_POSE_DEG["torso"])

        for side in SIDES:
            q[self._actual.arm_idx[side]] = np.deg2rad(READY_POSE_DEG[f"{side}_arm"])

        self._actual.set_q(q)
        joints = [(f"몸통 torso_{n}", j) for n, j in enumerate(self._model.torso_idx)]
        joints += [(f"{SIDE_NAMES[side]} arm_{n}", j) for side in SIDES for n, j in enumerate(self._actual.arm_idx[side])]
        invalid, risky = [], []

        for name, j in joints:
            margin = min(self._upper[j] - q[j], q[j] - self._lower[j])

            if margin < 0.0:
                limits = f"[{np.degrees(self._lower[j]):.0f}°, {np.degrees(self._upper[j]):.0f}°]"
                invalid.append(f"{name} {np.degrees(q[j]):.0f}°가 한도 {limits} 밖")
            elif margin < self.READY_NEAR_LIMIT_RAD and not name.startswith("몸통"):
                risky.append(f"{name} {np.degrees(q[j]):.0f}°가 한도까지 {np.degrees(margin):.0f}°")

        for side in SIDES:
            jacobian = self._actual.jacobian(side)
            sigma_min = np.linalg.svd(jacobian, compute_uv=False)[-1]

            for (a, _, b), angle in zip(ArmIk.SINGULAR_PAIRS, ArmIk.axis_pair_angles(jacobian[3:])[0]):
                if angle < IK_SINGULAR_MARGIN_RAD:
                    risky.append(f"{SIDE_NAMES[side]} 회전축 {a}-{b} 사이 {np.degrees(angle):.0f}°로 특이점에 가까움")

            if sigma_min < self.READY_MIN_SIGMA:
                risky.append(f"{SIDE_NAMES[side]} 자코비안 최소 특이값 {sigma_min:.3f}로 특이점에 가까움")

        for pair in self._dynamics.detect_collisions_or_nearest_links(self._actual.state, self.COLLISION_QUERY_COUNT):
            if pair.distance <= 0.0:
                invalid.append(f"{pair.link1}와 {pair.link2}가 겹침")
            elif pair.distance < self.READY_NEAR_LINK_M:
                risky.append(f"{pair.link1}와 {pair.link2} 사이 {pair.distance * 1000:.0f} mm")

        if invalid:
            raise ValueError("레디자세(READY_POSE_DEG)가 유효하지 않아 로봇을 움직이지 않습니다: " + "; ".join(invalid))

        if risky:
            self.say("주의: 레디자세(READY_POSE_DEG)가 위험할 수 있습니다: " + "; ".join(risky))

    def _power_on(self, unlimited):
        robot = self._robot
        robot.reset_fault_control_manager()

        if not robot.is_power_on(".*") and not robot.power_on(".*"):
            raise RuntimeError("전원을 켜지 못했습니다.")

        if not robot.is_servo_on(".*") and not robot.servo_on(".*"):
            raise RuntimeError("서보를 켜지 못했습니다.")

        robot.reset_fault_control_manager()

        if not robot.enable_control_manager(unlimited_mode_enabled=unlimited):
            raise RuntimeError("control manager를 켜지 못했습니다.")

    def _tool_flange_voltage(self, side):
        return int(getattr(self._robot.get_state(), f"tool_flange_{side}").output_voltage)

    def _ensure_tool_flange_12v(self):
        """그리퍼 전원(툴 플랜지)을 12V로 맞춘다. 다른 전압으로 켜져 있으면 homing이 안 되던 문제가 있어 끈 뒤 켠다."""
        changed = False

        for side in SIDES:
            name = SIDE_NAMES[side]
            voltage = self._tool_flange_voltage(side)

            if voltage == 12:
                continue

            self.say(f"{name} 툴 플랜지: 지금 {voltage}V, 12V로 켭니다.")

            if voltage != 0:
                if not self._robot.set_tool_flange_output_voltage(side, 0):
                    raise RuntimeError(f"{name} 툴 플랜지 전원을 끄지 못했습니다.")

                time.sleep(0.5)

            if not self._robot.set_tool_flange_output_voltage(side, 12):
                raise RuntimeError(f"{name} 툴 플랜지를 12V로 켜지 못했습니다.")

            deadline = time.monotonic() + 2.0

            while self._tool_flange_voltage(side) != 12:
                if time.monotonic() > deadline:
                    raise RuntimeError(
                        f"{name} 툴 플랜지가 2초 안에 12V가 되지 않았습니다 (지금 {self._tool_flange_voltage(side)}V)."
                    )

                time.sleep(0.1)

            changed = True

        # 전원을 바꿨으면 그리퍼 모터가 켜질 때까지 잠시 기다린다. (공식 lerobot-robot-rby1과 같은 0.5초)
        if changed:
            time.sleep(0.5)

    def return_to_ready(self):
        """스트림을 멈추고 레디자세로 이동한 뒤, 그 자세를 목표로 스트림을 다시 연다."""
        if self._stream is not None and not self._stream.is_done():
            self._stream.cancel()

        # 취소된 제어는 로봇 쪽에서 약 0.1초 남고, 그 사이 보낸 명령은 거부된다. 끝날 때까지 기다린다.
        if not self._robot.wait_for_control_ready(2000):
            raise RuntimeError("로봇 제어가 2초 안에 비지 않아 레디자세로 갈 수 없습니다.")

        self._stream = None
        self._move_to_ready()
        self._read_state()

        for side, arm in self.arms.items():
            arm.start(self.q[self._actual.arm_idx[side]], self._actual.tcp(side))

        self._pushing = {side: False for side in SIDES}
        self._set_command_state()

        for arm in self.arms.values():
            arm.set_reference()

        self._stream = self._robot.create_command_stream(priority=1)

    def _move_to_ready(self):
        """레디자세로 관절 위치 이동하고 끝날 때까지 기다린다. Ctrl+C면 이동을 취소한다."""
        def joint(name):
            return (
                rby.JointPositionCommandBuilder()
                .set_position(np.deg2rad(READY_POSE_DEG[name]))
                .set_minimum_time(READY_MINIMUM_TIME_S)
            )

        handler = self._robot.send_command(rby.RobotCommandBuilder().set_command(
            rby.ComponentBasedCommandBuilder().set_body_command(
                rby.BodyComponentBasedCommandBuilder()
                .set_torso_command(joint("torso"))
                .set_right_arm_command(joint("right_arm"))
                .set_left_arm_command(joint("left_arm"))
            )
        ))

        try:
            while not handler.wait_for(100):
                pass
        except BaseException:
            handler.cancel()
            raise

        feedback = handler.get()

        if feedback.finish_code != rby.RobotCommandFeedback.FinishCode.Ok:
            raise RuntimeError(f"레디자세 이동이 끝나지 않았습니다: {feedback.finish_code}")

    def reinitialize(self):
        """제어가 멈춘 뒤 fault를 지우고 control manager를 unlimited로 켠 다음 레디자세로 돌아간다.
        관절이 한도 밖에서 멈췄으면 일반 모드로는 켜지지 않는다. unlimited는 프로그램이 끝날 때까지 유지한다."""
        if self._stream is not None and not self._stream.is_done():
            self._stream.cancel()

        self._stream = None
        self._power_on(unlimited=True)
        self.return_to_ready()

    def _read_state(self):
        self.q = np.asarray(self._robot.get_state().position, dtype=float)
        self._actual.set_q(self.q)

    def _set_command_state(self):
        """명령 쪽 Kinematics를 지금 관절 명령(몸통 등은 실제 각도)으로 맞춘다."""
        q = self.q.copy()

        for side, arm in self.arms.items():
            q[self._actual.arm_idx[side]] = arm.command

        self._command.set_q(q)

    def step(self, twists, gripper_closed, dt):
        """twists(팔 → base 기준 입력 -1~1)만큼 dt [s] 동안 손 목표를 옮기고 관절 명령을 한 번 보낸다."""
        self._read_state()
        actuals = {side: self._actual.tcp(side) for side in SIDES}
        lead = (
            (IMPEDANCE_MAX_TARGET_LEAD_M, IMPEDANCE_MAX_TARGET_LEAD_RAD) if self.impedance
            else (MAX_TARGET_LEAD_M, MAX_TARGET_LEAD_RAD)
        )

        for side, arm in self.arms.items():
            # HOLD_ON_RELEASE가 False면 손을 떼도 목표를 그대로 둔다. 예전 기본값이었고, 맞추면 조금 미는 입력이 덜 갔다(6 mm → 3.8 mm).
            pushing = bool(np.any(twists[side] != 0.0))

            if pushing:
                target = self.drop_opposing_lead(arm.target, actuals[side], twists[side])
                arm.target = self.clamp_lead(self.integrate(target, twists[side], dt), actuals[side], *lead)
            elif HOLD_ON_RELEASE and self._pushing[side]:
                # 관절 명령까지 실제 각도로 맞춰 봤지만, 뗀 뒤 3~8 mm 더 나갔다 돌아오는 것은 그대로여서 되돌렸다(시뮬레이터 12/16).
                arm.target = actuals[side].copy()

            self._pushing[side] = pushing

        if self._stream.is_done():
            raise RobotStopped(self._stop_reason())

        self._set_command_state()

        for side, arm in self.arms.items():
            arm.step(self.q[self._actual.arm_idx[side]])

        try:
            self._stream.send_command(self._build_command())
        except RuntimeError as exc:
            raise RobotStopped(self._stop_reason()) from exc

        if self._gripper is not None and gripper_closed != self._gripper_closed:
            self._gripper.set_closed(gripper_closed)

        self._gripper_closed = dict(gripper_closed)
        self.last_cycle = {
            side: {
                "input": twists[side],
                "target": arm.target,
                "command": arm.command_pose,
                "actual": actuals[side],
                "q": self.q[self._actual.arm_idx[side]],
                "q_command": arm.command,
                "q_sent": arm.sent,
                "lead": arm.lead,
                "ik": arm.trace,
                "engaged": arm.engaged_filters(),
            }
            for side, arm in self.arms.items()
        }

    @staticmethod
    def _rotation_lead(target, actual):
        """실제 자세에서 목표 자세까지의 base 기준 회전 벡터."""
        return Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).as_rotvec()

    @classmethod
    def drop_opposing_lead(cls, target, actual, twist):
        """목표가 실제 자세보다 입력 반대쪽으로 앞서 있으면 그 성분을 버린다. 반대로 밀 때 쌓인 만큼 되돌리느라 안 움직이는 것을 막는다."""
        result = np.array(target, dtype=float, copy=True)
        lead = result[:3, 3] - actual[:3, 3]
        velocity, angular = twist[:3], twist[3:]

        if np.dot(velocity, lead) < 0.0:
            lead -= np.dot(lead, velocity) / np.dot(velocity, velocity) * velocity
            result[:3, 3] = actual[:3, 3] + lead

        rotation = cls._rotation_lead(result, actual)

        if np.dot(angular, rotation) < 0.0:
            rotation -= np.dot(rotation, angular) / np.dot(angular, angular) * angular
            result[:3, :3] = Rotation.from_rotvec(rotation).as_matrix() @ actual[:3, :3]

        return result

    @staticmethod
    def integrate(pose, twist, dt):
        """4x4 pose를 base 기준 입력으로 dt만큼 움직인 새 pose."""
        result = np.array(pose, dtype=float, copy=True)
        result[:3, 3] += twist[:3] * LINEAR_VELOCITY * dt
        # base 기준 회전이므로 왼쪽에서 곱한다.
        result[:3, :3] = Rotation.from_rotvec(twist[3:] * ANGULAR_VELOCITY * dt).as_matrix() @ result[:3, :3]
        return result

    @classmethod
    def clamp_lead(cls, target, actual, max_position, max_rotation):
        """목표가 실제 자세보다 max_position [m], max_rotation [rad]보다 앞서지 않게 줄인다."""
        result = np.array(target, dtype=float, copy=True)
        lead = result[:3, 3] - actual[:3, 3]
        distance = np.linalg.norm(lead)

        if distance > max_position:
            result[:3, 3] = actual[:3, 3] + lead * (max_position / distance)

        rotation = cls._rotation_lead(result, actual)
        angle = np.linalg.norm(rotation)

        if angle > max_rotation:
            result[:3, :3] = Rotation.from_rotvec(rotation * (max_rotation / angle)).as_matrix() @ actual[:3, :3]

        return result

    def _build_command(self):
        body = rby.BodyComponentBasedCommandBuilder()

        for side, arm in self.arms.items():
            builder = rby.JointImpedanceControlCommandBuilder() if self.impedance else rby.JointPositionCommandBuilder()
            builder.set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(STREAM_HOLD_TIME_S))
            builder.set_minimum_time(COMMAND_MINIMUM_TIME_S)
            builder.set_position(arm.sent)

            if self.impedance:
                builder.set_stiffness(ARM_STIFFNESS)
                builder.set_torque_limit(ARM_TORQUE_LIMIT)
                builder.set_damping_ratio(ARM_DAMPING_RATIO)

            if side == "right":
                body.set_right_arm_command(builder)
            else:
                body.set_left_arm_command(builder)

        return rby.RobotCommandBuilder().set_command(rby.ComponentBasedCommandBuilder().set_body_command(body))

    def _stop_reason(self):
        """control manager 상태와 마지막 제어 오류 메시지로 중단 원인을 만든다."""
        state = self._robot.get_control_manager_state().state
        message = "로그에서 원인을 찾지 못함"

        for entry in reversed(self._robot.get_last_log(50)):
            found = re.search(r'"message":"([^"]+)"', str(entry))

            if found:
                message = found.group(1)
                break

        return f"로봇이 제어를 중단했습니다: {message} ({state.name})"

    def disconnect(self):
        """명령 스트림을 멈추고 연결을 끊는다. 전원과 서보는 끄지 않는다."""
        try:
            if self._stream is not None and not self._stream.is_done():
                self._stream.cancel()
        finally:
            self._stream = None

            if self._gripper is not None:
                self._gripper.disconnect()
                self._gripper = None

            if self._robot is not None:
                self._robot.disconnect()
                self._robot = None


class RunLog:
    """제어 주기마다 한 줄씩 logs/teleop_<시각>.csv에 남긴다. 위치는 base 기준 [m], 방향은 회전 벡터 [rad], 관절은 [deg].

    command는 그 주기 IK를 풀기 시작할 때의 명령 자세(직전에 보낸 명령)다. ik_bounds는 상하한에 걸린 관절 "관절+/-원인"
    (원인 0~6 관절 한도, 7~9 회전축 쌍 0-2·2-4·4-6, 10 임피던스 앞섬)이다. 적용된 설정은 같은 이름의 _settings.yaml에 남긴다.
    sent_q는 로봇에 실제로 보낸 관절 각도이고, lead는 속도 보상으로 앞서 보낸 손 이동이다(꺼져 있으면 sent_q = cmd_q, lead = 0).
    """

    FLUSH_EVERY = 100

    def __init__(self, directory, settings):
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"teleop_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        # JSON은 YAML로도 읽힌다.
        self.path.with_name(f"{self.path.stem}_settings.yaml").write_text(
            json.dumps(settings, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        self._file = open(self.path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        header = ["time_s"]

        for side in SIDES:
            header += [f"{side}_raw_{key}" for key in SpaceMouse.AXES] + [f"{side}_raw_fresh"]
            header += [f"{side}_{name}_{key}" for name in ("input", "target", "command", "actual") for key in TWIST_KEYS]
            header += [f"{side}_q{index}_deg" for index in range(7)] + [f"{side}_lock", f"{side}_gripper_closed"]

        for side in SIDES:
            header += [f"{side}_cmd_q{index}_deg" for index in range(7)] + [f"{side}_ik_step{index}_dps" for index in range(7)]
            header += [f"{side}_ik_{key}" for key in (
                "sigma_min", "damping", "retract", "swivel", "speed_ratio", "accel_clip_dps", "accel_active", "accel_yield",
                "solve_ms", "bounds",
            )]
            header += [f"{side}_sent_q{index}_deg" for index in range(7)] + [f"{side}_lead_{key}" for key in TWIST_KEYS]
            header += [f"{side}_elbow_swivel_deg", f"{side}_elbow_side"]

        self._writer.writerow(header + ["events"])
        self._start = time.perf_counter()
        self._rows = 0
        self._texts = []

    def add_text(self, text):
        """다음 줄의 events 열에 붙일 로그."""
        self._texts.append(text)

    @staticmethod
    def _pose_values(pose):
        return [*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_rotvec()]

    def write(self, mouse, cycle):
        texts, self._texts = self._texts, []
        row = [f"{time.perf_counter() - self._start:.4f}"]

        for side in SIDES:
            arm = cycle[side]
            row += [f"{v:.4f}" for v in mouse.raw_axes[side]] + [int(mouse.raw_fresh[side])]
            row += [f"{v:.4f}" for v in arm["input"]]
            row += [f"{v:.5f}" for name in ("target", "command", "actual") for v in self._pose_values(arm[name])]
            row += [f"{v:.2f}" for v in np.rad2deg(arm["q"])] + [mouse.locks[side], int(mouse.gripper_closed[side])]

        for side in SIDES:
            ik = cycle[side]["ik"]
            row += [f"{v:.3f}" for v in np.rad2deg(cycle[side]["q_command"])] + [f"{v:.2f}" for v in np.rad2deg(ik["solved"])]
            row += [f"{ik['sigma_min']:.5f}", f"{ik['damping']:.2f}", ik["retract"], ik["swivel"], f"{ik['speed_ratio']:.3f}",
                    f"{np.rad2deg(ik['accel_clip']):.2f}", ik["accel_active"], ik["accel_yield"], f"{ik['solve_ms']:.3f}",
                    " ".join(f"{j}{sign}{cause}" for j, sign, cause in ik["bounds"])]
            row += [f"{v:.3f}" for v in np.rad2deg(cycle[side]["q_sent"])] + [f"{v:.5f}" for v in cycle[side]["lead"]]
            swivel = ik["elbow_swivel"]
            row += ["" if swivel is None else f"{np.degrees(swivel):.1f}", ik["elbow_side"]]

        self._writer.writerow(row + [" | ".join(repr(text) for text in texts)])
        self._rows += 1

        if self._rows % self.FLUSH_EVERY == 0:
            self._file.flush()

    def close(self):
        self._file.close()


class Monitor:
    """상태를 터미널에 MONITOR_HZ로 그리고 키 입력을 모은다. 화면이 터미널이 아니면 로그 줄만 출력한다."""

    LOG_LINES = 8
    ENGAGED_HOLD_S = 0.5  # 필터가 걸린 표시를 이만큼 남긴다 (한 주기만 걸려도 보이게)
    RED, YELLOW, GREEN, DIM, BOLD, RESET = "\033[1;31m", "\033[33m", "\033[32m", "\033[2m", "\033[1m", "\033[0m"

    def __init__(self, title):
        self.title = title
        self.stage = "준비"
        self._texts = deque(maxlen=200)
        self._keys = deque()
        self._cycle = None
        self._mouse = None
        self._engaged_at = {side: {} for side in SIDES}
        self._periods = deque(maxlen=100)
        self._running = False
        self._threads = []
        self._terminal = None  # 되돌릴 터미널 설정

    def say(self, text):
        """로그 한 줄. 화면을 그리는 중이면 아래 로그 칸에, 아니면 바로 출력한다."""
        line = f"{time.strftime('%H:%M:%S')} {text}"
        self._texts.append(line)

        if not self._running:
            print(line, flush=True)

    def update(self, cycle, mouse, period_s):
        self._cycle, self._mouse = cycle, mouse
        self._periods.append(period_s)
        now = time.monotonic()

        for side in SIDES:
            for name in cycle[side]["engaged"]:
                self._engaged_at[side][name] = now

    def pop_key(self):
        return self._keys.popleft() if self._keys else None

    def start(self):
        if sys.stdin.isatty():
            import termios
            import tty

            self._terminal = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin)  # Enter 없이 키를 받는다. Ctrl+C는 그대로 된다
            self._threads.append(threading.Thread(target=self._read_keys, daemon=True))

        if sys.stdout.isatty():
            self._running = True
            # 별도 화면으로 바꾸고, 커서를 숨기고, 긴 줄은 접지 않고 자른다.
            sys.stdout.write("\033[?1049h\033[?25l\033[?7l")
            self._threads.append(threading.Thread(target=self._draw_loop, daemon=True))

        for thread in self._threads:
            thread.start()

    def stop(self):
        """터미널을 되돌리고, 그동안의 로그를 원래 화면에 남긴다."""
        was_running, self._running = self._running, False

        if was_running:
            self._threads[-1].join(timeout=1.0)
            sys.stdout.write("\033[?7h\033[?25h\033[?1049l")
            print("\n".join(self._texts), flush=True)

        if self._terminal is not None:
            import termios

            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._terminal)
            self._terminal = None

    def _read_keys(self):
        while self._terminal is not None:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                self._keys.append(sys.stdin.read(1).lower())

    def _draw_loop(self):
        while self._running:
            rows = shutil.get_terminal_size().lines
            sys.stdout.write("\033[H" + "".join(f"{line}\033[K\n" for line in self.lines()[:rows - 1]) + "\033[J")
            sys.stdout.flush()
            time.sleep(1.0 / MONITOR_HZ)

    @staticmethod
    def _label(text, width):
        """한글은 두 칸이라 화면 너비로 맞춘다."""
        return text + " " * (width - sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in text))

    def lines(self):
        """화면에 그릴 줄 목록."""
        periods = list(self._periods) or [0.0]
        color = self.GREEN if self.stage == "정상" else self.RED
        lines = [
            f"{self.BOLD}--- RB-Y1 3D 마우스 텔레옵 | {self.title} | {time.strftime('%H:%M:%S')} ---{self.RESET}",
            f"상태: {color}{self.stage}{self.RESET}   제어 주기 평균 {1000 * np.mean(periods):.1f} ms, 최대 {1000 * max(periods):.1f} ms",
        ]

        if self._cycle is not None:
            for side in SIDES:
                lines += self._arm_lines(side, self._cycle[side])

        lines += ["", *self._filter_lines(), "",
                  "키: r 레디자세  i 재초기화  Ctrl+C 종료 | 마우스: 왼쪽 버튼 락 변경, 두 버튼 동시에 그리퍼", "-" * 100]
        return lines + list(self._texts)[-self.LOG_LINES:]

    def _arm_lines(self, side, arm):
        def row(name, values):
            return f"  {self._label(name, 20)}" + "".join(f"{v:8.1f}" for v in values)

        command, actual = np.degrees(arm["q_command"]), np.degrees(arm["q"])
        pairs = np.degrees(arm["ik"]["pair_angles"])
        gap = ArmIk.pose_error(arm["command"], arm["actual"], np.inf, np.inf)
        lead = ArmIk.pose_error(arm["target"], arm["actual"], np.inf, np.inf)
        position = 1000 * arm["actual"][:3, 3]
        engaged = [name for name, at in list(self._engaged_at[side].items()) if time.monotonic() - at < self.ENGAGED_HOLD_S]
        engaged_text = ", ".join(FILTER_NAMES[name] for name in FILTERS if name in engaged) or "없음"
        mouse = self._mouse
        reach = arm["lead"]
        return [
            "",
            f"{self.BOLD}[{SIDE_NAMES[side]}]{self.RESET} 락: {mouse.LOCK_NAMES[mouse.locks[side]]}"
            f" | 그리퍼: {'닫힘' if mouse.gripper_closed[side] else '열림'}"
            f" | 속도 보상 {1000 * np.linalg.norm(reach[:3]):5.1f} mm {np.degrees(np.linalg.norm(reach[3:])):4.1f}°"
            f" | 걸린 필터: {self.YELLOW if engaged else ''}{engaged_text}{self.RESET}",
            "  " + self._label("입력 (-1~1)", 20) + "".join(f"  {k:>2}{v:+5.2f}" for k, v in zip(TWIST_KEYS, arm["input"])),
            f"  {self._label('손 위치 mm', 20)}" + "".join(f"  {k} {v:7.1f}" for k, v in zip("xyz", position))
            + f"   명령-실제 {1000 * np.linalg.norm(gap[:3]):5.1f} mm {np.degrees(np.linalg.norm(gap[3:])):5.1f}°"
            + f"   목표-실제 {1000 * np.linalg.norm(lead[:3]):5.1f} mm {np.degrees(np.linalg.norm(lead[3:])):5.1f}°",
            "  " + self._label("관절", 20) + "".join(f"{f'arm_{j}':>8}" for j in range(7)),
            row("명령 deg", command),
            row("실제 deg", actual),
            row("명령-실제 deg", command - actual),
            "  " + self._label("특이점까지 deg", 20)
            + "  ".join(
                f"{self.RED if v < 5 else self.YELLOW if v < 15 else ''}{name} {v:5.1f}{self.RESET}"
                for name, v in zip(("어깨(arm_1)", "팔꿈치(arm_3)", "손목(arm_5)"), pairs)
            )
            + f"   최소 특이값 {arm['ik']['sigma_min']:.3f}" + self._elbow_text(arm["ik"]),
        ]

    def _elbow_text(self, ik):
        """팔꿈치 돌림각(0° 위, ±180° 아래). ELBOW_SIDE로 맞추는 중이면 노랑, 손 때문에 못 맞추면 빨강."""
        if ELBOW_SIDE is None:
            return ""

        angle = "  -" if ik["elbow_swivel"] is None else f"{np.degrees(ik['elbow_swivel']):4.0f}"
        color = (self.RESET, self.YELLOW, self.RED)[ik["elbow_side"]]
        return f"   {color}팔꿈치 돌림각 {angle}°{self.RESET}"

    def _filter_lines(self):
        cells = [
            f"{self.GREEN if on else self.DIM}{number:2d} {self._label(FILTER_NAMES[name], 17)}{'켬' if on else '끔'}{self.RESET}"
            for number, (name, on) in enumerate(FILTERS.items(), start=1)
        ]
        return ["필터: " + "  ".join(cells[:4]), "      " + "  ".join(cells[4:8]), "      " + "  ".join(cells[8:])]


def check_settings():
    """잘못된 설정은 로봇을 움직이기 전에 거부한다."""
    positive = ("LINEAR_VELOCITY", "ANGULAR_VELOCITY", "MAX_TARGET_LEAD_M", "MAX_TARGET_LEAD_RAD", "IMPEDANCE_MAX_TARGET_LEAD_M",
                "IMPEDANCE_MAX_TARGET_LEAD_RAD", "IK_LIMIT_MARGIN_RAD", "IK_SINGULAR_MARGIN_RAD", "IMPEDANCE_JOINT_LEAD_RATIO")
    not_negative = ("IMPEDANCE_LINEAR_LEAD_S", "IMPEDANCE_ANGULAR_LEAD_S",
                    "TRANSLATION_CURVE_TEMPERATURE", "ROTATION_CURVE_TEMPERATURE", "IK_SWIVEL_SPEED_RAD_S", "IK_MARGIN_WEIGHT",
                    "IK_SWIVEL_READY_WEIGHT", "IK_COMFORT_RANGE_WEIGHT", "IK_ELBOW_RISE_WEIGHT")
    errors = [f"{name}는 0보다 커야 합니다" for name in positive if not globals()[name] > 0.0]
    errors += [f"{name}는 0 이상이어야 합니다" for name in not_negative if not globals()[name] >= 0.0]

    if set(FILTERS) != set(FILTER_NAMES):
        errors.append(f"FILTERS의 이름이 맞지 않습니다: {sorted(set(FILTERS) ^ set(FILTER_NAMES))}")

    if not COMMAND_MINIMUM_TIME_S > CONTROL_PERIOD_S:
        errors.append(f"COMMAND_MINIMUM_TIME_S는 제어 주기({CONTROL_PERIOD_S}s)보다 커야 합니다")

    if not 0.0 < ACCELERATION_LIMIT_SCALING <= 1.0:
        errors.append("ACCELERATION_LIMIT_SCALING은 0보다 크고 1 이하여야 합니다")

    if ELBOW_SIDE not in (None, "down", "up"):
        errors.append('ELBOW_SIDE는 "down", "up", None 중 하나여야 합니다')

    if not 0 <= MAX_GRIPPER_OPEN <= 1000:
        errors.append("MAX_GRIPPER_OPEN은 0~1000이어야 합니다")

    if len(IK_POSTURE_WEIGHT) != 7 or min(IK_POSTURE_WEIGHT) < 0.0:
        errors.append("IK_POSTURE_WEIGHT는 0 이상인 값 7개여야 합니다")

    if any(joint not in range(7) or not low < high for joint, (low, high) in IK_COMFORT_RANGE_DEG.items()):
        errors.append("IK_COMFORT_RANGE_DEG의 관절 번호나 범위가 잘못됐습니다")

    if errors:
        raise ValueError("설정 오류: " + "; ".join(errors))


def settings_snapshot(address, mode, use_gripper):
    """실행 기록에 남길 이번 설정 값. 이름은 소문자로 둔다."""
    names = [name for name, value in globals().items() if name.isupper() and isinstance(value, (bool, int, float, str, list, dict, type(None)))]
    values = {name.lower(): globals()[name] for name in names if name != "FILTER_NAMES"}
    return {**values, "robot_address": address, "impedance_enabled": mode == "impedance", "use_gripper": use_gripper}


def confirm_filters_off(address, mode):
    """시뮬레이터가 아닌 주소에서 꺼진 필터가 있으면 보여 주고 확인을 받는다."""
    off = [FILTER_NAMES[name] for name, on in FILTERS.items() if not on and (name != "joint_lead" or mode == "impedance")]

    if address in SIMULATOR_ADDRESSES or not off:
        return

    print(f"\n주의: {address}는 시뮬레이터 주소가 아닙니다. 실물 로봇이 움직입니다.")
    print(f"꺼진 필터: {', '.join(off)}")
    print("필터가 꺼져 있으면 특이점·관절 한도 근처에서 관절이 갑자기 빨라질 수 있습니다.")

    if input("이대로 실행하려면 yes를 입력하세요: ").strip().lower() != "yes":
        raise SystemExit("실행하지 않았습니다.")


def control_loop(robot, mouse, monitor, run_log):
    stopped = False  # 로봇이 스스로 제어를 끝내 재초기화(i)를 기다리는 중
    last = None  # 직전 주기 시각. None이면 이번 주기에는 목표를 옮기지 않는다
    next_time = time.perf_counter()

    while True:
        key = monitor.pop_key()

        if key == "r" and stopped:
            monitor.say("제어가 멈춰 있어 실행하지 않습니다. i 키로 재초기화하세요.")
        elif key == "i" and not stopped:
            monitor.say("제어가 정상이라 재초기화할 필요가 없습니다. (i 키 무시)")
        elif key in ("r", "i"):
            monitor.stage = "레디자세로 이동 중 (마우스 입력 무시)"

            if key == "i":
                monitor.say("재초기화: fault를 지우고 control manager를 unlimited로 다시 켭니다.")

                try:
                    robot.reinitialize()
                except RuntimeError as exc:
                    monitor.say(f"재초기화 실패: {exc}")
                    monitor.stage = "중단: 재초기화 실패 (i 키로 다시 시도)"
                    continue

                monitor.say("재초기화 완료. 지금부터 unlimited 모드로 제어합니다.")
            else:
                robot.return_to_ready()

            stopped, last, next_time = False, None, time.perf_counter()
            monitor.stage = "정상"

        if stopped:
            time.sleep(CONTROL_PERIOD_S)
            continue

        twists = mouse.read()
        now = time.perf_counter()
        period = 0.0 if last is None else now - last
        last = now

        try:
            robot.step(twists, mouse.gripper_closed, min(period, MAX_DT_S))
        except RobotStopped as exc:
            stopped = True
            monitor.say(f"{exc} i 키로 재초기화할 수 있습니다.")
            monitor.stage = "중단 (i 키로 재초기화)"
            continue

        monitor.update(robot.last_cycle, mouse, period)

        if run_log is not None:
            run_log.write(mouse, robot.last_cycle)

        next_time += CONTROL_PERIOD_S
        delay = next_time - time.perf_counter()

        if delay > 0:
            time.sleep(delay)
        else:
            next_time = time.perf_counter()


def main(address, mode, use_gripper, log):
    check_settings()
    confirm_filters_off(address, mode)
    monitor = Monitor(f"{'임피던스' if mode == 'impedance' else '위치'} 제어 | {address}{'' if use_gripper else ' | 그리퍼 없음'}")
    run_log = RunLog(LOG_DIR, settings_snapshot(address, mode, use_gripper)) if log else None

    def say(text):
        monitor.say(text)

        if run_log is not None:
            run_log.add_text(text)

    mouse = SpaceMouse(say)
    robot = Robot(address, mode == "impedance", use_gripper, say)

    def stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)

    try:
        print("\n[1/3] 3D 마우스 연결과 초기화")
        mouse.connect()
        mouse.calibrate()
        print(f"\n[2/3] 로봇 연결과 레디자세 이동 ({address})")
        robot.connect()
        print("\n[3/3] 텔레옵 시작")
        monitor.stage = "정상"
        monitor.start()
        control_loop(robot, mouse, monitor, run_log)
    except KeyboardInterrupt:
        print("\n종료합니다.", flush=True)
    finally:
        try:
            robot.disconnect()
        finally:
            monitor.stop()
            mouse.disconnect()

            if run_log is not None:
                run_log.close()
                print(f"실행 기록: {run_log.path}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--address", default=ROBOT_ADDRESS, help=f"로봇 주소 (기본 {ROBOT_ADDRESS}, 시뮬레이터)")
    parser.add_argument("--mode", choices=("position", "impedance"), default="position", help="관절 위치 / 관절 임피던스 (기본 position)")
    parser.add_argument("--no_gripper", action="store_true", help="그리퍼를 쓰지 않는다 (시뮬레이터, 그리퍼가 없는 로봇)")
    parser.add_argument("--log", action="store_true", help="실행 기록(CSV)을 logs/에 남긴다")
    args = parser.parse_args()

    try:
        main(args.address, args.mode, not args.no_gripper, args.log)
    except (ConnectionError, RuntimeError, ValueError) as error:
        sys.exit(f"오류: {error}")
