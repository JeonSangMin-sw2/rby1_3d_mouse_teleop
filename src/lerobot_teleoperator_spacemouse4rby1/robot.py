"""RB-Y1 제어: 레디자세 이동 후 양팔 목표를 관절 IK(joint_ik.py)로 풀어 관절 명령을 스트림으로 보낸다.

send_action()은 SpaceMouse4Rby1.get_action()의 twist를 적분해 팔마다 TCP 목표를 만들고, 한 주기 IK로 관절 명령을 갱신한다.
관절 한도·특이점에 다가갈수록 남은 거리에 비례해 속도를 줄여 멈추고, 빠져나오는 움직임은 그대로 둔다(joint_ik 참고).
impedance_enabled면 관절 임피던스, 아니면 관절 위치 명령을 보낸다.
트래킹·미러링에서 따르는 팔은 입력 대신 메인 팔이 실제로 움직인 만큼만 움직이고,
메인 팔은 따르는 팔이 따라온 만큼보다 선행 한도 넘게 앞서지 못한다.
충돌 감지(collision_check_enabled)를 켜면 링크 사이 거리가 COLLISION_DISTANCE_M보다 가까울 때 경고하고,
그 링크에 걸린 팔은 상대 링크에서 멀어지는 이동만 허용한다(회전은 막는다).
"""

import re
import time
from contextlib import suppress
from types import SimpleNamespace

import numpy as np
import rby1_sdk as rby
from scipy.spatial.transform import Rotation

from . import settings
from .events import CollisionChanged, LogMessage, StatusUpdated
from .gripper import MAX_OPENING_M
from .joint_ik import (
    ELBOW_RETRACT_SPEED,
    ELBOW_RISE_SCALE_M,
    JOINT_SPEED_FRACTION,
    RETRACT_RELEASE_BAND_RAD,
    acceleration_bounds,
    approach_bounds,
    axis_pair_angles,
    elbow_retract_step,
    joint_margins,
    limit_acceleration,
    limit_joint_speed,
    margin_gradient,
    narrow_joint_limits,
    pose_concerns,
    pose_error,
    range_excess,
    side_ranges,
    singular_damping,
    solve_prioritized,
    swivel_angle,
    swivel_jacobian,
    swivel_rate,
    wrap_angle,
)
from .mouse import ARM_MODES, mirror
from .tool_collision import ToolCollision

SIDES = ("right", "left")
SIDE_NAMES = {"right": "오른팔", "left": "왼팔"}
EE_LINKS = {"right": "ee_right", "left": "ee_left"}
TORSO_LINK = "link_torso_5"  # 모니터 그림의 기준 좌표계
# SDK 충돌 모델에서 손목·그리퍼를 덮는 링크. 두 팔의 이 링크끼리 가까우면 ToolCollision으로 다시 잰다.
TOOL_LINKS = {"right": "link_right_arm_5", "left": "link_left_arm_5"}
# 팔꿈치 돌림각을 재는 점: 어깨(arm_1), 팔꿈치(arm_3), 손목(arm_5) 링크 원점
SWIVEL_LINKS = ("arm_1", "arm_3", "arm_5")
SUPPORTED_MODELS = ("a", "m")
STREAM_HOLD_TIME_S = 30.0
MAX_DT_S = 0.05
STATUS_PERIOD_S = 0.1
COLLISION_QUERY_COUNT = 5
ALIGN_TOLERANCE_M = 1e-4  # 정렬 목표가 이만큼 가까워지면 끝낸다.
ALIGN_AXES = {"x": "앞뒤(x)", "y": "좌우(y)", "z": "높이(z)"}
JOINT_LIMIT_NEAR_RAD = np.radians(5.0)  # 레디자세 검사: 한도까지 이만큼 안쪽인 관절을 "한도 근처"로 본다
FOLLOW_HOLD_LOG_M = 0.002  # 따르는 팔 때문에 메인 팔 목표가 이만큼 넘게 줄면 로그를 남긴다 (한 번 밀 때 한 번)
SLOWDOWN_LOG_SCALE = 0.3  # 한도·특이점 때문에 입력 방향으로 명령의 이 비율도 못 가면 어느 한도·특이점 때문인지 로그로 알린다
SLOWDOWN_RELEASE_SCALE = 0.9  # 진행이 이 비율 위로 돌아와야 다음 감속을 다시 알린다
# 목표가 멈춘 뒤, 남은 거리를 손 최대 속도로 가는 시간 + 이 여유 [s] 안에 닿지 못하면 지금 명령 자세를 목표로 삼아 멈춘다.
# 팔꿈치가 거의 펴진 자세에서 닿지 못하는 목표를 쫓느라 입력 0인 채 관절이 10초 동안 4.6° 움직였다(11/19 기록 20~30초).
# 여유 없이 고정 0.5초로 했더니 회전 선행(최대 0.35 rad, 0.7초 거리)을 따라가던 중에 끊겨 관절이 넘어갔다 돌아왔다.
SETTLE_TIME_S = 0.5
SETTLE_LOG_ERROR = (0.001, np.radians(1.0))  # 멈출 때 남은 거리가 이보다 크면 [m, rad] 로그로 알린다
MARGIN_NAMES = [f"arm_{joint} 한도" for joint in range(7)] + ["어깨 특이점(arm_1)", "팔꿈치 특이점(arm_3)", "손목 특이점(arm_5)"]


def detect_model(address):
    """로봇 정보에서 모델(a/m)을 읽는다."""
    probe = rby.create_robot_a(address)

    try:
        if not probe.connect(max_retries=1, timeout_ms=3000):
            raise ConnectionError(f"로봇에 연결하지 못했습니다: {address}")

        name = probe.get_robot_info().robot_model_name.strip().lower()
    finally:
        with suppress(Exception):
            probe.disconnect()

    model = name[:1]

    if model not in SUPPORTED_MODELS:
        raise ValueError(f"지원하지 않는 로봇 모델입니다: {name!r} (A, M만 지원)")

    return model


def lead_limits():
    """목표가 실제 자세보다 앞설 수 있는 (거리 m, 각도 rad). 임피던스는 힘을 낼 만큼 앞서야 해서 따로 둔다."""
    if settings.IMPEDANCE_ENABLED:
        return settings.IMPEDANCE_MAX_TARGET_LEAD_M, settings.IMPEDANCE_MAX_TARGET_LEAD_RAD

    return settings.MAX_TARGET_LEAD_M, settings.MAX_TARGET_LEAD_RAD


def _rotation_lead(target, actual):
    """실제 자세에서 목표 자세까지의 base 기준 회전 벡터."""
    return Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).as_rotvec()


def drop_opposing_lead(target, actual, twist):
    """목표가 실제 자세보다 입력 반대쪽으로 앞서 있으면 그 성분을 버린다.

    팔이 끝에 닿아 목표만 앞서 쌓인 뒤 반대로 밀면, 쌓인 만큼 되돌리느라
    한동안 안 움직이는 것을 막는다. 입력과 수직인 성분은 그대로 둔다.
    """
    twist = np.asarray(twist, dtype=float)
    result = np.array(target, dtype=float, copy=True)

    lead = result[:3, 3] - actual[:3, 3]
    velocity = twist[:3]

    if np.dot(velocity, lead) < 0.0:
        lead -= np.dot(lead, velocity) / np.dot(velocity, velocity) * velocity
        result[:3, 3] = actual[:3, 3] + lead

    rotation = _rotation_lead(result, actual)
    angular = twist[3:]

    if np.dot(angular, rotation) < 0.0:
        rotation -= np.dot(rotation, angular) / np.dot(angular, angular) * angular
        result[:3, :3] = Rotation.from_rotvec(rotation).as_matrix() @ actual[:3, :3]

    return result


def clamp_lead(target, actual, max_position, max_rotation):
    """목표가 실제 자세보다 max_position [m], max_rotation [rad]보다 앞서지 않게 줄인다."""
    result = np.array(target, dtype=float, copy=True)

    lead = result[:3, 3] - actual[:3, 3]
    distance = np.linalg.norm(lead)

    if distance > max_position:
        result[:3, 3] = actual[:3, 3] + lead * (max_position / distance)

    rotation = _rotation_lead(result, actual)
    angle = np.linalg.norm(rotation)

    if angle > max_rotation:
        result[:3, :3] = (
            Rotation.from_rotvec(rotation * (max_rotation / angle)).as_matrix()
            @ actual[:3, :3]
        )

    return result


def integrate(pose, twist, dt, linear_speed, angular_speed):
    """4x4 pose를 base 기준 twist로 dt만큼 움직인 새 pose를 반환한다."""
    twist = np.asarray(twist, dtype=float)
    result = np.array(pose, dtype=float, copy=True)
    result[:3, 3] += twist[:3] * linear_speed * dt

    # base 기준 회전이므로 왼쪽에서 곱한다.
    result[:3, :3] = (
        Rotation.from_rotvec(twist[3:] * angular_speed * dt).as_matrix()
        @ result[:3, :3]
    )

    return result


def arm_of_link(link):
    if "right" in link or link.startswith("ee_finger_r"):
        return "right"

    if "left" in link or link.startswith("ee_finger_l"):
        return "left"

    return None


def tcp_jacobian(body_jacobian, ee_pose, tcp_offset):
    """SDK body 자코비안([ee 각속도; ee 원점 속도], ee 좌표계)을 TCP 점, base 방향의 [선속도; 각속도]로 바꾼다.

    twist와 같은 기준이라 특이값·방향을 입력과 바로 비교할 수 있다.
    """
    rotation = ee_pose[:3, :3]
    angular = rotation @ body_jacobian[:3]
    offset = rotation @ np.asarray(tcp_offset, dtype=float)
    # TCP 속도 = ee 원점 속도 + 각속도 × (ee 원점 → TCP)
    linear = rotation @ body_jacobian[3:] + np.cross(angular.T, offset).T
    return np.vstack([linear, angular])


def collision_filter(side, twist, pairs):
    """가까운 링크 쌍(pairs)에 걸린 팔의 twist에서 허용되는 부분만 남긴다.

    상대 링크에서 멀어지는 이동만 남기고 회전은 0으로 만든다.
    같은 팔 안의 두 링크가 가까우면 방향을 정할 수 없으므로 모두 막는다.
    """
    twist = np.array(twist, dtype=float)

    for pair in pairs:
        arm1, arm2 = arm_of_link(pair.link1), arm_of_link(pair.link2)

        if side not in (arm1, arm2):
            continue

        twist[3:] = 0.0

        if arm1 == arm2:
            twist[:3] = 0.0
            continue

        mine, other = (
            (pair.position1, pair.position2) if arm1 == side
            else (pair.position2, pair.position1)
        )
        away = np.asarray(mine, dtype=float) - np.asarray(other, dtype=float)

        if np.dot(twist[:3], away) <= 0.0:
            twist[:3] = 0.0

    return twist


class RobotStopped(RuntimeError):
    """로봇이 스스로 제어를 끝냈다(관절 상태 이상 등). reinitialize()로 다시 시작할 수 있다."""


class Rby1Controller:
    """read_only면 connect()에서 레디자세로 옮긴 뒤로는 관절 명령을 보내지 않고 IK 결과(arm_command)만 만든다.
    LeRobot에서 로봇 명령은 공식 로봇 플러그인이 보낼 때 쓴다(rby1_3d_mouse). 그리퍼도 그쪽이 맡는다."""

    def __init__(self, events, address=settings.ROBOT_ADDRESS, read_only=False):
        for key in ("max_target_lead_m", "max_target_lead_rad", "impedance_max_target_lead_m", "impedance_max_target_lead_rad",
                    "ik_limit_margin_rad", "ik_singular_margin_rad"):
            if not getattr(settings, key.upper()) > 0.0:
                raise ValueError(f"{key}는 0보다 커야 합니다: {getattr(settings, key.upper())!r}")

        if not settings.COMMAND_MINIMUM_TIME_S > settings.CONTROL_PERIOD_S:
            raise ValueError(
                f"command_minimum_time_s는 제어 주기({settings.CONTROL_PERIOD_S}s)보다 커야 합니다: "
                f"{settings.COMMAND_MINIMUM_TIME_S!r}"
            )

        if not 0.0 < settings.ACCELERATION_LIMIT_SCALING <= 1.0:
            raise ValueError(f"acceleration_limit_scaling은 0보다 크고 1 이하여야 합니다: {settings.ACCELERATION_LIMIT_SCALING!r}")

        if not 0.0 < settings.ALIGN_VELOCITY <= settings.LINEAR_VELOCITY:
            raise ValueError(
                f"align_velocity는 0보다 크고 linear_velocity({settings.LINEAR_VELOCITY}) 이하여야 합니다: "
                f"{settings.ALIGN_VELOCITY!r}"
            )

        if settings.TORSO_ENABLED:
            raise NotImplementedError("torso_enabled: true는 아직 구현하지 않았습니다. settings.yaml에서 false로 두세요.")

        for joint, (lower, upper) in settings.IK_COMFORT_RANGE_DEG.items():
            if int(joint) not in range(7) or not lower < upper:
                raise ValueError(f"ik_comfort_range_deg의 arm_{joint} 범위가 잘못됐습니다: [{lower}, {upper}]")

        for key in ("ik_swivel_speed_rad_s", "ik_margin_weight", "ik_comfort_range_weight", "ik_elbow_rise_weight",
                    "ik_swivel_ready_weight"):
            if not getattr(settings, key.upper()) >= 0.0:
                raise ValueError(f"{key}는 0 이상이어야 합니다: {getattr(settings, key.upper())!r}")

        if len(settings.IK_POSTURE_WEIGHT) != 7 or min(settings.IK_POSTURE_WEIGHT) < 0.0:
            raise ValueError(f"ik_posture_weight는 0 이상인 값 7개여야 합니다: {settings.IK_POSTURE_WEIGHT!r}")

        self.events = events
        self.address = address
        self.read_only = read_only

        self._robot = None
        self._model = None
        self._dynamics = None
        self._fk_state = None
        self._stream = None
        self._gripper = None

        # 그리퍼 몸통(ee) 좌표계에서 본 역기구학 기준점(TCP). 목표·실제 자세는 모두 TCP 자세로 다룬다.
        self._tcp = np.eye(4)
        self._tcp[:3, 3] = settings.TCP_OFFSET_M
        self._tcp_inverse = np.linalg.inv(self._tcp)
        self._torso = np.eye(4)  # _read_poses()가 채우는 base 기준 link_torso_5 자세
        self._q = None
        self._actual = None  # 이번 주기에 읽은 실제 TCP 자세
        self._wrist_only = {side: False for side in SIDES}
        self._align_goal = {side: None for side in SIDES}  # 정렬 중인 팔의 (축, 목표값 [m], 시작할 때의 목표 자세)
        # 팔로우 기준: 팔로우를 시작할 때의 (메인 팔 실제 자세, 따르는 팔 목표 자세). None이면 다음 주기에 다시 잡는다.
        self._follow_anchor = None
        self._follower_holding = False  # 따르는 팔이 못 따라와 메인 팔을 붙잡고 있다고 로그를 남겼는지

        # 관절 IK. 관절 명령은 실제 각도가 아니라 직전에 보낸 관절 명령에서 이어 푼다. connect()·return_to_ready()가 채운다.
        self._ik_state = None
        self._arm_limits = None  # 팔별 7관절 (하한 배열, 상한 배열) [rad] (좁힌 URDF 기준)
        self._velocity_limits = None  # 팔별 관절 속도 한도 [rad/s]
        self._acceleration_limits = None  # 팔별 관절 가속도 한도 [rad/s²] (URDF × acceleration_limit_scaling)
        self._arm_command = None  # 팔별로 보낼 관절 각도 [rad]
        self._previous_step = None  # 팔별로 직전 주기 관절 변화량 [rad]
        self._previous_target = None  # 팔별로 직전 주기 IK를 풀 때의 목표 TCP 자세 (목표가 움직였는지 보려고)
        self._command_pose = None  # 팔별로 이번 주기 IK를 풀기 시작할 때의 명령 TCP 자세 (= 직전 주기에 보낸 명령). 실행 기록에 쓴다
        self._settle_time_left = None  # 팔별로 목표가 멈춘 채 이 시간 [s]이 지나면 지금 자세에서 멈춘다 (_settle)
        self._slowed = {side: False for side in SIDES}  # 여유도 때문에 느려졌다고 로그를 남겼는지
        self._retracting = {side: False for side in SIDES}  # 팔꿈치 굽혀 빼기 중이라고 로그를 남겼는지
        self._ik_trace = {side: None for side in SIDES}  # 실행 기록용: 이번 주기 IK 내부 상태 (_step_joint_ik)
        self._swivel_reference = {side: None for side in SIDES}  # 레디자세의 팔꿈치 돌림각 [rad]
        self._elbow_rise_reference = {side: None for side in SIDES}  # 레디자세의 팔꿈치 높이 - 어깨 높이 [m]
        self._comfort_ranges = {side: side_ranges(settings.IK_COMFORT_RANGE_DEG, side) for side in SIDES}
        self.last_cycle = None

        self._targets = None
        self._last_update = None
        self._last_status = 0.0
        self._blocked = False
        self._gripper_closed = None
        self._tool_collision = None  # connect()가 만든다

    @property
    def is_connected(self):
        return self._stream is not None or (self.read_only and self._arm_command is not None and self._robot is not None)

    def connect(self):
        model = detect_model(self.address)
        self._robot = rby.create_robot(self.address, model)

        if not self._robot.connect():
            raise ConnectionError(f"로봇에 연결하지 못했습니다: {self.address}")

        self._model = self._robot.model()
        # 로봇의 URDF에서 arm_3 한도를 elbow_limit_rad로, arm_2의 몸 안쪽 한도를 arm_2_inward_limit_rad로 좁혀
        # 동역학 모델을 만든다. 관절 IK와 레디자세 검사가 이 한도를 쓴다. 로봇 쪽 모델은 바꾸지 않는다(로봇이 지키는 한도는 그대로).
        # arm_2는 오른팔이 +, 왼팔이 - 방향일 때 손이 몸 쪽으로 온다(레디자세 기준 FK로 확인).
        inward = settings.ARM_2_INWARD_LIMIT_RAD
        urdf = narrow_joint_limits(
            self._robot.get_robot_model(),
            {
                **{f"{side}_arm_3": settings.ELBOW_LIMIT_RAD for side in SIDES},
                "right_arm_2": (None, inward),
                "left_arm_2": (-inward, None),
            },
        )
        self._dynamics = type(self._robot.get_dynamics())(rby.dynamics.load_robot_from_urdf_data(urdf, "base"))
        # 링크 순서: base, ee(오른팔, 왼팔), torso_5, arm_5(오른팔, 왼팔). compute_transformation 번호로 쓴다.
        self._fk_state = self._dynamics.make_state(
            ["base", *EE_LINKS.values(), TORSO_LINK, *TOOL_LINKS.values()],
            self._model.robot_joint_names,
        )
        # 관절 IK용 FK 상태. 링크 번호: base, ee(오른팔, 왼팔)는 _fk_state와 같고, 그 뒤로 팔마다 돌림각을 재는 링크 3개.
        self._ik_state = self._dynamics.make_state(
            ["base", *EE_LINKS.values(), *(f"link_{side}_{link}" for side in SIDES for link in SWIVEL_LINKS)],
            self._model.robot_joint_names,
        )
        lower = np.asarray(self._dynamics.get_limit_q_lower(self._fk_state))
        upper = np.asarray(self._dynamics.get_limit_q_upper(self._fk_state))
        velocity = np.asarray(self._dynamics.get_limit_qdot_upper(self._fk_state))
        acceleration = np.asarray(self._dynamics.get_limit_qddot_upper(self._fk_state)) * settings.ACCELERATION_LIMIT_SCALING
        self._arm_limits = {side: (lower[self._arm_idx(side)], upper[self._arm_idx(side)]) for side in SIDES}
        self._velocity_limits = {side: velocity[self._arm_idx(side)] for side in SIDES}
        self._acceleration_limits = {side: acceleration[self._arm_idx(side)] for side in SIDES}

        if settings.COLLISION_CHECK_ENABLED:
            self._tool_collision = ToolCollision(self._mount_z())
        else:
            self.events.emit(LogMessage("충돌 감지가 꺼져 있습니다(collision_check_enabled: false). 팔끼리·몸통과 부딪혀도 막지 않습니다."))

        self._check_ready_pose()
        self._power_on()

        if settings.USE_GRIPPER and not self.read_only:
            from .gripper import Gripper

            self._ensure_tool_flange_12v()
            self._gripper = Gripper()
            self._gripper.connect()

        self.return_to_ready()

    def _check_ready_pose(self):
        """ready_pose_deg를 움직이기 전에 검사한다. 유효하지 않으면(관절 한도 밖, 링크끼리 겹침) 멈추고,
        위험하면(한도 5° 안, 특이점 근처, 편한 범위 밖, 링크 사이 collision_distance_m 안) 경고만 남긴다.

        한도는 좁힌 URDF(elbow_limit_rad, arm_2_inward_limit_rad) 기준이다.
        """
        pose = settings.ready_pose_rad()
        q = np.asarray(self._robot.get_state().position, dtype=float).copy()
        q[self._model.torso_idx] = pose["torso"]

        for side in SIDES:
            q[self._arm_idx(side)] = pose[f"{side}_arm"]

        self._fk_state.set_q(q)
        self._dynamics.compute_forward_kinematics(self._fk_state)
        lower = np.asarray(self._dynamics.get_limit_q_lower(self._fk_state))
        upper = np.asarray(self._dynamics.get_limit_q_upper(self._fk_state))
        invalid, risky = [], []

        for number, joint in enumerate(self._model.torso_idx):
            if not lower[joint] <= q[joint] <= upper[joint]:
                invalid.append(
                    f"몸통 torso_{number} {np.degrees(q[joint]):.0f}°가 한도 "
                    f"[{np.degrees(lower[joint]):.0f}°, {np.degrees(upper[joint]):.0f}°] 밖"
                )

        for side in SIDES:
            idx = self._arm_idx(side)
            jacobian = self._arm_jacobian(self._fk_state, side)
            bad, warn = pose_concerns(
                q[idx], lower[idx], upper[idx], jacobian[3:], np.linalg.svd(jacobian, compute_uv=False)[-1],
                JOINT_LIMIT_NEAR_RAD, settings.IK_SINGULAR_MARGIN_RAD,
                self._comfort_ranges[side] if settings.IK_COMFORT_ENABLED else {},
            )
            invalid += [f"{SIDE_NAMES[side]} {text}" for text in bad]
            risky += [f"{SIDE_NAMES[side]} {text}" for text in warn]

        for pair in self._dynamics.detect_collisions_or_nearest_links(self._fk_state, COLLISION_QUERY_COUNT):
            if pair.distance <= 0.0:
                invalid.append(f"{pair.link1}와 {pair.link2}가 겹침")
            elif pair.distance < settings.COLLISION_DISTANCE_M:
                risky.append(f"{pair.link1}와 {pair.link2} 사이 {pair.distance * 1000:.0f} mm")

        if invalid:
            raise ValueError("레디자세(ready_pose_deg)가 유효하지 않아 로봇을 움직이지 않습니다: " + "; ".join(invalid))

        if risky:
            self.events.emit(LogMessage("주의: 레디자세(ready_pose_deg)가 위험할 수 있습니다: " + "; ".join(risky)))

    def _tool_flange_voltage(self, side):
        return int(getattr(self._robot.get_state(), f"tool_flange_{side}").output_voltage)

    def _ensure_tool_flange_12v(self):
        """그리퍼 전원(툴 플랜지)을 12V로 맞춘다. 12V면 그대로, 꺼져 있으면 켜고, 다른 전압이면 끈 뒤 켠다.

        다른 패키지가 다른 전압으로 켜 둔 채 넘어오면 그리퍼 homing이 제대로 안 되던 문제가 있었다.
        """
        changed = False

        for side in SIDES:
            name = SIDE_NAMES[side]
            voltage = self._tool_flange_voltage(side)

            if voltage == 12:
                self.events.emit(LogMessage(f"{name} 툴 플랜지: 이미 12V, 그대로 진행합니다."))
                continue

            if voltage != 0:
                self.events.emit(LogMessage(f"{name} 툴 플랜지: {voltage}V로 켜져 있어 끈 뒤 12V로 다시 켭니다."))

                if not self._robot.set_tool_flange_output_voltage(side, 0):
                    raise RuntimeError(f"{name} 툴 플랜지 전원을 끄지 못했습니다.")

                time.sleep(0.5)
            else:
                self.events.emit(LogMessage(f"{name} 툴 플랜지: 꺼져 있어 12V로 켭니다."))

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

        # 취소된 제어는 로봇 쪽에서 약 0.1초 동안 멈추는 중으로 남는다. 그 사이 보낸 명령은
        # 우선순위가 같아 거부되므로 제어가 끝날 때까지 기다린다. (공식 lerobot-robot-rby1과 같은 방식)
        if not self._robot.wait_for_control_ready(2000):
            raise RuntimeError("로봇 제어가 2초 안에 비지 않아 레디자세로 갈 수 없습니다.")

        self._stream = None
        self.move_to_ready()

        self._targets = self._read_poses()[0]
        self._arm_command = {side: self._q[self._arm_idx(side)].copy() for side in SIDES}
        self._previous_target = {side: self._targets[side].copy() for side in SIDES}
        self._command_pose = {side: self._targets[side].copy() for side in SIDES}
        self._settle_time_left = {side: 0.0 for side in SIDES}
        self._previous_step = {side: np.zeros(7) for side in SIDES}
        self._slowed = {side: False for side in SIDES}
        self._retracting = {side: False for side in SIDES}
        self._set_command_state()
        self._swivel_reference = {side: self._swivel(side) for side in SIDES}
        self._elbow_rise_reference = {side: self._elbow_rise(side) for side in SIDES}
        self._wrist_only = {side: False for side in SIDES}
        self._align_goal = {side: None for side in SIDES}
        self._follow_anchor = None
        self._last_update = None
        self._stream = None if self.read_only else self._robot.create_command_stream(priority=1)

    def align_axis(self, main_side, axis):
        """따르는 팔 TCP의 base 축(x, y, z) 하나를 메인 팔에 맞추기 시작한다. 나머지 축과 회전은 그대로 둔다.

        x, z는 메인 팔과 같은 값으로, y는 몸 가운데(base y=0) 기준 좌우 대칭(-y)으로 맞춘다.
        """
        index = "xyz".index(axis)
        follower = SIDES[1 - SIDES.index(main_side)]
        poses = self._read_poses()[0]
        goal = poses[main_side][index, 3] * (-1.0 if axis == "y" else 1.0)
        self._align_goal = {side: None for side in SIDES}
        self._align_goal[follower] = (axis, goal, self._targets[follower].copy())
        self.events.emit(LogMessage(
            f"{SIDE_NAMES[follower]} {ALIGN_AXES[axis]}를 {SIDE_NAMES[main_side]}에 "
            f"{'좌우 대칭으로 ' if axis == 'y' else ''}맞춥니다 ({(goal - poses[follower][index, 3]) * 100:+.1f} cm). "
            "그 팔 마우스를 움직이면 취소됩니다."
        ))

    def _align_step(self, side, actual, near, dt):
        """정렬 중인 팔 목표: 정렬을 시작할 때의 목표 자세에서 맞추는 축 값만 목표값 쪽으로 align_velocity로 옮긴다.

        목표 전체에 선행 한도를 걸면 팔이 따라오며 생긴 다른 축 편차가 목표에 굳어 그 축이 틀어지므로
        (시뮬레이터: y 정렬 중 x·z 34 mm), 선행 한도는 맞추는 축에만 건다.
        """
        axis, goal, start = self._align_goal[side]
        index = "xyz".index(axis)
        value = self._targets[side][index, 3]
        self._wrist_only[side] = False

        if abs(goal - value) >= ALIGN_TOLERANCE_M:
            lead_m = lead_limits()[0]
            direction = np.zeros(6)
            direction[index] = np.sign(goal - value)

            if not np.any(collision_filter(side, direction, near)):
                self._end_align(side, f"{SIDE_NAMES[side]} 충돌 경고로 정렬을 멈춥니다.")
                return

            reach = settings.ALIGN_VELOCITY * dt
            value += np.clip(goal - value, -reach, reach)
            value = np.clip(
                value,
                actual[side][index, 3] - lead_m,
                actual[side][index, 3] + lead_m,
            )

        self._targets[side] = start.copy()
        self._targets[side][index, 3] = value

        if abs(goal - value) < ALIGN_TOLERANCE_M:
            self._targets[side][index, 3] = goal
            self._end_align(side, f"{SIDE_NAMES[side]} {ALIGN_AXES[axis]} 정렬 완료.")

    def _end_align(self, side, message):
        self._align_goal[side] = None
        self.events.emit(LogMessage(message))

    def reinitialize(self):
        """제어가 멈춘 뒤 fault를 지우고 control manager를 unlimited로 다시 켠 다음 레디자세로 돌아간다.

        관절이 한도 밖에서 멈췄으면 일반 모드로는 켜지지 않는다. unlimited는 프로그램이 끝날 때까지 유지한다.
        """
        if self._stream is not None and not self._stream.is_done():
            self._stream.cancel()

        self._stream = None
        self.events.emit(LogMessage("재초기화: fault를 지우고 control manager를 unlimited로 다시 켭니다."))
        self._power_on(unlimited=True)
        self.return_to_ready()
        self.events.emit(LogMessage("재초기화 완료. 지금부터 unlimited 모드로 제어합니다."))

    def _power_on(self, unlimited=settings.UNLIMITED_MODE):
        robot = self._robot
        robot.reset_fault_control_manager()

        if not robot.is_power_on(".*") and not robot.power_on(".*"):
            raise RuntimeError("전원을 켜지 못했습니다.")

        if not robot.is_servo_on(".*") and not robot.servo_on(".*"):
            raise RuntimeError("서보를 켜지 못했습니다.")

        robot.reset_fault_control_manager()

        if not robot.enable_control_manager(unlimited_mode_enabled=unlimited):
            raise RuntimeError("control manager를 켜지 못했습니다.")

    def move_to_ready(self):
        """레디자세로 관절 위치 이동하고 끝날 때까지 기다린다."""
        pose = settings.ready_pose_rad()

        def joint(position):
            return (
                rby.JointPositionCommandBuilder()
                .set_position(position)
                .set_minimum_time(settings.READY_MINIMUM_TIME_S)
            )

        command = rby.RobotCommandBuilder().set_command(
            rby.ComponentBasedCommandBuilder().set_body_command(
                rby.BodyComponentBasedCommandBuilder()
                .set_torso_command(joint(pose["torso"]))
                .set_right_arm_command(joint(pose["right_arm"]))
                .set_left_arm_command(joint(pose["left_arm"]))
            )
        )
        feedback = self._robot.send_command(command).get()

        if feedback.finish_code != rby.RobotCommandFeedback.FinishCode.Ok:
            raise RuntimeError(f"레디자세 이동이 끝나지 않았습니다: {feedback.finish_code}")

    def _read_poses(self):
        """현재 TCP 자세와 가까운 링크 쌍 목록을 반환한다. 충돌 감지가 꺼져 있으면 링크 쌍은 빈 목록이다."""
        q = np.asarray(self._robot.get_state().position, dtype=float)
        self._q = q
        self._fk_state.set_q(q)
        self._dynamics.compute_forward_kinematics(self._fk_state)

        poses = {
            side: np.array(self._dynamics.compute_transformation(self._fk_state, 0, index)) @ self._tcp
            for index, side in enumerate(SIDES, start=1)
        }
        self._torso = np.array(self._dynamics.compute_transformation(self._fk_state, 0, len(SIDES) + 1))

        if not settings.COLLISION_CHECK_ENABLED:
            return poses, []

        pairs = self._dynamics.detect_collisions_or_nearest_links(
            self._fk_state, COLLISION_QUERY_COUNT
        )
        return poses, self._refine_tool_pair(pairs)

    def _link_pose(self, index):
        return np.array(self._dynamics.compute_transformation(self._fk_state, 0, index))

    def _mount_z(self):
        """그리퍼 장착면(ee 원점)의 arm_5 좌표 z. 관절 각도와 상관없는 기구 치수라 지금 자세로 한 번 잰다."""
        self._fk_state.set_q(np.asarray(self._robot.get_state().position, dtype=float))
        self._dynamics.compute_forward_kinematics(self._fk_state)
        return float((np.linalg.inv(self._link_pose(len(SIDES) + 2)) @ self._link_pose(1))[2, 3])

    def _gripper_opening(self, side):
        """충돌 계산에 쓸 손가락 하나의 벌림 [m]. 닫힘이면 0, 그 밖(모름 포함)은 열었을 때의 벌림."""
        if self._gripper_closed is not None and self._gripper_closed[side]:
            return 0.0

        return MAX_OPENING_M * settings.MAX_GRIPPER_OPEN / 1000.0

    def _refine_tool_pair(self, pairs):
        """SDK가 두 팔 arm_5 캡슐끼리 가깝다고 하면 실제 손목·그리퍼 모양으로 다시 잰 거리로 바꾼다.

        SDK 캡슐은 그리퍼까지 반지름 7.5 cm로 덮어 실제보다 일찍 막혔다. 다른 링크 쌍은 그대로 둔다.
        """
        openings = {side: self._gripper_opening(side) for side in SIDES}
        within = settings.COLLISION_DISTANCE_M + settings.COLLISION_RELEASE_MARGIN_M
        # 그리퍼는 열면 캡슐 밖으로 조금 나와서, SDK 거리가 이보다 커야 실제로도 within보다 멀다고 할 수 있다.
        trigger = within + sum(self._tool_collision.protrusion(openings[side]) for side in SIDES)
        result = []

        for pair in pairs:
            if {pair.link1, pair.link2} != set(TOOL_LINKS.values()) or pair.distance >= trigger:
                result.append(pair)
                continue

            distance, points = self._tool_collision.distance(
                {side: self._link_pose(index) for index, side in enumerate(SIDES, start=len(SIDES) + 2)},
                {side: self._link_pose(index) for index, side in enumerate(SIDES, start=1)},
                openings,
                within,
            )

            if points is None:
                distance = within  # 실제로는 within보다 멀다.
                points = {side: (pair.position1 if TOOL_LINKS[side] == pair.link1 else pair.position2) for side in SIDES}

            side1 = arm_of_link(pair.link1)
            side2 = arm_of_link(pair.link2)
            result.append(SimpleNamespace(
                link1=pair.link1, link2=pair.link2, distance=distance,
                position1=points[side1], position2=points[side2],
            ))

        return sorted(result, key=lambda pair: pair.distance)

    def send_action(self, action, dt=None):
        """dt [s]를 주면 시계 대신 그만큼 목표를 옮긴다(한 번에 여러 주기를 몰아 풀 때)."""
        if not self.is_connected:
            raise RuntimeError("Call connect() first.")

        now = time.perf_counter()

        if dt is None:
            dt = 0.0 if self._last_update is None else min(now - self._last_update, MAX_DT_S)

        self._last_update = now

        actual, pairs = self._read_poses()
        self._actual = actual
        threshold = settings.COLLISION_DISTANCE_M + (
            settings.COLLISION_RELEASE_MARGIN_M if self._blocked else 0.0
        )
        near = [pair for pair in pairs if pair.distance < threshold]
        min_distance = min((pair.distance for pair in pairs), default=float("inf"))
        blocked = bool(near)

        if blocked != self._blocked:
            self._blocked = blocked
            pair = near[0] if near else pairs[0]
            self.events.emit(
                CollisionChanged(blocked, pair.distance, pair.link1, pair.link2)
            )

            # 막히는 순간, 걸린 팔은 앞서 있던 목표를 버리고 지금 자세에 멈춘다. 팔로우 기준도 다시 잡는다.
            if blocked:
                self._follow_anchor = None

                for side in SIDES:
                    if any(side in (arm_of_link(p.link1), arm_of_link(p.link2)) for p in near):
                        self._targets[side] = actual[side]

        linear_speed = settings.LINEAR_VELOCITY
        angular_speed = settings.ANGULAR_VELOCITY
        inputs = {}
        arm_mode = ARM_MODES[int(action["follow.mode"])]
        leader = settings.MAIN_ARM
        follower = SIDES[1 - SIDES.index(leader)]

        # 팔로우 중에는 따르는 팔을 먼저 계산해, 메인 팔이 이번 주기 따르는 팔 목표를 보고 붙잡히게 한다.
        for side in (follower, leader) if arm_mode != "normal" else SIDES:
            twist = np.array([action[f"{side}_ee.{key}"] for key in ("x", "y", "z", "rx", "ry", "rz")])
            aligning = self._align_goal[side] is not None

            if aligning and np.any(twist != 0.0):
                self._end_align(side, f"{SIDE_NAMES[side]} 마우스 입력이 들어와 정렬을 취소합니다.")
                aligning = False
            elif aligning:
                inputs[side] = twist

                if side == follower:
                    self._follow_anchor = None

                self._align_step(side, actual, near, dt)
                continue

            if side == follower and arm_mode != "normal":
                # 입력을 그대로 쓰면 메인 팔이 한도·특이점·충돌 가드로 덜 가도 이 팔은 계속 가서 점점 어긋난다.
                inputs[side] = twist
                self._follow_leader(side, actual, near, leader, arm_mode == "mirroring")
                continue

            if side == follower:
                self._follow_anchor = None

            twist = collision_filter(side, twist, near)
            inputs[side] = twist
            moving = bool(np.any(twist != 0.0))
            self._wrist_only[side] = moving and action[f"{side}_ee.wrist_only"] > 0.5

            if moving:
                target = drop_opposing_lead(self._targets[side], actual[side], twist)
                target = integrate(target, twist, dt, linear_speed, angular_speed)
                target = clamp_lead(target, actual[side], *lead_limits())
                # 명령 자세 기준 선행 한도(command_lead_enabled, 기본 꺼짐)는 지웠다. 켜도 막혔을 때 2 cm까지 쌓였고
                # 빠져나올 때 튐은 팔꿈치 굽혀 빼기 완화(RETRACT_RELEASE_BAND_RAD)가 맡는다(12/07 사용자 결정).
                self._targets[side] = target

                if side == leader and arm_mode != "normal" and self._follow_anchor is not None:
                    self._hold_by_follower(side, follower, arm_mode == "mirroring")
            elif side == leader:
                self._follower_holding = False

            # 손을 떼도 목표는 그대로 둔다(뗀 뒤에도 앞선 만큼 더 감). 뗄 때 실제 자세로 맞췄더니 늦어 있던 만큼이
            # 사라져 조금 미는 입력이 덜 갔다(시뮬레이터 6 mm 밀기: 위치 제어 5.4 mm, 임피던스 3.8 mm).

        # 로봇이 스스로 제어를 끝내면 스트림이 끝난다.
        if not self.read_only and self._stream.is_done():
            raise RobotStopped(self._stop_reason())

        self._step_joint_ik()

        if not self.read_only:
            try:
                self._stream.send_command(self._build_command())
            except RuntimeError as exc:
                raise RobotStopped(self._stop_reason()) from exc

        self._send_gripper(action)

        # 실행 기록용: 이번 주기에 보낸 값과 읽은 값
        self.last_cycle = {
            "inputs": inputs,
            "targets": {side: self._targets[side].copy() for side in SIDES},
            "commands": {side: self._command_pose[side].copy() for side in SIDES},
            "arm_command": {side: self._arm_command[side].copy() for side in SIDES},
            "ik": {side: dict(self._ik_trace[side]) for side in SIDES},
            "actuals": actual,
            "arm_q": {
                "right": self._q[self._model.right_arm_idx],
                "left": self._q[self._model.left_arm_idx],
            },
            "min_distance": min_distance,
            "blocked": blocked,
        }

        if now - self._last_status >= STATUS_PERIOD_S:
            self._last_status = now
            self.events.emit(StatusUpdated(
                min_distance,
                {side: self._targets[side].copy() for side in SIDES},
                actual,
                inputs,
                self._tcp.copy(),
                self._torso.copy(),
                {side: joint_margins(self._q[self._arm_idx(side)], *self._arm_limits[side]) for side in SIDES},
            ))

    def _follow_leader(self, side, actual, near, leader, mirroring):
        """따르는 팔 목표 = 기준 자세 + 메인 팔이 기준에서 실제로 움직인 만큼 (미러링이면 대칭으로).

        매 주기 이동량을 더하면 선행 한도에 잘린 몫이 사라져 어긋남이 쌓이므로(시뮬레이터: 3초에 33 mm),
        기준에서의 변화로 매번 다시 계산한다.
        """
        self._wrist_only[side] = False

        if self._follow_anchor is None:
            self._follow_anchor = (actual[leader].copy(), self._targets[side].copy())

        leader_start, follower_start = self._follow_anchor
        motion = np.concatenate([
            actual[leader][:3, 3] - leader_start[:3, 3],
            Rotation.from_matrix(actual[leader][:3, :3] @ leader_start[:3, :3].T).as_rotvec(),
        ])
        desired = integrate(follower_start, mirror(motion) if mirroring else motion, 1.0, 1.0, 1.0)

        # 충돌 가드: 지금 목표에서 원하는 목표로 가는 방향이 막히면 막힌 만큼만 옮긴다. 기준은 그대로 두어
        # 메인 팔이 이 팔 목표에 붙잡히게 한다(_hold_by_follower).
        step = np.concatenate([
            desired[:3, 3] - self._targets[side][:3, 3],
            _rotation_lead(desired, self._targets[side]),
        ])
        allowed = collision_filter(side, step, near)

        if np.array_equal(allowed, step):
            target = desired
        else:
            target = integrate(self._targets[side], allowed, 1.0, 1.0, 1.0)

        self._targets[side] = clamp_lead(target, actual[side], *lead_limits())

    def _hold_by_follower(self, leader, follower, mirroring):
        """메인 팔 목표가 따르는 팔이 따라온 만큼(따르는 팔 목표를 메인 팔 쪽으로 되돌린 자세)보다 선행 한도 넘게 앞서지 않게 한다.

        따르는 팔이 한도·특이점·충돌 가드로 못 가면 그 목표가 멈추므로 메인 팔도 멈춘다. 정상적으로 따라올 때는
        되돌린 자세가 메인 팔 실제 자세와 같아 원래 선행 한도와 같다.
        """
        leader_start, follower_start = self._follow_anchor
        follower_target = self._targets[follower]
        motion = np.concatenate([
            follower_target[:3, 3] - follower_start[:3, 3],
            Rotation.from_matrix(follower_target[:3, :3] @ follower_start[:3, :3].T).as_rotvec(),
        ])
        reached = integrate(leader_start, mirror(motion) if mirroring else motion, 1.0, 1.0, 1.0)
        held = clamp_lead(self._targets[leader], reached, *lead_limits())

        if (
            np.linalg.norm(held[:3, 3] - self._targets[leader][:3, 3]) > FOLLOW_HOLD_LOG_M
            and not self._follower_holding
        ):
            self._follower_holding = True
            self.events.emit(LogMessage(
                f"{SIDE_NAMES[follower]}이 따라오지 못해 {SIDE_NAMES[leader]}도 더 가지 않습니다."
            ))

        self._targets[leader] = held

    def _arm_jacobian(self, state, side):
        """state의 FK로 그 팔의 TCP 자코비안(6×7)을 만든다. compute_forward_kinematics 뒤에 부른다."""
        index = SIDES.index(side) + 1
        ee_pose = np.array(self._dynamics.compute_transformation(state, 0, index))
        body = np.asarray(self._dynamics.compute_body_jacobian(state, 0, index))[:, self._arm_idx(side)]
        return tcp_jacobian(body, ee_pose, settings.TCP_OFFSET_M)

    def _step_joint_ik(self):
        """팔마다 직전 관절 명령에서 목표 TCP 쪽으로 한 주기 IK를 풀어 관절 명령을 갱신한다.

        1. 손 목표가 먼저인 IK (목표가 움직이는 주기에는 남는 자유도로 팔 모양 비용을 줄인다)
        2. 속도 조절: 한도·특이점에 다가가는 관절 속도를 남은 거리에 비례하게 제한 (IK 안의 관절별 상하한, 빠져나오기는 그대로)
        3. 관절 속도 상한(넘으면 해 전체를 같은 비율로)과 가속도 제한
        """
        dt = settings.CONTROL_PERIOD_S
        scale = np.array([settings.LINEAR_VELOCITY] * 3 + [settings.ANGULAR_VELOCITY] * 3) * dt
        self._set_command_state()

        for index, side in enumerate(SIDES, start=1):
            q = self._arm_command[side]
            lower, upper = self._arm_limits[side]
            current = np.array(self._dynamics.compute_transformation(self._ik_state, 0, index)) @ self._tcp
            self._command_pose[side] = current
            jacobian = self._arm_jacobian(self._ik_state, side)
            angles, rates = axis_pair_angles(jacobian[3:])
            # 팔 모양 조정은 목표가 움직이는 주기(마우스·정렬·팔로우)에만 한다. 남은 오차로 판단했더니
            # 입력이 0인 채 손목이 7초에 9° 흘러 한도에 붙었다(11/19 기록 120~128초, arm_5 92.7→101.8°).
            moving = not np.allclose(self._targets[side], self._previous_target[side])
            self._settle(side, moving, current, dt)
            self._previous_target[side] = self._targets[side].copy()
            error = pose_error(self._targets[side], current, scale[0], scale[3])
            moving = moving and np.linalg.norm(error) > 1e-6
            # 손목만 돌릴 때는 arm_6만 움직인다. 7관절이 회전을 나눠 맡으면 어깨가 같이 돈다.
            frozen = np.arange(7) < 6 if self._wrist_only[side] else None
            swivel = None

            if moving and settings.IK_SWIVEL_SPEED_RAD_S > 0.0 and frozen is None and self._swivel_reference[side] is not None:
                points, point_jacobians = self._swivel_points(side)
                angle = swivel_angle(*points)

                if angle is not None:
                    row = swivel_jacobian(points, point_jacobians)
                    gradient = self._posture_gradient(side, points, point_jacobians, angle, row, angles, rates)
                    swivel = (row, dt * swivel_rate(np.linalg.svd(jacobian)[2][-1], row, gradient, settings.IK_SWIVEL_SPEED_RAD_S))

            # 한도·특이점에 다가가는 속도는 관절별 상하한으로 IK에 넣는다(나머지 관절로 입력을 따르게).
            step_lower, step_upper, lower_cause, upper_cause = approach_bounds(q, lower, upper, angles, rates, dt)
            retract = self._retract_elbow(side, moving, q, upper, current, error, scale[0], dt, step_lower, step_upper)
            limit_lower, limit_upper = step_lower.copy(), step_upper.copy()
            # 가속도 한도도 관절별 상하한으로 넣는다. IK 뒤에서만 깎았더니 free_z 반대로 밀기에서 명령 손 속도가 194 mm/s까지 튀었다.
            # 가속도 범위가 한도·접근 감속·굽혀 빼기 범위와 겹치지 않으면 가속도를 양보해 가장 가까운 경계값으로 둔다.
            accel_lower, accel_upper = acceleration_bounds(self._previous_step[side], self._acceleration_limits[side] * dt**2)
            accel_yield = int(np.sum((accel_lower > limit_upper) | (accel_upper < limit_lower)))
            step_lower = np.clip(accel_lower, limit_lower, limit_upper)
            step_upper = np.clip(accel_upper, limit_lower, limit_upper)

            def solve(damping):
                return solve_prioritized(
                    jacobian, error, q, lower, upper, self._velocity_limits[side] * dt,
                    settings.IK_POSTURE_WEIGHT, scale, frozen, swivel, damping, (step_lower, step_upper),
                )

            # 특이점 감쇠는 항상 건다. 특이점 쪽으로 가는 해에만 걸었더니 그 판정이 주기마다 뒤집혀 감쇠 없는 해가
            # ±120°/s로 튀며 덜컹거렸다(11/19 기록 20~30초, 팔꿈치 -13°). 펴진 팔꿈치에서 빼기는 _retract_elbow가 맡는다.
            sigma_min = np.linalg.svd(jacobian, compute_uv=False)[-1]
            # 감쇠가 줄어드는 속도를 0.2·0.4초로 늦춰 봤으나 빠져나올 때 흔들림이 그대로여서 되돌렸다(11/30 limit_x 5회씩).
            # 반대로 민 뒤 0.12초의 관절 속도 조합 변화는 감쇠를 높게 유지해도 그대로 일어났다.
            damping = singular_damping(sigma_min)
            started = time.perf_counter()
            solved, swivel_dropped = solve(damping)
            solve_ms = 1000.0 * (time.perf_counter() - started)
            soft_max_step = JOINT_SPEED_FRACTION * self._velocity_limits[side] * dt
            scaled = limit_joint_speed(solved, soft_max_step)
            step = limit_acceleration(scaled, self._previous_step[side], self._acceleration_limits[side] * dt**2)
            # 가속도 제한으로 직전 속도를 이어 가도 관절 한도 밖으로는 나가지 않는다(이미 밖이면 더 나가지만 않는다).
            command = np.clip(q + step, np.minimum(lower, q), np.maximum(upper, q))
            self._previous_step[side] = command - q
            self._arm_command[side] = command
            at_upper = np.isclose(solved, limit_upper, atol=1e-9)
            at_lower = np.isclose(solved, limit_lower, atol=1e-9) & ~at_upper
            at_step = np.isclose(solved, step_lower, atol=1e-9) | np.isclose(solved, step_upper, atol=1e-9)
            self._ik_trace[side] = {
                "solved": solved / dt,
                "sigma_min": sigma_min,
                "damping": damping,
                "retract": retract,
                "swivel": 0 if swivel is None else 2 if swivel_dropped else 1,
                "speed_ratio": float(np.max(np.abs(solved) / soft_max_step)),
                "accel_clip": float(np.max(np.abs(step - scaled))) / dt,
                "accel_active": int(np.sum(at_step & ~at_upper & ~at_lower)),
                "accel_yield": accel_yield,
                "solve_ms": solve_ms,
                "bounds": [(j, "+", upper_cause[j]) for j in np.flatnonzero(at_upper)]
                + [(j, "-", lower_cause[j]) for j in np.flatnonzero(at_lower)],
            }
            self._report_slowdown(side, jacobian @ step / scale, error / scale, step, limit_lower, limit_upper,
                                  lower_cause, upper_cause)

    def _retract_elbow(self, side, moving, q, upper, current, error, max_position_step, dt, step_lower, step_upper):
        """팔꿈치(arm_3)가 상한까지 ik_limit_margin_rad 안이고 손을 어깨 쪽으로 당기는 입력이면, 이번 주기 arm_3를
        굽히는 값으로 묶고(step_lower, step_upper를 고친다) 1을 돌려준다. 나머지 관절은 IK가 손 위치·방향을 맞춘다.
        팔꿈치가 여유 밖으로 나오면 원래 텔레옵으로 돌아간다. 굽혀 빼다 여유를 벗어난 뒤 RETRACT_RELEASE_BAND_RAD 안에서는
        arm_3를 펴지 않고, 굽히는 최대 속도를 관절 속도 상한까지 각도에 비례해 올리며 2를 돌려준다."""
        room = upper[3] - q[3] - settings.IK_LIMIT_MARGIN_RAD
        band = RETRACT_RELEASE_BAND_RAD

        if room >= (band if self._retracting[side] else 0.0):
            self._retracting[side] = False
            return 0

        outward = current[:3, 3] - self._link_position(self._swivel_link_index(side, 0))
        bend = elbow_retract_step(error[:3], outward / np.linalg.norm(outward), max_position_step, dt) if moving else None

        if bend is None:
            return 0

        if room >= 0.0:
            # 경계에서 바로 풀자 IK가 arm_3를 속도 상한의 3배까지 요구해 -28→-54°/s로 뛰고 손이 튀었다(11/30 limit_x).
            cap = JOINT_SPEED_FRACTION * self._velocity_limits[side][3]
            step_lower[3] = max(step_lower[3], bend * (1.0 + room / band * (cap / ELBOW_RETRACT_SPEED - 1.0)))
            step_upper[3] = min(step_upper[3], 0.0)
            return 2

        step_lower[3], step_upper[3] = bend, bend

        if not self._retracting[side]:
            self._retracting[side] = True
            self.events.emit(LogMessage(f"{SIDE_NAMES[side]} 팔꿈치가 거의 펴져 있어 팔꿈치를 굽히며 당깁니다."))

        return 1

    def _report_slowdown(self, side, reached, wanted, step, step_lower, step_upper, lower_cause, upper_cause):
        """입력 방향으로 명령의 SLOWDOWN_LOG_SCALE도 못 가면, 상하한에 걸린 관절로 어느 한도·특이점 때문인지 한 번 알린다.
        진행이 SLOWDOWN_RELEASE_SCALE 위로 돌아오면 다음에 다시 알린다."""
        if wanted @ wanted < 0.01:  # 목표 거리가 한 주기 최대 이동의 10%도 안 되면 판단하지 않는다
            return

        progress = reached @ wanted / (wanted @ wanted)

        if progress < SLOWDOWN_LOG_SCALE and not self._slowed[side]:
            at_lower = np.flatnonzero(np.isclose(step, step_lower, atol=1e-9))
            at_upper = np.flatnonzero(np.isclose(step, step_upper, atol=1e-9))
            causes = sorted({MARGIN_NAMES[i] for i in [*lower_cause[at_lower], *upper_cause[at_upper]]})

            if causes:
                self._slowed[side] = True
                self.events.emit(LogMessage(
                    f"{SIDE_NAMES[side]} {', '.join(causes)}에 가까워 그 방향으로 느려집니다. 반대쪽으로는 그대로 움직입니다."
                ))
        elif progress > SLOWDOWN_RELEASE_SCALE:
            self._slowed[side] = False

    def _settle(self, side, moving, current, dt):
        """목표가 움직이는 동안 남은 거리로 기한을 다시 잡고, 목표가 멈춘 채 기한이 지나는 주기에 목표를 지금 명령
        TCP 자세(current)로 바꾼다. 그 사이 닿았으면 바뀌는 것이 거의 없고, 못 닿았으면 더 쫓지 않고 멈춘다."""
        left = pose_error(self._targets[side], current, np.inf, np.inf)

        if moving:
            travel = max(np.linalg.norm(left[:3]) / settings.LINEAR_VELOCITY, np.linalg.norm(left[3:]) / settings.ANGULAR_VELOCITY)
            self._settle_time_left[side] = travel + SETTLE_TIME_S
            return

        before = self._settle_time_left[side]
        self._settle_time_left[side] = before - dt

        if not before > 0.0 >= before - dt:
            return

        if np.linalg.norm(left[:3]) > SETTLE_LOG_ERROR[0] or np.linalg.norm(left[3:]) > SETTLE_LOG_ERROR[1]:
            self.events.emit(LogMessage(
                f"{SIDE_NAMES[side]} 목표에 닿지 못해 지금 자세에서 멈춥니다 "
                f"(남은 거리 {1000 * np.linalg.norm(left[:3]):.1f} mm, {np.degrees(np.linalg.norm(left[3:])):.1f}°)."
            ))

        self._targets[side] = current.copy()

    def _posture_gradient(self, side, points, point_jacobians, angle, swivel_row, pair_angles, pair_rates):
        """팔 모양 비용의 관절 기울기 (7,): 여유도 비용(한도·특이점), 레디에서 벗어난 돌림각,
        ik_comfort_enabled면 편한 범위 밖으로 나간 양과 레디보다 올라간 팔꿈치."""
        q = self._arm_command[side]
        lower, upper = self._arm_limits[side]
        gradient = settings.IK_MARGIN_WEIGHT * margin_gradient(
            q, lower, upper, pair_angles, pair_rates, settings.IK_LIMIT_MARGIN_RAD, settings.IK_SINGULAR_MARGIN_RAD
        )
        gradient += 2.0 * settings.IK_SWIVEL_READY_WEIGHT * wrap_angle(angle - self._swivel_reference[side]) * swivel_row

        if not settings.IK_COMFORT_ENABLED:
            return gradient

        gradient += 2.0 * settings.IK_COMFORT_RANGE_WEIGHT * range_excess(q, self._comfort_ranges[side])
        rise = points[1][2] - points[0][2] - self._elbow_rise_reference[side]

        if rise > 0.0:
            gradient += (
                2.0 * settings.IK_ELBOW_RISE_WEIGHT * rise / ELBOW_RISE_SCALE_M**2
                * (point_jacobians[1][2] - point_jacobians[0][2])
            )

        return gradient

    def _set_command_state(self):
        """_ik_state를 지금 관절 명령(몸통은 실제 각도)으로 맞추고 FK를 계산한다."""
        q = self._q.copy()

        for side in SIDES:
            q[self._arm_idx(side)] = self._arm_command[side]

        self._ik_state.set_q(q)
        self._dynamics.compute_forward_kinematics(self._ik_state)

    def _swivel_link_index(self, side, k):
        """_ik_state에서 그 팔 SWIVEL_LINKS[k](0 어깨, 1 팔꿈치, 2 손목) 링크의 번호."""
        return 1 + len(SIDES) + SIDES.index(side) * len(SWIVEL_LINKS) + k

    def _link_position(self, index):
        return np.array(self._dynamics.compute_transformation(self._ik_state, 0, index))[:3, 3]

    def _elbow_rise(self, side):
        """_ik_state에서 팔꿈치 높이 - 어깨 높이 [m]."""
        return float(
            self._link_position(self._swivel_link_index(side, 1))[2] - self._link_position(self._swivel_link_index(side, 0))[2]
        )

    def _swivel_points(self, side):
        """_ik_state에서 그 팔 어깨·팔꿈치·손목 위치(base 기준)와 각 점의 3×7 위치 자코비안."""
        first = self._swivel_link_index(side, 0)
        points, jacobians = [], []

        for index in range(first, first + len(SWIVEL_LINKS)):
            pose = np.array(self._dynamics.compute_transformation(self._ik_state, 0, index))
            body = np.asarray(self._dynamics.compute_body_jacobian(self._ik_state, 0, index))[3:, self._arm_idx(side)]
            points.append(pose[:3, 3])
            jacobians.append(pose[:3, :3] @ body)

        return points, jacobians

    def _swivel(self, side):
        return swivel_angle(*self._swivel_points(side)[0])

    @property
    def arm_command(self):
        """팔별 지금 관절 명령 [rad] (복사본)."""
        return {side: self._arm_command[side].copy() for side in SIDES}

    def command_offset(self):
        """실제 팔 관절 각도와 지금 관절 명령의 가장 큰 차이 [rad]."""
        q = np.asarray(self._robot.get_state().position, dtype=float)
        return max(float(np.max(np.abs(q[self._arm_idx(side)] - self._arm_command[side]))) for side in SIDES)

    def get_feedback(self):
        """teleoperator.send_feedback()에 줄 목표 그리퍼 자세(base 기준 회전 벡터)."""
        feedback = {}

        for side in SIDES:
            rotvec = Rotation.from_matrix(self._targets[side][:3, :3]).as_rotvec()
            feedback.update({f"{side}_ee.{key}": float(v) for key, v in zip(("rx", "ry", "rz"), rotvec)})

        return feedback

    def _stop_reason(self):
        """control manager 상태와 마지막 제어 오류 메시지로 중단 원인을 만든다."""
        state = self._robot.get_control_manager_state().state
        message = "로그에서 원인을 찾지 못함"

        for log in reversed(self._robot.get_last_log(50)):
            found = re.search(r'"message":"([^"]+)"', str(log))

            if found:
                message = found.group(1)
                break

        return f"로봇이 제어를 중단했습니다: {message} ({state.name})"

    def _arm_idx(self, side):
        return self._model.right_arm_idx if side == "right" else self._model.left_arm_idx

    def _build_command(self):
        body = rby.BodyComponentBasedCommandBuilder()

        for side in SIDES:
            header = rby.CommandHeaderBuilder().set_control_hold_time(STREAM_HOLD_TIME_S)

            if settings.IMPEDANCE_ENABLED:
                builder = (
                    rby.JointImpedanceControlCommandBuilder()
                    .set_command_header(header)
                    .set_minimum_time(settings.COMMAND_MINIMUM_TIME_S)
                    .set_position(self._arm_command[side])
                    .set_stiffness(settings.ARM_STIFFNESS)
                    .set_torque_limit(settings.ARM_TORQUE_LIMIT)
                    .set_damping_ratio(settings.ARM_DAMPING_RATIO)
                )
            else:
                builder = (
                    rby.JointPositionCommandBuilder()
                    .set_command_header(header)
                    .set_minimum_time(settings.COMMAND_MINIMUM_TIME_S)
                    .set_position(self._arm_command[side])
                )

            if side == "right":
                body.set_right_arm_command(builder)
            else:
                body.set_left_arm_command(builder)

        return rby.RobotCommandBuilder().set_command(
            rby.ComponentBasedCommandBuilder().set_body_command(body)
        )

    def _send_gripper(self, action):
        closed = {side: action[f"{side}_gripper.closed"] > 0.5 for side in SIDES}

        if self._gripper is not None and closed != self._gripper_closed:
            self._gripper.set_closed(closed)

        self._gripper_closed = closed

    def disconnect(self):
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
