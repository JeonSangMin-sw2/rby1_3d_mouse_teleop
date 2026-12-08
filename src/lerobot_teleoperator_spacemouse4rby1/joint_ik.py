"""관절 IK: 그리퍼 목표 자세로 가는 다음 관절 각도를 한 주기씩 푼다. 목적은 특이점과 덜렁거림 없이 손을 입력대로 움직이는 것이다.

- 경계: 관절 한도와 특이점(회전축 0-2, 2-4, 4-6이 겹침). 경계까지 거리는 관절 각과 회전축 쌍 사이 각으로 잰다.
- 속도 조절: 경계에 다가가는 속도를 남은 거리에 비례하게 제한해, 가까울수록 느려지다 넘지 않고 멈춘다.
  멀어지는 움직임(빠져나오기)은 그대로 두어 갇히지 않는다. 해를 버리거나 입력을 막지 않는다.
- 관절 속도·가속도 제한: 관절 속도가 상한을 넘는 해는 손 속도를 통째로 줄이고, 속도 변화는 가속도 한도로(느려질 때는 3배까지) 제한해
  해가 갑자기 바뀌어도 부드럽게 따라간다.
- 팔 모양: 남는 자유도(팔꿈치 돌림각)를 여유 비용(경계 여유 안으로 들어온 만큼, 선택: 사람 팔 경향 비용)이
  줄어드는 쪽으로 쓰되, 손 목표가 먼저다.

문제 꼴은 rby1-sdk rb::OptimalControl(OSQP)과 같고(가중 최소제곱 + 관절별 상하한), scipy lsq_linear(BVLS)로 푼다.
"""

import xml.etree.ElementTree as ElementTree

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

# rby1 ROS2 드라이버(rby1_driver kinematics.cpp)와 같은 가중치: 위치 [1/m], 회전 [1/rad]. 자세 유지 가중치는 settings에서 받는다.
POSITION_WEIGHT = 1000.0
ROTATION_WEIGHT = 100.0
FROZEN_STEP_RAD = 1e-9  # lsq_linear는 하한 < 상한이어야 해서, 묶는 관절에도 이만큼 폭을 둔다
# 특이점: (축 a, 트리거 관절, 축 b). 트리거 관절 각에 따라 회전축 a와 b가 겹친다 (RB-Y1 팔: 0-2는 arm_1, 2-4는 arm_3, 4-6은 arm_5).
SINGULAR_PAIRS = ((0, 1, 2), (2, 3, 4), (4, 5, 6))
# 팔꿈치 돌림각 목표 가중치. 돌림각은 여유 자유도 자체라 TCP 오차와 거의 경쟁하지 않는다.
SWIVEL_WEIGHT = 30.0
# 팔 모양 비용 기울기 → 돌림각 속도 이득 [rad/s ÷ (비용/rad)]. 레디 돌림각 비용(가중치 1)만 있으면 되돌리기 이득 2/s.
POSTURE_GAIN = 1.0
ELBOW_RISE_SCALE_M = 0.1  # 팔꿈치가 레디보다 이만큼 올라가면 팔꿈치 높이 비용이 가중치만큼 된다
# 돌림각 항을 넣은 해의 TCP 이동이 손 목표만 푼 해와 이만큼(한 주기 최대 이동 대비 비율) 넘게 다르면 돌림각 항을 버린다.
# 관절이 한도에 붙으면 남는 자유도도 막혀, 돌림각을 맞추느라 손 이동을 희생할 수 있다.
PRIORITY_TOLERANCE = 0.05
# 특이점 감쇠: TCP 자코비안 최소 특이값이 DAMPING_SIGMA보다 작아지면 자세 유지 가중치에 최대 DAMPING_MAX까지 더한다.
# 감쇠가 자세 유지(1)뿐이면 팔꿈치가 거의 펴졌을 때 손 0.8 mm에 팔꿈치 속도 한도(180°/s)까지 쓰는 해가 주기마다
# 방향을 바꿨다(시뮬레이터 앞으로 끝까지, arm_3 -13°). 50이면 특이값 0.006에서 같은 손 이동에 팔꿈치 약 11°/s.
# 처음 기준 0.05는 팔꿈치 -40°부터 걸려 -25°에서도 뒤로 빼는 속도가 3~4 mm/s로 떨어졌다(11/19 기록). 0.008은 약 -18°부터.
DAMPING_SIGMA = 0.008
DAMPING_MAX = 50.0
ELBOW_RETRACT_SPEED = 0.5  # 팔꿈치 굽혀 빼기에서 arm_3를 굽히는 최대 속도 [rad/s] (약 29°/s)
# 굽혀 빼기가 여유를 벗어난 뒤 이 폭 [rad] 안에서는 arm_3 굽히는 최대 속도를 관절 속도 상한까지 서서히 올린다.
# 바로 풀면 빠져나올 때 손이 튀었다(시뮬레이터 limit_x 반대쪽 튐 41 → 0.2에서 8~17 mm/s).
RETRACT_RELEASE_BAND_RAD = 0.2
# 텔레옵 관절 속도 상한 = URDF 속도 한도 × 이 값 (팔꿈치 등 3.14 rad/s 관절은 약 54°/s). 넘으면 손 속도를 통째로 줄인다.
JOINT_SPEED_FRACTION = 0.3
DECELERATION_FACTOR = 3.0  # 관절이 느려질 때는 가속도 한도의 이 배까지 허용한다 (0.5 rad/s에서 멈출 때 넘어가는 양 약 0.3°)
# 속도 조절: 관절 한도·특이점(회전축 쌍 사이 각)에 다가가는 속도 ≤ 이 값 × 남은 거리 [1/s]. 경계에 시정수 0.2초로 다가간다
# (20° 앞 100°/s, 10° 앞 50°/s, 2° 앞 10°/s). 여유 구역 안에서만 걸었더니 구역 경계에서 허용 속도가 끊겨
# 팔꿈치 속도가 두 주기에 107→48°/s로 꺾였다(시뮬레이터). 거리에 비례하게 두면 어디서나 연속이다.
GOVERNOR_RATE = 5.0
# 왼팔은 오른팔과 이 관절들의 부호가 반대다(레디자세 좌우 대칭).
MIRRORED_JOINTS = (1, 2, 4, 6)
# 레디자세 검사: TCP 자코비안 최소 특이값이 이보다 작으면 특이점에 가깝다고 본다
# (모델 계산: 팔꿈치 -29°에서 0.027, 손목 arm_5 0°에서 0.026, SDK 기본 레디 0.172).
READY_MIN_SIGMA = 0.05


def narrow_joint_limits(urdf, limits):
    """URDF 문자열에서 limits({관절 이름: (하한, 상한) [rad]})의 관절 한도를 바꾼 URDF 문자열을 반환한다.

    하한이나 상한이 None이면 원래 값을 둔다. 원래 한도보다 넓히거나 관절이 없으면 거부한다.
    로봇이 지키는 한도는 로봇 쪽 모델이라 넓혀도 소용이 없다.
    """
    root = ElementTree.fromstring(urdf)

    for name, (lower, upper) in limits.items():
        limit = root.find(f"joint[@name='{name}']/limit")

        if limit is None:
            raise ValueError(f"URDF에 관절 한도가 없습니다: {name}")

        original = float(limit.get("lower")), float(limit.get("upper"))
        lower = original[0] if lower is None else lower
        upper = original[1] if upper is None else upper

        if not original[0] <= lower < upper <= original[1]:
            raise ValueError(
                f"{name} 한도 [{lower}, {upper}]가 URDF 원래 한도 [{original[0]}, {original[1]}] 안의 좁힌 범위가 아닙니다."
            )

        limit.set("lower", repr(float(lower)))
        limit.set("upper", repr(float(upper)))

    return ElementTree.tostring(root, encoding="unicode")


def pose_error(target, current, max_position, max_rotation):
    """current에서 target까지의 [위치 m, 회전 벡터 rad] (base 기준). 한 주기에 갈 거리(max_*)를 넘으면 그만큼으로 줄인다."""
    position = target[:3, 3] - current[:3, 3]
    rotation = Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()

    for part, limit in ((position, max_position), (rotation, max_rotation)):
        norm = np.linalg.norm(part)

        if norm > limit:
            part *= limit / norm

    return np.concatenate([position, rotation])


def axis_pair_angles(axes):
    """SINGULAR_PAIRS마다 회전축 a, b 사이 각 [rad] (0~π/2)와 트리거 관절이 돌 때 그 각의 변화율. axes: 3×7 회전축 (base 기준).

    트리거 관절이 돌면 그 뒤의 축 b가 트리거 축 둘레로 돈다: d(a·b)/dq = a·(트리거 축 × b).
    """
    axes = np.asarray(axes, dtype=float) / np.linalg.norm(axes, axis=0)
    angles, rates = [], []

    for a, trigger, b in SINGULAR_PAIRS:
        cos = float(axes[:, a] @ axes[:, b])
        angle = np.arccos(min(abs(cos), 1.0))
        dcos = float(axes[:, a] @ np.cross(axes[:, trigger], axes[:, b]))
        angles.append(angle)
        rates.append(-np.sign(cos) * dcos / max(np.sin(angle), 1e-9))

    return np.array(angles), np.array(rates)


def elbow_retract_step(position_error, outward, max_position_step, dt):
    """팔꿈치가 거의 펴졌을 때 손을 어깨 쪽으로 당기는 입력이면 이번 주기 arm_3 변화량(굽히는 쪽, 음수), 아니면 None.

    당기는 입력 크기(한 주기 최대 이동 대비)에 비례하고 최대 ELBOW_RETRACT_SPEED다. outward: 어깨→손 단위 벡터.
    팔이 거의 펴지면 팔꿈치가 손을 당기는 데 거의 기여하지 못해 IK가 어깨와 손 방향 쪽으로 풀다 막혔다.
    손 방향을 양보시켰더니 빠져나오는 동안 손이 16° 돌았다(시뮬레이터). 팔꿈치를 직접 굽히고 나머지 관절이 손을 맞춘다.
    """
    inward = -float(np.asarray(position_error) @ outward)

    if inward <= 0.0:
        return None

    return -ELBOW_RETRACT_SPEED * dt * min(inward / max_position_step, 1.0)


def singular_damping(sigma_min):
    """TCP 자코비안 최소 특이값에 따른 추가 감쇠 (자세 유지 가중치에 더함). 특이값이 DAMPING_SIGMA 이상이면 0."""
    return DAMPING_MAX * max(0.0, 1.0 - (sigma_min / DAMPING_SIGMA) ** 2)


def approach_bounds(q, lower, upper, pair_angles, pair_rates, dt):
    """경계마다 다가가는 속도 ≤ GOVERNOR_RATE × 남은 거리가 되게 하는 한 주기 관절 변화량 (하한, 상한, 하한 원인, 상한 원인).

    관절 한도는 그 관절로, 회전축 쌍 사이 각은 그 사이 트리거 관절로 건다. 원인은 0~6 관절 한도, 7~9 회전축 쌍(0-2, 2-4, 4-6).
    해 전체의 속도를 줄였더니, 뒤로 빼면서 손 방향을 맞추느라 한도 앞 관절이 조금 움직이는 해까지 통째로 멈춰
    팔이 갇혔다(11/19 기록, 팔꿈치 -10°에서 뒤로 1초에 1 mm). 관절별 상하한이면 IK가 나머지 관절로 입력을 따른다.
    """
    rate = GOVERNOR_RATE * dt
    step_lower = -rate * np.maximum(q - lower, 0.0)
    step_upper = rate * np.maximum(upper - q, 0.0)
    lower_cause = np.arange(len(q))
    upper_cause = np.arange(len(q))

    for pair, ((_, trigger, _), angle, change) in enumerate(zip(SINGULAR_PAIRS, pair_angles, pair_rates)):
        if abs(change) < 1e-9:
            continue

        allowed = rate * angle / abs(change)  # 트리거 관절이 이보다 크게 사이 각을 줄이는 쪽으로 가지 못한다

        if change > 0.0 and -allowed > step_lower[trigger]:
            step_lower[trigger], lower_cause[trigger] = -allowed, len(q) + pair
        elif change < 0.0 and allowed < step_upper[trigger]:
            step_upper[trigger], upper_cause[trigger] = allowed, len(q) + pair

    return step_lower, step_upper, lower_cause, upper_cause


def limit_acceleration(step, previous_step, max_change):
    """관절 속도 변화를 한 주기 max_change [rad]까지로 제한한다. 느려지는 쪽은 DECELERATION_FACTOR배까지 허용한다.

    느려지는 쪽을 그대로 두었더니, 해가 조금만 흔들려도 뚝 떨어지고 천천히 오르기를 되풀이해 덜그럭거렸다
    (시뮬레이터, 팔꿈치 굽혀 빼기 뒤 arm_3 -75→-35→-58°/s). 느려지는 쪽을 더 넉넉히 두어 멈출 때 넘어가는 양은 작게 한다.
    """
    step = np.asarray(step, dtype=float)
    previous_step = np.asarray(previous_step, dtype=float)
    change = step - previous_step
    slowing = np.sign(change) == -np.sign(previous_step)
    allowed = np.where(slowing, DECELERATION_FACTOR * max_change, max_change)
    return previous_step + np.clip(change, -allowed, allowed)


def acceleration_bounds(previous_step, max_change):
    """limit_acceleration이 허용하는 이번 주기 관절 변화량 범위 (하한, 상한). 느려지는 쪽은 DECELERATION_FACTOR배다."""
    previous_step = np.asarray(previous_step, dtype=float)
    lower = previous_step - np.where(previous_step > 0.0, DECELERATION_FACTOR, 1.0) * max_change
    upper = previous_step + np.where(previous_step < 0.0, DECELERATION_FACTOR, 1.0) * max_change
    return lower, upper


def limit_joint_speed(step, soft_max_step):
    """한 관절이라도 soft_max_step [rad/주기]를 넘으면 해 전체를 같은 비율로 줄인다(손이 가는 방향은 그대로, 느리게).

    한 관절만 속도 한도에서 잘리면 해의 방향이 비틀린다. 팔이 거의 펴진 자세에서 손을 평소 속도로 움직이려다
    팔꿈치가 180°/s까지 요구돼 덜그럭거렸다(시뮬레이터, 팔꿈치 -20°).
    """
    ratio = np.max(np.abs(step) / soft_max_step)
    return step / ratio if ratio > 1.0 else step


def joint_margins(q, lower, upper):
    """관절마다 가까운 한도까지 남은 각도 [rad]. 한도 밖이면 음수."""
    return np.minimum(np.asarray(q) - lower, upper - np.asarray(q))


def margin_gradient(q, lower, upper, pair_angles, pair_rates, limit_margin, singular_margin):
    """여유도 비용 Σ(1 - 항목)²의 관절 기울기 (7,). 여유 밖 항목은 0이라 기울기가 없다."""
    gradient = np.zeros(len(q))
    to_upper = np.clip(1.0 - (upper - q) / limit_margin, 0.0, None)
    to_lower = np.clip(1.0 - (q - lower) / limit_margin, 0.0, None)
    gradient += 2.0 * (to_upper - to_lower) / limit_margin

    for (_, trigger, _), angle, rate in zip(SINGULAR_PAIRS, pair_angles, pair_rates):
        closeness = max(1.0 - angle / singular_margin, 0.0)
        gradient[trigger] -= 2.0 * closeness * rate / singular_margin

    return gradient


def side_ranges(ranges_deg, side):
    """오른팔 기준 {관절 번호: [하한, 상한] deg}를 그 팔 기준 {관절 번호: (하한, 상한) rad}로 바꾼다."""
    result = {}

    for joint, (lower, upper) in ranges_deg.items():
        lower, upper = np.radians(lower), np.radians(upper)

        if side == "left" and int(joint) in MIRRORED_JOINTS:
            lower, upper = -upper, -lower

        result[int(joint)] = (lower, upper)

    return result


def range_excess(q, ranges):
    """관절마다 범위(ranges, rad)를 벗어난 양 [rad]. 상한 위는 +, 하한 아래는 -, 안이면 0."""
    excess = np.zeros(len(q))

    for joint, (lower, upper) in ranges.items():
        excess[joint] = max(q[joint] - upper, 0.0) + min(q[joint] - lower, 0.0)

    return excess


def swivel_angle(shoulder, elbow, wrist):
    """어깨→손목 축 둘레에서 팔꿈치가 있는 각 [rad]. 0은 팔꿈치가 축에서 위(base +z) 쪽이다.

    축이 거의 수직이면 기준(위쪽)을 정할 수 없어 None을 반환한다.
    """
    axis = np.asarray(wrist, dtype=float) - shoulder
    axis /= np.linalg.norm(axis)
    up = np.array([0.0, 0.0, 1.0]) - axis[2] * axis

    if np.linalg.norm(up) < 1e-3:
        return None

    up /= np.linalg.norm(up)
    out = np.asarray(elbow, dtype=float) - shoulder
    out -= (out @ axis) * axis
    return float(np.arctan2(axis @ np.cross(up, out), up @ out))


def wrap_angle(angle):
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


def swivel_jacobian(points, point_jacobians, step=1e-6):
    """돌림각의 관절 미분 (n,). points: (어깨, 팔꿈치, 손목) 위치, point_jacobians: 각 점의 3×n 위치 자코비안."""
    base = swivel_angle(*points)
    columns = []

    for joint in range(point_jacobians[0].shape[1]):
        moved = [p + step * jacobian[:, joint] for p, jacobian in zip(points, point_jacobians)]
        columns.append(wrap_angle(swivel_angle(*moved) - base) / step)

    return np.array(columns)


def swivel_rate(nullspace, swivel_row, gradient, speed):
    """팔 모양 비용이 줄어드는 쪽으로 돌림각을 바꿀 속도 [rad/s]. speed를 넘지 않는다.

    nullspace: TCP를 안 바꾸는 관절 방향 (n,). 비용 기울기(gradient, 관절 기준)를 그 방향으로 재서 돌림각 기준으로 바꾼다.
    """
    rate = swivel_row @ nullspace

    if abs(rate) < 1e-3:
        return 0.0

    return float(np.clip(-POSTURE_GAIN * (gradient @ nullspace) / rate, -speed, speed))


def step_box(q, lower, upper, max_step, frozen=None, step_bounds=None):
    """한 주기 관절 변화량의 (하한, 상한). 관절 한도·최대 변화량·step_bounds·frozen을 합친다 (solve_step 참고)."""
    step_lower = np.maximum(np.minimum(lower - q, 0.0), -max_step)
    step_upper = np.minimum(np.maximum(upper - q, 0.0), max_step)

    if step_bounds is not None:
        step_lower = np.maximum(step_lower, step_bounds[0])
        step_upper = np.maximum(np.minimum(step_upper, step_bounds[1]), step_lower + FROZEN_STEP_RAD)

    if frozen is not None:
        step_lower = np.where(frozen, -FROZEN_STEP_RAD, step_lower)
        step_upper = np.where(frozen, FROZEN_STEP_RAD, step_upper)

    return step_lower, step_upper


def reachable_swivel(jacobian, task, row, change, step_lower, step_upper):
    """돌림각 목표 변화량을, 손 목표만 푼 해 task에서 손을 안 바꾸는 방향으로 상하한 안에서 낼 수 있는 범위로 자른다."""
    nullspace = np.linalg.svd(jacobian)[2][-1]
    low, high = -np.inf, np.inf

    for n, value, lo, hi in zip(nullspace, task, step_lower, step_upper):
        if abs(n) > 1e-9:
            a, b = (lo - value) / n, (hi - value) / n
            low, high = max(low, min(a, b)), min(high, max(a, b))

    base, rate = float(row @ task), float(row @ nullspace)

    if not np.isfinite(low) or not np.isfinite(high) or low > high:
        return base

    ends = sorted((base + low * rate, base + high * rate))
    return float(np.clip(change, ends[0], ends[1]))


def solve_step(jacobian, error, q, lower, upper, max_step, posture_weight, frozen=None, swivel=None, damping=0.0,
               step_bounds=None):
    """error만큼 TCP를 옮기는 관절 변화량 dq [rad]를 푼다.

    jacobian: 6×n TCP 자코비안 ([선속도; 각속도], base 방향). max_step: 관절별 한 주기 최대 변화량.
    q가 이미 한도 밖이면 안쪽으로만 움직이게 한다. frozen(bool 배열)인 관절은 움직이지 않는다.
    swivel: (돌림각 자코비안 (n,), 이번 주기 돌림각 목표 변화량 [rad]). 팔꿈치 돌림각을 그만큼 바꾸게 한다.
    damping: 자세 유지 가중치에 더할 특이점 감쇠 (singular_damping).
    step_bounds: 관절 변화량에 더 거는 (하한, 상한) (approach_bounds).
    """
    weights = np.array([POSITION_WEIGHT] * 3 + [ROTATION_WEIGHT] * 3)
    # 관절 속도 변화 비용은 되돌렸다. 일곱 관절에 같게 걸면 limit_z 옆 흔들림이 늘고(12/03), q5만 300이면 흔들림은
    # 없어지나 q5가 거의 고정돼 손 자세 오차가 1.7~1.8배로 늘었다(12/04 시뮬레이터 5회씩).
    matrix = np.vstack([weights[:, None] * jacobian, np.diag(np.asarray(posture_weight, dtype=float) + damping)])
    vector = np.concatenate([weights * error, np.zeros(len(q))])

    if swivel is not None:
        row, change = swivel
        matrix = np.vstack([matrix, SWIVEL_WEIGHT * np.asarray(row, dtype=float)[None, :]])
        vector = np.append(vector, SWIVEL_WEIGHT * change)

    step_lower, step_upper = step_box(q, lower, upper, max_step, frozen, step_bounds)
    # OSQP 1.1.3으로 같은 문제를 풀어 봤으나 관절별 상하한뿐이라 해가 같고(차 0.015 deg/s) 수렴 못 한 주기에는
    # BVLS가 다시 필요해 되돌렸다(12/02 오프라인 6,300주기). 상하한으로 못 쓰는 제약이 생기면 다시 본다.
    return lsq_linear(matrix, vector, bounds=(step_lower, step_upper), method="bvls").x


def solve_prioritized(jacobian, error, q, lower, upper, max_step, posture_weight, scale, frozen=None, swivel=None, damping=0.0,
                      step_bounds=None):
    """손 목표가 먼저인 IK. (관절 변화량, 돌림각 항을 버렸는지)를 반환한다.

    돌림각 항을 넣은 해와 손 목표만 푼 해의 TCP 이동 차이가 PRIORITY_TOLERANCE를 넘으면, 돌림각 요청을 상하한 안에서
    낼 수 있는 만큼으로 잘라(reachable_swivel) 다시 풀고, 그래도 넘으면 손 목표만 푼 해를 쓴다.
    scale: 직선·회전 한 주기 최대 이동 (6,).
    """
    task = solve_step(jacobian, error, q, lower, upper, max_step, posture_weight, frozen, damping=damping,
                      step_bounds=step_bounds)

    if swivel is None:
        return task, False

    # 돌림각 항이 빠지면 손 목표만 푼 해가 가속도 상하한 안에서 손 안 바뀌는 방향으로 계속 빨라져, rotate_z에서 arm_1이
    # 한도까지 갔다(12/07 40회 중 9회). 처음부터 자르면 낼 수 있는 범위가 점이 돼 free_z에서 arm_6이 40°/s 되돌았다.
    row, change = swivel

    def solve_with(request):
        full = solve_step(jacobian, error, q, lower, upper, max_step, posture_weight, frozen, (row, request), damping,
                          step_bounds)
        return full if np.linalg.norm(jacobian @ (full - task) / scale) <= PRIORITY_TOLERANCE else None

    full = solve_with(change)

    if full is None:
        full = solve_with(reachable_swivel(jacobian, task, row, change,
                                           *step_box(q, lower, upper, max_step, frozen, step_bounds)))

    return (task, True) if full is None else (full, False)


def pose_concerns(q, lower, upper, axes, sigma_min, near_margin, singular_margin, comfort_ranges):
    """한 팔 자세를 검사해 (유효하지 않은 이유 목록, 위험한 이유 목록)을 반환한다.

    유효하지 않음: 관절 한도 밖. 위험: 한도까지 near_margin 안, 회전축 쌍이 singular_margin보다 가까움(특이점),
    TCP 자코비안 최소 특이값이 READY_MIN_SIGMA보다 작음, 편한 범위(comfort_ranges) 밖.
    """
    invalid, risky = [], []

    for joint in range(len(q)):
        degrees = np.degrees(q[joint])

        if not lower[joint] <= q[joint] <= upper[joint]:
            invalid.append(
                f"arm_{joint} {degrees:.0f}°가 한도 [{np.degrees(lower[joint]):.0f}°, {np.degrees(upper[joint]):.0f}°] 밖"
            )
        elif min(upper[joint] - q[joint], q[joint] - lower[joint]) < near_margin:
            risky.append(f"arm_{joint} {degrees:.0f}°가 한도까지 {np.degrees(near_margin):.0f}° 안")

    for (a, trigger, b), angle in zip(SINGULAR_PAIRS, axis_pair_angles(axes)[0]):
        if angle < singular_margin:
            risky.append(
                f"회전축 {a}-{b} 사이 {np.degrees(angle):.0f}°로 특이점에 가까움 (arm_{trigger} {np.degrees(q[trigger]):.0f}°)"
            )

    if sigma_min < READY_MIN_SIGMA:
        risky.append(f"자코비안 최소 특이값 {sigma_min:.3f}로 특이점에 가까움 (기준 {READY_MIN_SIGMA})")

    excess = range_excess(q, comfort_ranges)

    for joint in np.flatnonzero(excess):
        lo, hi = comfort_ranges[joint]
        risky.append(
            f"arm_{joint} {np.degrees(q[joint]):.0f}°가 편한 범위 [{np.degrees(lo):.0f}°, {np.degrees(hi):.0f}°] 밖"
        )

    return invalid, risky
