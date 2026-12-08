"""실행 기록(logs/teleop_*.csv)에서 반응성·선행 한도 지표를 뽑는다. 파일을 고치지 않는다.

    python scripts/lead_metrics.py logs/teleop_20261130_144222.csv

replay_input.py가 남긴 "재생 구간: 이름" 로그가 있으면 구간마다, 없으면 파일 전체로 계산한다.
지표 (팔마다, 그 구간에 입력이 있는 팔만):
- 끝까지 민 동안(입력 크기 > 0.9) 실제 손 속도와 설정 속도 대비 비율, 선행 한도(실제 기준)에 걸린 비율
- 명령→실제 지연: 실제 자세가 몇 초 전 명령 자세와 가장 가까운지 (명령 열이 있는 기록만)
- 목표가 명령보다 앞선 양 (쌓임)
- 손 뗀 뒤 더 간 거리, 반대로 민 뒤 반대로 움직이기 시작할 때까지 걸린 시간
- 제어 주기 간격
"""

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

SIDES = ("right", "left")
FULL_INPUT = 0.9  # 입력 크기(-1~1 twist의 노름)가 이보다 크면 끝까지 민 것으로 본다
# 끝까지 민 뒤 이 시간이 지난 표본만 "정상 속도"로 본다. 지연 0.15초 + 선행이 차는 시간 + 가다 서다 한 주기가 약 0.4초라
# 0.3초로 두면 지연 모델 기록에서 0.7초 민 구간이 정상 상태보다 11% 빠르게 나왔다.
STEADY_AFTER_S = 0.5
MIN_STEADY_RUN_S = 0.3  # 정상 구간이 이보다 짧으면 평균 속도에서 뺀다 (짧으면 지연 때문에 아직 덜 움직인 몫이 섞인다)
SATURATED = 0.95  # 선행이 한도의 이 비율 이상이면 한도에 걸린 것으로 본다
RELEASE_MIN_PUSH_S = 0.2  # 이 시간 이상 민(입력 > 0.5) 뒤 0이 되면 "손 뗌"으로 본다
RELEASE_WINDOW_S = 1.0  # 손 뗀 뒤 이 시간 동안 더 간 거리를 잰다
REVERSAL_GAP_S = 0.3  # 이 시간 안에 입력 방향이 반대(내적 < 0)로 바뀌면 "반대로 밂"으로 본다
RESPONSE_SPEED_RATIO = 0.1  # 반대 방향 속도가 설정 속도의 이 비율을 넘으면 반응한 것으로 본다
MAX_LAG_S = 0.5
VELOCITY_HALF_WINDOW = 2  # 속도는 앞뒤 2행(약 ±20 ms) 차분으로 잰다


def load(path):
    with open(path, encoding="utf-8") as file:
        rows = list(csv.reader(file))

    header, rows = rows[0], rows[1:]
    columns = {name: index for index, name in enumerate(header)}
    events = [row[columns["events"]] for row in rows]
    cache = {}

    def column(name):
        if name not in cache:
            cache[name] = np.array([float(row[columns[name]]) for row in rows])

        return cache[name]

    return columns, column, events


def load_settings(path):
    snapshot = path.with_name(f"{path.stem}_settings.yaml")

    if snapshot.exists():
        with open(snapshot, encoding="utf-8") as file:
            return yaml.safe_load(file), str(snapshot)

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from lerobot_teleoperator_spacemouse4rby1 import settings

    print(f"경고: 설정 사본 {snapshot.name}이 없어 지금 settings.yaml 값으로 계산합니다. 기록 당시 값과 다를 수 있습니다.")
    return {key: getattr(settings, key.upper()) for key in settings.KEYS}, str(settings.SETTINGS_PATH)


def segments(events):
    """(이름, 시작 행, 끝 행) 목록. "재생 구간: 이름" 로그로 나눈다."""
    marks = [(index, text.split("재생 구간: ", 1)[1].split("'")[0]) for index, text in enumerate(events) if "재생 구간: " in text]

    if not marks:
        return [("전체", 0, len(events))]

    ends = [index for index, _ in marks[1:]] + [len(events)]
    return [(name, start, end) for (start, name), end in zip(marks, ends)]


def velocity(t, values):
    k = VELOCITY_HALF_WINDOW
    result = np.zeros_like(values)
    result[k:-k] = (values[2 * k:] - values[:-2 * k]) / (t[2 * k:] - t[:-2 * k])[:, None]
    return result


def run_lengths(mask, t):
    """mask가 연속으로 참이 된 뒤 지난 시간 [s] (거짓이면 0)."""
    since = np.zeros(len(mask))
    start = None

    for index, value in enumerate(mask):
        start = (t[index] if start is None else start) if value else None
        since[index] = 0.0 if start is None else t[index] - start

    return since


def runs(mask):
    """mask가 연속으로 참인 구간마다 (첫 행, 마지막 행)."""
    edges = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    return list(zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1) - 1))


def steady_runs(raw, full, t):
    """끝까지 민 같은 방향 구간마다, 시작 STEADY_AFTER_S 뒤부터 끝까지 (첫 행, 마지막 행). MIN_STEADY_RUN_S보다 짧으면 뺀다.

    끝까지 민 채 곧바로 반대로 밀면 full은 이어지므로 방향이 바뀌는 행에서 나눈다.
    """
    unit = raw / np.maximum(np.linalg.norm(raw, axis=1), 1e-12)[:, None]
    result = []

    for start, end in runs(full):
        turns = [index for index in range(start + 1, end + 1) if unit[index] @ unit[index - 1] < 0.99]

        for piece_start, piece_end in zip([start, *turns], [*(index - 1 for index in turns), end]):
            first = np.searchsorted(t, t[piece_start] + STEADY_AFTER_S)

            if first <= piece_end and t[piece_end] - t[first] >= MIN_STEADY_RUN_S:
                result.append((first, piece_end))

    return result


def percentiles(values, points=(50, 90, 100)):
    if len(values) == 0:
        return "-"

    return " / ".join(f"{v:.3f}" for v in np.percentile(values, points))


def estimate_lag(position_actual, position_command, moving, dt):
    """실제 자세와 가장 가까운 명령 자세가 몇 행 전 것인지로 잰 지연 [s]. 명령 열이 비었거나 움직임이 없으면 None."""
    best = None

    for shift in range(int(MAX_LAG_S / dt) + 1):
        index = np.flatnonzero(moving[shift:]) + shift
        if len(index) < 10:
            return None

        error = np.mean(np.linalg.norm(position_actual[index] - position_command[index - shift], axis=1))

        if best is None or error < best[1]:
            best = (shift, error)

    return best[0] * dt


def arm_metrics(t, column, columns, side, config):
    speed_setting = config["linear_velocity"]
    angular_setting = config["angular_velocity"]
    impedance = config["impedance_enabled"]
    lead_m = config["impedance_max_target_lead_m" if impedance else "max_target_lead_m"]
    lead_rad = config["impedance_max_target_lead_rad" if impedance else "max_target_lead_rad"]

    def stack(kind, keys):
        return np.stack([column(f"{side}_{kind}_{key}") for key in keys], axis=1)

    linear_in = stack("input", "xyz")
    angular_in = stack("input", ("rx", "ry", "rz"))
    target, actual = stack("target", "xyz"), stack("actual", "xyz")
    target_r = Rotation.from_rotvec(stack("target", ("rx", "ry", "rz")))
    actual_r = Rotation.from_rotvec(stack("actual", ("rx", "ry", "rz")))
    has_command = f"{side}_command_x" in columns
    command = stack("command", "xyz") if has_command else None

    result = {}
    linear_norm = np.linalg.norm(linear_in, axis=1)
    angular_norm = np.linalg.norm(angular_in, axis=1)

    if not np.any(linear_norm > 0) and not np.any(angular_norm > 0):
        return None

    lead = np.linalg.norm(target - actual, axis=1)
    lead_angle = np.linalg.norm((target_r * actual_r.inv()).as_rotvec(), axis=1)

    def linear_travel(start, end, direction):
        return (actual[end] - actual[start]) @ direction

    def angular_travel(start, end, direction):
        return (actual_r[end] * actual_r[start].inv()).as_rotvec() @ direction

    for name, raw, norm, travel, setting, gap, cap, unit in (
        ("이동", linear_in, linear_norm, linear_travel, speed_setting, lead, lead_m, "m/s"),
        ("회전", angular_in, angular_norm, angular_travel, angular_setting, lead_angle, lead_rad, "rad/s"),
    ):
        full = norm > FULL_INPUT

        if not np.any(full):
            continue

        result[f"{name}: 끝까지 민 시간 [s]"] = f"{np.sum(np.diff(t, prepend=t[0])[full]):.2f}"
        # 순간 속도의 중앙값은 선행 한도에 걸려 가다 서다 할 때 실제보다 크게 나와서, 끝까지 민 구간마다 이동량 ÷ 시간으로 잰다.
        speeds = []
        for start, end in steady_runs(raw, full, t):
            direction = raw[start] / norm[start]
            speeds.append(travel(start, end, direction) / (t[end] - t[start]))
        if speeds:
            result[f"{name}: 끝까지 민 동안 평균 속도 p50/min/max [{unit}]"] = (
                f"{percentiles(speeds, (50, 0, 100))} ({len(speeds)}구간)"
            )
            result[f"{name}: 평균 속도 ÷ 설정 (p50)"] = f"{np.median(speeds) / setting:.2f}"
        result[f"{name}: 선행 한도에 걸린 비율"] = f"{np.mean(gap[full] >= SATURATED * cap):.2f} (한도 {cap})"

    if has_command:
        moving = linear_norm > 0
        dt = float(np.median(np.diff(t)))
        lag = estimate_lag(actual, command, moving, dt)
        result["명령→실제 지연 [s]"] = "-" if lag is None else f"{lag:.2f}"
        result["목표가 명령보다 앞선 거리 p50/p90/max [m] (입력 중)"] = percentiles(np.linalg.norm(target - command, axis=1)[moving])

    pushed_for = run_lengths(linear_norm > 0.5, t)
    releases, responses = [], []
    strong_push_time = -np.inf  # RELEASE_MIN_PUSH_S 이상 세게(입력 > 0.5) 민 마지막 시각

    for index in range(1, len(t)):
        if pushed_for[index] >= RELEASE_MIN_PUSH_S:
            strong_push_time = t[index]

        # 마우스는 손을 떼도 감도 커브를 지나며 줄어들다 0이 되므로, 세게 민 직후(REVERSAL_GAP_S 안) 0이 된 때를 손 뗌으로 본다.
        if linear_norm[index - 1] > 0.0 and linear_norm[index] == 0.0 and t[index] - strong_push_time <= REVERSAL_GAP_S:
            direction = linear_in[index - 1] / linear_norm[index - 1]
            end = np.searchsorted(t, t[index] + RELEASE_WINDOW_S)
            # 창 안에 다시 입력이 들어오면 그 앞에서 자른다 (회전 입력 포함).
            again = np.flatnonzero((linear_norm[index:end] > 0.0) | (angular_norm[index:end] > 0.0))
            if len(again):
                end = index + again[0]
            if end < len(t):
                releases.append(float((actual[end] - actual[index]) @ direction))

    last_push = None
    linear_velocity = velocity(t, actual)

    for index in range(len(t)):
        if linear_norm[index] == 0.0:
            continue

        direction = linear_in[index] / linear_norm[index]

        if last_push is not None and t[index] - t[last_push[0]] <= REVERSAL_GAP_S and direction @ last_push[1] < 0.0:
            end = np.searchsorted(t, t[index] + RELEASE_WINDOW_S)
            moved = linear_velocity[index:end] @ direction > RESPONSE_SPEED_RATIO * speed_setting
            reacted = np.flatnonzero(moved)
            # 창 안에 반응이 없으면 inf로 남겨 결과에 드러낸다.
            responses.append(float(t[index + reacted[0]] - t[index]) if len(reacted) else float("inf"))

        last_push = (index, direction)

    result["손 뗀 뒤 더 간 거리 p50/p90/max [m]"] = f"{percentiles(releases)} ({len(releases)}회)"
    reacted = [value for value in responses if np.isfinite(value)]
    result["반대로 민 뒤 반응 시간 p50/p90/max [s]"] = (
        f"{percentiles(reacted)} ({len(responses)}회 중 {RELEASE_WINDOW_S:.0f}초 안에 반응 없음 {len(responses) - len(reacted)}회)"
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", type=Path)
    args = parser.parse_args()

    columns, column, events = load(args.csv)
    config, source = load_settings(args.csv)
    t_all = column("time_s")
    print(f"기록: {args.csv}")
    print(f"설정: {source} (impedance_enabled={config['impedance_enabled']}, "
          f"command_minimum_time_s={config['command_minimum_time_s']}, 주소 {config['robot_address']})")
    if not any(f"{side}_command_x" in columns for side in SIDES):
        print("참고: 명령 자세 열이 없는 기록이라 지연·쌓임 지표는 빠집니다.")

    for name, start, end in segments(events):
        t = t_all[start:end]
        rows = range(start, end)
        print(f"\n== 구간 {name} ({t[-1] - t[0]:.1f} s)")
        intervals = np.diff(t) * 1000
        print(f"  제어 주기 간격 p50/p99/max [ms]: {percentiles(intervals, (50, 99, 100))}")

        for side in SIDES:
            metrics = arm_metrics(t, lambda key: column(key)[rows.start:rows.stop], columns, side, config)
            if metrics is None:
                continue

            print(f"  [{side}]")
            for key, value in metrics.items():
                print(f"    {key}: {value}")


if __name__ == "__main__":
    main()
