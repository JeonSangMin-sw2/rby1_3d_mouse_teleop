"""replay_input.py 기록 여러 개를 설정별로 묶어 구간마다 평균 ± 표준오차를 낸다. 파일을 고치지 않는다.

    python scripts/reversal_metrics.py base:logs/teleop_A.csv base:logs/teleop_B.csv acc:logs/teleop_C.csv

지표 (재생한 팔, 구간마다):
- 공통: 손 방향각(명령 손 이동과 입력 방향 사이), 후처리 걸림(속도 축소·가속도 제한 주기 비율),
  IK 안 가속도 범위에 걸린·양보한 주기 비율(ik_acceleration_in_solver 기록만)
- 직선 구간: 끝까지 민 동안 실제 손 속도 비율, 반대로 민 뒤 반응 시간·0.3초 이동·0.5초 옆 흔들림·되돌아간 관절 수·
  q5 명령 펄스, 손 뗀 뒤 더 간 거리, 회전 입력 없을 때 명령 손 자세가 목표에서 벗어난 최대 각
- limit_ 구간(반대로 민 뒤 1.5초): 반대쪽 튐, 옆 흔들림, 관절 속도 부호 반전, 빠져나온 거리, 팔꿈치 최대 각
- 파일 전체: 제어 주기 간격 p99, IK 풀이 시간 p99
"""

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

SIDES = ("right", "left")
FULL_INPUT = 0.9
STEADY_AFTER_S = 0.4  # 끝까지 민 뒤 이만큼 지난 표본만 정상 속도로 본다 (lead_metrics.py와 같음)
WINDOW_S = 1.5  # 반대로 민 뒤 보는 구간
LURCH_AFTER_S = 0.3  # 반대쪽 튐은 지연이 끝난 뒤부터 본다
MOVING_MPS = 0.01
FLIP_MIN_DPS = 2.0


def load(path):
    rows = list(csv.reader(open(path, encoding="utf-8")))
    header, data = rows[0], rows[1:]
    columns = {name: i for i, name in enumerate(header)}
    config = yaml.safe_load(open(Path(path).with_name(f"{Path(path).stem}_settings.yaml"), encoding="utf-8"))
    return columns, data, config


def velocity(t, x, k=2):
    v = np.zeros_like(x)
    v[k:-k] = (x[2 * k:] - x[:-2 * k]) / (t[2 * k:] - t[:-2 * k])[:, None]
    return v


def segments(columns, data):
    events = [r[columns["events"]] for r in data]
    starts = [i for i, e in enumerate(events) if "재생 구간: " in e]
    names = [events[i].split("재생 구간: ")[1].split("'")[0] for i in starts]
    return [(name, start, starts[k + 1] if k + 1 < len(starts) else len(data)) for k, (name, start) in enumerate(zip(names, starts))]


def segment_metrics(name, columns, rows, config):
    def col(key):
        return np.array([float(r[columns[key]]) for r in rows])

    side = next(s for s in SIDES if any(abs(col(f"{s}_input_{k}")).max() > 0 for k in ("x", "y", "z", "rx", "ry", "rz")))
    t = col("time_s")
    inp = np.stack([col(f"{side}_input_{k}") for k in ("x", "y", "z", "rx", "ry", "rz")], 1)
    linear = np.linalg.norm(inp[:, :3], axis=1) > 0
    norm = np.linalg.norm(inp, axis=1)
    pressed = norm > 0
    result = {}

    speed_ratio = col(f"{side}_ik_speed_ratio")
    accel_clip = col(f"{side}_ik_accel_clip_dps")
    result["후처리 속도 축소 %"] = 100 * np.mean(speed_ratio[pressed] > 1.0 + 1e-6)
    result["후처리 가속도 제한 %"] = 100 * np.mean(accel_clip[pressed] > 0.01)

    if f"{side}_ik_accel_active" in columns:
        result["IK 가속도 범위 걸림 %"] = 100 * np.mean(col(f"{side}_ik_accel_active")[pressed] > 0)
        result["가속도 양보 %"] = 100 * np.mean(col(f"{side}_ik_accel_yield")[pressed] > 0)

    if not linear.any():
        return result

    norot = np.linalg.norm(inp[:, 3:], axis=1) == 0
    target_r = Rotation.from_rotvec(np.stack([col(f"{side}_target_r{k}") for k in "xyz"], 1)[norot])
    command_r = Rotation.from_rotvec(np.stack([col(f"{side}_command_r{k}") for k in "xyz"], 1)[norot])
    result["회전 입력 없을 때 명령 손 자세 오차 최대 deg"] = float(np.rad2deg(np.max((target_r * command_r.inv()).magnitude())))

    u = inp[:, :3] / np.maximum(np.linalg.norm(inp[:, :3], axis=1), 1e-9)[:, None]
    act = np.stack([col(f"{side}_actual_{k}") for k in "xyz"], 1)
    cmd = np.stack([col(f"{side}_command_{k}") for k in "xyz"], 1)
    va, vc = velocity(t, act), velocity(t, cmd)

    speed_c = np.linalg.norm(vc, axis=1)
    use = pressed & (speed_c > 0.02)
    cosine = np.sum(vc[use] * u[use], axis=1) / speed_c[use]
    result["손 방향각 deg"] = float(np.mean(np.rad2deg(np.arccos(np.clip(cosine, -1, 1))))) if use.any() else np.nan

    since = np.zeros(len(t))
    for i in range(1, len(t)):
        same = pressed[i] and pressed[i - 1] and u[i] @ u[i - 1] > 0
        since[i] = since[i - 1] + (t[i] - t[i - 1]) if same else 0.0
    steady = (norm > FULL_INPUT) & (since > STEADY_AFTER_S)
    if steady.any():
        result["손 속도 비율"] = float(np.mean(np.sum(va[steady] * u[steady], axis=1)) / config["linear_velocity"])

    flips = [i for i in range(1, len(t)) if pressed[i] and pressed[i - 1] and u[i] @ u[i - 1] < 0]
    if flips:
        i0 = flips[0]
        moving = np.flatnonzero(va[i0:] @ u[i0] > MOVING_MPS)
        result["반응 s"] = float(t[i0 + moving[0]] - t[i0]) if len(moving) else np.nan
        # 반응 s는 명령이 튀어 10 mm/s를 먼저 넘으면 좋게 나와서(12/03 free_z), 판정은 0.3초 동안 실제 이동으로 한다.
        result["반대로 민 뒤 0.3초 이동 mm"] = 1000 * float((act[np.searchsorted(t, t[i0] + 0.3)] - act[i0]) @ u[i0])
        early = slice(i0, np.searchsorted(t, t[i0] + 0.5))
        lateral = va[early] - np.outer(va[early] @ u[i0], u[i0])
        result["반대로 민 뒤 0.5초 옆 흔들림 mm/s"] = 1000 * float(np.sqrt(np.mean(np.sum(lateral**2, 1))))
        # 처음 0.15초에 나중(0.3~0.5초) 방향과 반대로 3°/s 넘게 돈 관절 수. 다른 관절을 끌어다 쓰고 되돌리는 것.
        step = np.stack([col(f"{side}_ik_step{j}_dps") for j in range(7)], 1)
        after = np.sign(np.mean(step[np.searchsorted(t, t[i0] + 0.3):np.searchsorted(t, t[i0] + 0.5)], 0))
        first = (t > t[i0] + 0.02) & (t < t[i0] + 0.15)
        result["되돌아간 관절 수"] = float(np.sum(np.any((np.sign(step[first]) == -after) & (np.abs(step[first]) > 3.0), 0)))
        # 반대로 민 직후 arm_5에 짧은 펄스가 생기면 시뮬레이터가 이 관절만 다르게 따라가 손이 옆으로 흔들렸다(12/03 limit_z).
        settle = np.mean(step[np.searchsorted(t, t[i0] + 0.3):np.searchsorted(t, t[i0] + 0.5), 5])
        result["반대로 민 뒤 q5 명령 펄스 dps"] = float(np.max(np.abs(step[(t > t[i0] + 0.02) & (t < t[i0] + 0.2), 5] - settle)))

    releases = [i for i in range(1, len(t)) if pressed[i - 1] and not pressed[i]]
    over = []
    for i in releases:
        end = np.searchsorted(t, t[i] + 1.0)
        over.append(float(np.max((act[i:end] - act[i]) @ u[i - 1])))
    if over:
        result["손 뗀 뒤 더 간 거리 mm"] = 1000 * float(np.mean(over))

    if name.startswith("limit_") and flips:
        i0 = flips[0]
        i1 = np.searchsorted(t, t[i0] + WINDOW_S)
        late = slice(np.searchsorted(t, t[i0] + LURCH_AFTER_S), i1)
        window = slice(i0, i1)
        direction = u[i0]
        result["반대쪽 튐 mm/s"] = 1000 * float(np.max(-(va[late] @ direction)))
        lateral = va[window] - np.outer(va[window] @ direction, direction)
        result["옆 흔들림 RMS mm/s"] = 1000 * float(np.sqrt(np.mean(np.sum(lateral**2, 1))))
        q = np.stack([col(f"{side}_q{j}_deg") for j in range(7)], 1)
        qd = velocity(t, q)[window]
        sign = np.where(np.abs(qd) < FLIP_MIN_DPS, 0, np.sign(qd))
        result["관절 부호 반전 합"] = float(sum(np.sum(s[s != 0][1:] != s[s != 0][:-1]) for s in sign.T))
        result["빠져나온 거리 mm"] = 1000 * float((act[i1 - 1] - act[i0]) @ direction)
        result["팔꿈치 최대 deg"] = float(np.max(q[:, 3]))

    return result


def file_metrics(columns, data):
    t = np.array([float(r[columns["time_s"]]) for r in data])
    result = {"제어 주기 p99 ms": 1000 * float(np.percentile(np.diff(t), 99))}
    for side in SIDES:
        key = f"{side}_ik_solve_ms"
        if key in columns:
            values = np.array([float(r[columns[key]]) for r in data])
            result[f"{side} IK 풀이 p99 ms"] = float(np.percentile(values, 99))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", metavar="LABEL:CSV")
    args = parser.parse_args()

    table = defaultdict(lambda: defaultdict(lambda: defaultdict(list)))  # 구간 → 지표 → 라벨 → 값들
    labels = []

    for item in args.runs:
        label, _, path = item.partition(":")
        labels += [label] if label not in labels else []
        columns, data, config = load(path)

        for name, start, end in segments(columns, data):
            for key, value in segment_metrics(name, columns, data[start:end], config).items():
                table[name][key][label].append(value)

        for key, value in file_metrics(columns, data).items():
            table["(파일 전체)"][key][label].append(value)

    for name, metrics in table.items():
        print(f"\n[{name}]")
        print(f"  {'지표':24s}" + "".join(f"{label:>22s}" for label in labels))
        for key, by_label in metrics.items():
            cells = []
            for label in labels:
                values = np.array(by_label.get(label, []), dtype=float)
                values = values[~np.isnan(values)]
                if len(values) == 0:
                    cells.append(f"{'-':>22s}")
                    continue
                se = np.std(values, ddof=1) / np.sqrt(len(values)) if len(values) > 1 else np.nan
                cells.append(f"{np.mean(values):11.3f} ± {se:6.3f} n{len(values)}".rjust(22))
            print(f"  {key:24s}" + "".join(cells))


if __name__ == "__main__":
    main()
