"""Check that both wrist force/torque sensors report at the robot's 100 Hz control rate. Connects read-only: no power, servo or commands.

    python check_ft.py --address 192.168.30.1:50051 --model a

Each sample must be fresh within one control period, so FT maps 1:1 onto the joint angles of the same robot state.
Push gently on a wrist while it runs to see the values react.
"""

import argparse
import sys
import time

import numpy as np
import rby1_sdk as rby

SIDES = ("right", "left")
# 2026-12-21 user: FT must follow the robot's 100 Hz control period and map 1:1 to the joint angles.
CONTROL_PERIOD_S = 0.01
PRINT_PERIOD_S = 0.5
FLOAT32_MAX = float(np.finfo(np.float32).max)  # same bound as the rby1_ft dataset check


def read(robot):
    """One robot state: its timestamp [s], and per arm force [N], torque [Nm] and time since the FT last updated [s]."""
    state = robot.get_state()
    sensors = {}

    for side in SIDES:
        ft = getattr(state, f"ft_sensor_{side}")
        sensors[side] = (np.array(ft.force, dtype=float), np.array(ft.torque, dtype=float), ft.time_since_last_update.total_seconds())

    return state.timestamp.timestamp(), sensors


def collect(robot, seconds):
    """Sample at the control period for seconds, printing the latest values every PRINT_PERIOD_S."""
    samples = []
    start = next_time = next_print = time.perf_counter()

    while time.perf_counter() - start < seconds:
        stamp, sensors = read(robot)
        samples.append((stamp, sensors))
        now = time.perf_counter()

        if now >= next_print:
            next_print += PRINT_PERIOD_S
            print("  ".join(
                f"{side}: F {np.array2string(f, precision=1, suppress_small=True)} N  T {np.array2string(t, precision=2, suppress_small=True)} Nm"
                f"  age {1000 * age:5.1f} ms" for side, (f, t, age) in sensors.items()
            ), flush=True)

        next_time += CONTROL_PERIOD_S
        time.sleep(max(0.0, next_time - time.perf_counter()))

    return samples


def judge(samples, side):
    """Return (problems, summary). Fails on values outside float32, values that never change, or any sample older than one control period."""
    values = np.array([np.concatenate(s[1][side][:2]) for s in samples])
    ages = np.array([s[1][side][2] for s in samples])
    problems = []

    if not np.all(np.abs(values) <= FLOAT32_MAX):
        problems.append("values are not finite or exceed float32 (no sensor, or uninitialized data)")

    changes = int(np.count_nonzero(np.any(np.diff(values, axis=0) != 0.0, axis=1)))

    if changes == 0:
        problems.append("values never changed (sensor not updating)")

    late = int(np.count_nonzero(ages > CONTROL_PERIOD_S))

    if late:
        problems.append(f"{late} of {len(ages)} samples older than {1000 * CONTROL_PERIOD_S:.0f} ms (max {1000 * ages.max():.1f} ms)")

    duration = samples[-1][0] - samples[0][0]
    rate = changes / duration if duration > 0 else 0.0
    summary = f"FT changed {rate:.0f} times/s, age p50 {1000 * np.median(ages):.1f} ms, p99 {1000 * np.percentile(ages, 99):.1f} ms, max {1000 * ages.max():.1f} ms"
    return problems, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--address", required=True, help="robot address, e.g. 192.168.30.1:50051")
    parser.add_argument("--model", choices=("a", "m"), required=True, help="robot model")
    parser.add_argument("--seconds", type=float, default=10.0, help="how long to sample (default 10)")
    args = parser.parse_args()

    robot = rby.create_robot(args.address, args.model)

    if not robot.connect():
        sys.exit(f"Could not connect to the robot: {args.address}")

    try:
        print(f"Sampling for {args.seconds:.0f} s at {1 / CONTROL_PERIOD_S:.0f} Hz. Push gently on a wrist to see it react.")
        samples = collect(robot, args.seconds)
    except KeyboardInterrupt:
        sys.exit("\nStopped before the check finished.")
    finally:
        robot.disconnect()

    stamps = np.array([s[0] for s in samples])
    duration = stamps[-1] - stamps[0]
    state_rate = np.count_nonzero(np.diff(stamps) > 0) / duration if duration > 0 else 0.0
    print(f"\n{len(samples)} samples, robot state updated {state_rate:.0f} times/s")
    failed = False

    for side in SIDES:
        problems, summary = judge(samples, side)
        print(f"{side}: {'FAIL' if problems else 'OK'} | {summary}")

        for problem in problems:
            print(f"  - {problem}")

        failed = failed or bool(problems)

    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
