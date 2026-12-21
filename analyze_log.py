"""Summarize teleop run logs for tuning: loop timing, lag while pushing, motion after release, torque headroom and slowdowns.

Read-only. Works on free driving: pushes and releases are found from the logged mouse input.
With no paths it reads the newest examples/logs/teleop_*.csv (where --log writes); with several it also prints a comparison table.
    python analyze_log.py [examples/logs/teleop_YYYYMMDD_HHMMSS.csv ...]
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

SIDES = ("right", "left")
AXES = ("x", "y", "z")
STEADY_HOLD_S = 0.3  # input unchanged this long counts as steady pushing
RELEASE_MIN_PUSH_S = 0.2  # shorter taps are not judged as releases
RELEASE_WINDOW_S = 1.5  # the hand is judged this long after release, or until the next push
RELEASE_MIN_WINDOW_S = 0.6
JUMP_MARGIN_MM = 2.0  # log time and loop dt differ by a few ms, which alone made 1-1.5 mm false jumps (simulator 12/21)
TORQUE_NEAR_LIMIT = 0.9  # ff torque above this fraction of ARM_TORQUE_LIMIT counts as near the limit
HELD_INPUT = 0.05  # raw translation or rotation vector longer than this counts as held (SpaceMouse.DEADZONE in the teleop)
RAW_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")


class Log:
    def __init__(self, path):
        self.path = Path(path)

        with open(self.path, encoding="utf-8", newline="") as file:
            rows = list(csv.reader(file))

        if len(rows) < 3:
            raise ValueError(f"{self.path}: fewer than 2 data rows")

        header = rows[0]
        self.rows = [row for row in rows[1:] if len(row) == len(header)]
        self.dropped = len(rows) - 1 - len(self.rows)  # usually only a last line cut off when the run was killed
        self._index = {name: i for i, name in enumerate(header)}
        self.settings = self._read_settings(self.path.with_name(f"{self.path.stem}_settings.yaml"))
        self.t = self.col("time_s")

    @staticmethod
    def _read_settings(path):
        """Settings dict, or None when the file is missing (copied logs) or unreadable."""
        if not path.exists():
            return None

        text = path.read_text(encoding="utf-8")

        try:
            return json.loads(text)  # current logs write JSON
        except json.JSONDecodeError:
            pass

        try:
            import yaml  # logs before 12/16 wrote YAML; PyYAML is not in requirements.txt
        except ImportError:
            print(f"  WARNING: {path.name} is YAML and PyYAML is not installed; settings ignored")
            return None

        return yaml.safe_load(text)

    def has(self, name):
        return name in self._index

    def col(self, name):
        i = self._index[name]
        return np.array([float(row[i]) if row[i] else np.nan for row in self.rows])

    def text(self, name):
        i = self._index[name]
        return [row[i] for row in self.rows]

    def stack(self, names):
        return np.stack([self.col(name) for name in names], axis=1)

    def setting(self, name):
        return None if self.settings is None else self.settings.get(name)

    @property
    def impedance(self):
        return self.setting("impedance_enabled")


def missing(log, names):
    gone = [name for name in names if not log.has(name)]
    return f"skipped (older log without {gone[0]})" if gone else None


def mean_se(values):
    values = np.asarray(values, dtype=float)

    if len(values) == 0:
        return "n=0"

    se = f"{values.std(ddof=1) / np.sqrt(len(values)):.1f}" if len(values) > 1 else "n/a"
    return f"{values.mean():.1f} ± {se} (max {values.max():.1f}, n={len(values)})"


def median_range(values, digits=1):
    values = np.asarray(values, dtype=float)

    if len(values) == 0:
        return "n=0"

    p10, p50, p90 = np.percentile(values, (10, 50, 90))
    return f"{p50:.{digits}f} [p10 {p10:.{digits}f}, p90 {p90:.{digits}f}] (n={len(values)})"


def push_runs(log, side):
    """Indices i where the input just stopped, with the push start j0 and the last index e of the judged window."""
    t, inp = log.t, log.stack([f"{side}_input_{key}" for key in ("x", "y", "z", "rx", "ry", "rz")])
    push = np.any(inp != 0.0, axis=1)
    releases = []

    for i in range(1, len(t)):
        if not push[i - 1] or push[i]:
            continue

        j0 = i - 1

        while j0 > 0 and push[j0 - 1]:
            j0 -= 1

        if t[i] - t[j0] < RELEASE_MIN_PUSH_S:
            continue

        following = np.flatnonzero(push[i:])
        next_push = i + following[0] if len(following) else len(t)
        e = min(next_push, int(np.searchsorted(t, t[i] + RELEASE_WINDOW_S))) - 1

        if t[e] - t[i] >= RELEASE_MIN_WINDOW_S:
            # Kind from the input just before release; earlier parts of the push no longer move the hand.
            recent = slice(max(j0, int(np.searchsorted(t, t[i] - STEADY_HOLD_S))), i)
            moved, turned = np.any(inp[recent, :3]), np.any(inp[recent, 3:])
            releases.append((i, j0, e, "move+rotate" if moved and turned else "move" if moved else "rotate"))

    return inp, push, releases


def input_dropouts(log, side):
    """(dropped, held, gaps, longest gap [ms]) of cycles where the mouse was held but no report came within INPUT_TIMEOUT_S.

    The teleop zeroes such input, so the arm stops and restarts while the hand still holds the mouse (12/21 impedance log: 43%).
    """
    raw = np.clip(log.stack([f"{side}_raw_{key}" for key in RAW_KEYS]), -1.0, 1.0)
    held = (np.linalg.norm(raw[:, :3], axis=1) > HELD_INPUT) | (np.linalg.norm(raw[:, 3:], axis=1) > HELD_INPUT)
    dropped = held & (log.col(f"{side}_raw_fresh") == 0)
    edges = np.diff(np.concatenate(([0], dropped.astype(int), [0])))
    starts, ends = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    t = log.t
    longest = max((1000.0 * (t[min(e, len(t) - 1)] - t[s]) for s, e in zip(starts, ends)), default=0.0)
    return int(dropped.sum()), int(held.sum()), len(starts), longest


def rotations(log, side, name):
    return Rotation.from_rotvec(log.stack([f"{side}_{name}_r{axis}" for axis in AXES]))


def positions_mm(log, side, name):
    return log.stack([f"{side}_{name}_{axis}" for axis in AXES]) * 1000.0


def release_summary(log, side, inp, releases):
    """Hand motion after the input stops: how far ahead of the target it was, and how far it went past where it settled."""
    t = log.t
    target, actual = positions_mm(log, side, "target"), positions_mm(log, side, "actual")
    target_r, actual_r = rotations(log, side, "target"), rotations(log, side, "actual")
    moves, turns, slides = [], [], []

    for i, j0, e, kind in releases:
        k = max(j0, int(np.searchsorted(t, t[i] - 0.1)))
        motion = actual[i] - actual[k]

        # Direction from the hand's own last motion, so slides during rotation pushes count too.
        if np.linalg.norm(motion) >= 1.0:
            u = motion / np.linalg.norm(motion)
            path = (actual[i:e + 1] - actual[e]) @ u
            moves.append((kind, (actual[i] - target[i]) @ u, path.max(), t[i]))

        if "rotate" in kind:
            turn = (actual_r[i] * actual_r[k].inv()).as_rotvec()

            if np.degrees(np.linalg.norm(turn)) >= 0.5:
                u = turn / np.linalg.norm(turn)
                path = np.degrees((actual_r[i:e + 1] * actual_r[e].inv()).as_rotvec() @ u)
                turns.append((np.degrees((actual_r[i] * target_r[i].inv()).as_rotvec() @ u), path.max()))

        if kind == "rotate":  # the target position is still, so any hand translation after release is a slide
            slides.append(np.linalg.norm(actual[i:e + 1] - actual[i], axis=1).max())

    return moves, turns, slides


def steady_summary(log, side, inp, angular):
    """While the input is held still: the robot's lag behind the sent pose and the lead time actually applied [s]."""
    t = log.t
    main, other = (slice(3, 6), slice(0, 3)) if angular else (slice(0, 3), slice(3, 6))
    lead = log.stack([f"{side}_lead_{key}" for key in (("rx", "ry", "rz") if angular else AXES)])

    if angular:
        command_r, actual_r = rotations(log, side, "command"), rotations(log, side, "actual")
        lead = np.degrees(lead)
    else:
        command, actual = positions_mm(log, side, "command"), positions_mm(log, side, "actual")
        lead = lead * 1000.0

    lags, leads = [], []

    for i in range(len(t)):
        if np.linalg.norm(inp[i, main]) < 0.5 or np.linalg.norm(inp[i, other]) > 0.1:
            continue

        j = int(np.searchsorted(t, t[i] - STEADY_HOLD_S))

        if np.abs(inp[j:i + 1] - inp[i]).max() > 0.05:
            continue

        k = int(np.searchsorted(t, t[i] - 0.1))

        if angular:
            velocity = np.degrees((command_r[i] * command_r[k].inv()).as_rotvec()) / (t[i] - t[k])
        else:
            velocity = (command[i] - command[k]) / (t[i] - t[k])

        speed = np.linalg.norm(velocity)

        if speed < (2.0 if angular else 5.0):  # deg/s or mm/s: held against a limit, not moving
            continue

        u = velocity / speed
        ahead = np.degrees((actual_r[i] * command_r[i].inv()).as_rotvec()) @ u if angular else (actual[i] - command[i]) @ u
        # sent = command + lead, so the actual pose trails sent by lead - (actual - command).
        lags.append((lead[i] @ u - ahead) / speed)
        leads.append(lead[i] @ u / speed)

    return lags, leads


def target_jumps(log, side, inp):
    """Target steps larger than the input allows: cancel_pending on a reversal, or anything unexpected."""
    velocity = log.setting("linear_velocity")

    if velocity is None:
        return None

    target = positions_mm(log, side, "target")
    step = np.linalg.norm(np.diff(target, axis=0), axis=1)
    allowed = 1000.0 * velocity * np.linalg.norm(inp[1:, :3], axis=1) * np.diff(log.t) + JUMP_MARGIN_MM
    return step[step > allowed]


def best_shift_ms(t, a, b, max_shift_s=0.4):
    """Delay of b behind a [ms] from joint velocity correlation on a 2 ms grid."""
    grid = np.arange(t[0], t[-1], 0.002)
    va, vb = np.gradient(np.interp(grid, t, a), grid), np.gradient(np.interp(grid, t, b), grid)
    scores = []

    for k in range(int(max_shift_s / 0.002)):
        x, y = va[:len(va) - k], vb[k:]
        scores.append(x @ y / (np.linalg.norm(x) * np.linalg.norm(y) + 1e-12))

    return 2 * int(np.argmax(scores))


def analyze(log):
    print(f"\n== {log.path}")
    t = log.t
    period = np.diff(t) * 1000.0
    summary = {"log": log.path.stem.removeprefix("teleop_"), "period_ms": np.median(period)}

    if log.dropped:
        print(f"  WARNING: {log.dropped} rows with a wrong column count were skipped")

    if log.settings is None:
        print("  Settings file missing: mode, limits and lead times unknown; checks that need them are skipped.")
        summary["mode"] = "?"
    else:
        mode = "impedance" if log.impedance else "position"
        stiffness = sorted(set(log.setting("arm_stiffness") or []))
        leads = (log.setting("impedance_linear_lead_s"), log.setting("impedance_angular_lead_s"))
        print(f"  Mode {mode}, stiffness {stiffness}, damping ratio {log.setting('arm_damping_ratio')}, "
              f"lead linear/angular {leads[0]}/{leads[1]} s, address {log.setting('robot_address')}")
        summary["mode"] = mode if not log.impedance else f"imp k{'/'.join(f'{s:g}' for s in stiffness)} lead {leads[0]}/{leads[1]}"

    ik = missing(log, [f"{side}_ik_solve_ms" for side in SIDES])

    if ik is None:
        ik = sum(log.col(f"{side}_ik_solve_ms") for side in SIDES)
        ik = f"{np.percentile(ik, 50):.1f} / {np.percentile(ik, 90):.1f} ms"

    print(f"  Loop: {t[-1] - t[0]:.0f} s, period p50/p90/p99/max {' / '.join(f'{v:.1f}' for v in np.percentile(period, (50, 90, 99, 100)))} ms, "
          f"IK both arms p50/p90 {ik}")
    results = []

    for side in SIDES:
        skip = missing(log, [f"{side}_{name}_{key}" for name in ("input", "target", "actual") for key in ("x", "rx")])

        if skip:
            print(f"  {side}: {skip}")
            continue

        inp, push, releases = push_runs(log, side)

        if push.mean() < 0.01:
            print(f"  {side}: not used (pushed in {100 * push.mean():.1f}% of cycles)")
            continue

        row = dict(summary, side=side)
        print(f"  {side}: pushed in {100 * push.mean():.0f}% of cycles, {len(releases)} releases judged")
        skip = missing(log, [f"{side}_raw_{key}" for key in RAW_KEYS] + [f"{side}_raw_fresh"])

        if skip:
            print(f"    Mouse input dropped while held: {skip}")
        else:
            dropped, held, gaps, longest = input_dropouts(log, side)
            row["drop_pct"] = 100.0 * dropped / held if held else np.nan
            print(f"    Mouse input dropped while held: {row['drop_pct']:.1f}% of held cycles ({dropped}/{held}), "
                  f"{gaps} gaps, longest {longest:.0f} ms")

        skip = missing(log, [f"{side}_{name}_{key}" for name in ("command", "lead") for key in ("x", "rx")])

        if skip:
            print(f"    Steady pushing: {skip}")
        else:
            lags, leads = steady_summary(log, side, inp, angular=False)
            print(f"    Steady move: lag behind sent {median_range(lags, 3)} s, lead applied {median_range(leads, 3)} s")
            row["lag_s"], row["lead_s"] = (np.median(lags), np.median(leads)) if lags else (np.nan, np.nan)
            lags, leads = steady_summary(log, side, inp, angular=True)
            print(f"    Steady rotate: lag behind sent {median_range(lags, 3)} s, lead applied {median_range(leads, 3)} s")

        moves, turns, slides = release_summary(log, side, inp, releases)
        print(f"    Release, hand translation: ahead of target {mean_se([m[1] for m in moves])} mm, "
              f"past final rest {mean_se([m[2] for m in moves])} mm")

        for kind in sorted({m[0] for m in moves}):
            group = [m for m in moves if m[0] == kind]
            print(f"      by input {kind}: ahead {mean_se([m[1] for m in group])}, past rest {mean_se([m[2] for m in group])}")

        print(f"      at t[s](ahead/past): {' '.join(f'{m[3]:.1f}({m[1]:+.0f}/{m[2]:.0f})' for m in moves)}")
        print(f"    Release, rotation: ahead of target {mean_se([x[0] for x in turns])} deg, past final rest {mean_se([x[1] for x in turns])} deg")
        print(f"    Hand slide after rotation-only releases: {mean_se(slides)} mm")
        row["ahead_mm"] = np.mean([m[1] for m in moves]) if moves else np.nan
        row["past_mm"] = np.mean([m[2] for m in moves]) if moves else np.nan
        row["past_deg"] = np.mean([x[1] for x in turns]) if turns else np.nan
        row["slide_mm"] = np.mean(slides) if slides else np.nan

        jumps = target_jumps(log, side, inp)
        print("    Target jumps beyond input: " + ("skipped (no settings)" if jumps is None else
              f"{len(jumps)}" + (f", mm {np.round(np.sort(jumps)[::-1][:10], 1).tolist()}" if len(jumps) else "")))

        skip = missing(log, [f"{side}_ik_{name}" for name in ("singular_stop", "singular_shrink", "bounds", "speed_ratio")])

        if skip:
            print(f"    Slowdowns: {skip}")
        else:
            on = push
            stop, shrink = log.col(f"{side}_ik_singular_stop"), log.col(f"{side}_ik_singular_shrink")
            bounds = np.array([bool(text) for text in log.text(f"{side}_ik_bounds")])
            speed_ratio = log.col(f"{side}_ik_speed_ratio")
            # The speed cap acts only in impedance; without settings the mode is unknown.
            capped = "?" if log.impedance is None else f"{100 * ((speed_ratio > 1.0) & bool(log.impedance))[on].mean():.0f}"
            print(f"    While pushing, % of cycles: speed cap {capped}, joint bound {100 * bounds[on].mean():.0f}, "
                  f"singular stop {100 * (stop[on] > 0).mean():.0f}, singular shrink {100 * (shrink[on] < 1.0).mean():.0f}")

        if not log.has(f"{side}_ff_torque0_nm"):
            print("    Torque: not in this log (older format)")
        else:
            ff = np.abs(log.stack([f"{side}_ff_torque{j}_nm" for j in range(7)]))
            measured = np.abs(log.stack([f"{side}_torque{j}_nm" for j in range(7)]))
            limit = log.setting("arm_torque_limit")
            near = "" if limit is None else ", near limit % " + " ".join(
                f"{100 * (ff[:, j] > TORQUE_NEAR_LIMIT * limit[j]).mean():.0f}" for j in range(7))
            print(f"    Torque |max| Nm per joint: ff {' '.join(f'{v:.1f}' for v in ff.max(0))}{near}")
            print(f"                               measured {' '.join(f'{v:.1f}' for v in measured.max(0))}")
            row["near_pct"] = np.nan if limit is None else 100 * max((ff[:, j] > TORQUE_NEAR_LIMIT * limit[j]).mean() for j in range(7))

        if log.has(f"{side}_ref_q0_deg") and log.impedance is False:
            delays = {"sent->ref": [], "ref->q": []}

            for j in range(7):
                sent, ref, q = (log.col(f"{side}_{name}{j}_deg") for name in ("sent_q", "ref_q", "q"))

                if np.ptp(sent) < 5.0:  # joint barely moved: correlation is noise
                    continue

                delays["sent->ref"].append(best_shift_ms(t, sent, ref))
                delays["ref->q"].append(best_shift_ms(t, ref, q))

            print(f"    Position-mode delay per moving joint [ms]: {delays}")

        results.append(row)

    return results


def compare(rows):
    print("\n== Comparison (means per arm; lag/lead are medians while pushing steadily)")
    columns = (("log", "{}"), ("side", "{}"), ("mode", "{}"), ("period_ms", "{:.1f}"), ("drop_pct", "{:.1f}"), ("lag_s", "{:.3f}"), ("lead_s", "{:.3f}"),
               ("ahead_mm", "{:.1f}"), ("past_mm", "{:.1f}"), ("past_deg", "{:.1f}"), ("slide_mm", "{:.1f}"), ("near_pct", "{:.0f}"))
    table = [[name for name, _ in columns]]

    for row in rows:
        table.append(["-" if row.get(name) is None or (isinstance(row.get(name), float) and np.isnan(row[name]))
                      else fmt.format(row[name]) for name, fmt in columns])

    widths = [max(len(line[c]) for line in table) for c in range(len(columns))]

    for line in table:
        print("  " + "  ".join(cell.ljust(width) for cell, width in zip(line, widths)))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="*", type=Path, help="run log CSVs (default: the newest in examples/logs/)")
    args = parser.parse_args()
    paths = args.logs

    if not paths:
        found = sorted((Path(__file__).resolve().parent / "examples" / "logs").glob("teleop_*[0-9].csv"))

        if not found:
            sys.exit("No examples/logs/teleop_*.csv found; pass log paths.")

        paths = [found[-1]]

    rows = []

    for path in paths:
        try:
            log = Log(path)
        except ValueError as exc:  # an empty log from a run stopped before control started
            print(f"\n== {path}\n  SKIPPED: {exc}")
            continue

        rows += analyze(log)

    if len(paths) > 1 and rows:
        compare(rows)


if __name__ == "__main__":
    main()
