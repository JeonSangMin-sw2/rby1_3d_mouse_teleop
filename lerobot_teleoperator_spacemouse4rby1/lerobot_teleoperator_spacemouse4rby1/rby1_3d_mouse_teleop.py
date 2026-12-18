"""Teleoperate both RB-Y1 arms with two 3D mice (SpaceMouse). This single file is the whole program.

    python examples/rby1_3d_mouse_teleop.py --address 127.0.0.1:50051 --model m --mode position --no_gripper   # simulator
    python examples/rby1_3d_mouse_teleop.py --address 192.168.30.1:50051 --model a --mode impedance            # real robot (on the robot UPC)

Sequence: mouse setup -> robot connection and power -> gripper -> ready pose -> 100 Hz teleop + terminal monitor (20 Hz).
On first use, follow the SpaceMouse setup in README.md and check the mice with check_mouse.py.
Change values in the user settings below. Keys: r ready pose, i reinitialize (after the robot stopped), Ctrl+C quit.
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
from contextlib import ExitStack
from pathlib import Path

import numpy as np
import pyspacemouse
import rby1_sdk as rby
from rby1_sdk import upc
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

# User settings: everything from here to ROTATION_CURVE_TEMPERATURE.

# Filter switches. All were turned off to check them one at a time (2026-12-16 user decision).
# Removed (2026-12-18 user: "remove as recommended"): acceleration limit, elbow retract, posture adjustment, stop settling, per-joint lead limit.
# In the simulator retract and settling never engaged; the acceleration limit overshot the singular boundary 1.38x and drifted 32° at zero input in impedance.
# Removed the mouse axis filter (ignore axes under 30% of the largest) (2026-12-18 user: "remove"): it was off and never missed.
# The sensitivity curve is no longer a filter and always applies (2026-12-18 user: "keep it always on and remove the flag").
# Always active regardless of filters: joint limits, URDF max joint speed, singular stop, target lead limit (TARGET_STEP_LIMIT_*), deadzone, curve.
FILTERS = {
    # 2026-12-17 user: "apply it to impedance only".
    "impedance_joint_speed_cap": True,  # 1. If a joint exceeds URDF limit × IMPEDANCE_MAX_JOINT_SPEED_RATIO, slow the whole hand uniformly
    # 2026-12-18 user: "no problem in use and it prevents inertia errors, so keep it on".
    "joint_limit_slowdown": True,  # 2. Slow a joint as it approaches its limit
}

# --- Robot ---
ROBOT_ADDRESS = "127.0.0.1:50051"  # address used without --address (simulator)
UNLIMITED_MODE = False  # enable the control manager in unlimited mode (joint ranges are not checked)
READY_POSE_DEG = {  # default A/M ready pose from the rby1-sdk examples
    "torso": [0.0, 45.0, -90.0, 45.0, 0.0, 0.0],
    "right_arm": [0.0, -5.0, 0.0, -120.0, 0.0, 70.0, 0.0],
    "left_arm": [0.0, 5.0, 0.0, -120.0, 0.0, 70.0, 0.0],
}
READY_MINIMUM_TIME_S = 5.0
TCP_OFFSET_M = [0.0, 0.0, -0.11]  # point the hand moves and rotates about, in the gripper body (ee) frame [m]
MAX_GRIPPER_OPEN = 1000  # how far the gripper opens, 0-1000

# --- Hand speed and commands ---
LINEAR_VELOCITY = 0.1  # hand speed at full mouse push [m/s]
ANGULAR_VELOCITY = 0.5  # hand rotation speed at full mouse twist [rad/s]
# Minimum time for one joint command to reach its target [s]. At 0.1 a full push reached only 71% of max speed (simulator 12/12).
# 0.05 adds sideways wobble after reversing (free_z 12→22 mm/s). If motion stutters or shakes, go back to 0.1.
COMMAND_MINIMUM_TIME_S = 0.05
# How far the target may lead the actual hand along the input direction. Beyond it, input in that direction stops accumulating.
# 2026-12-17 user: "call it target_step_limit", "reduce to 3 cm", "merge" (position and impedance share it). It bounds target-actual distance, not per-cycle change.
# Lead needed at full push ≈ delay × max speed (position ~10 mm, impedance ~20 mm). 1 cm cut position full-push speed by 6% (simulator).
TARGET_STEP_LIMIT_M = 0.03
TARGET_STEP_LIMIT_RAD = 0.35

# --- Impedance gains (--mode impedance) ---
ARM_STIFFNESS = [150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0]
ARM_TORQUE_LIMIT = [40.0, 40.0, 40.0, 30.0, 30.0, 30.0, 30.0]
ARM_DAMPING_RATIO = 1.0
# Velocity compensation: send a pose ahead by commanded hand velocity × this time (straight line in hand space). 0 disables it.
# Larger than the robot delay overshoots on stop. 0.3 (simulator) made the real robot (K150) run 11 mm ahead and slide 16-23 mm during rotation.
# 2026-12-18 user: "Fix both" → 0.2 (measured real-robot lag 0.20 s) and 0.1, since joints follow a rotation lead unevenly (arm_0 0%, arm_3/4 75%).
IMPEDANCE_LINEAR_LEAD_S = 0.2
IMPEDANCE_ANGULAR_LEAD_S = 0.1

# --- Joint limits and singularities ---
# Singular stop (always on): never move to a pose where the worst-direction joint speed at full mouse input exceeds this × the URDF limit.
# 1 means going only as far as the input can be followed within URDF speeds. 2026-12-17 user: boundary 1.0, "singular_stop always exists".
SINGULAR_STOP_SPEED_RATIO = 1.0
IK_SINGULAR_MARGIN_RAD = 0.52  # ready pose check: warn if the angle between axes that align at a singularity is below this (~30°)
ARM_2_INWARD_LIMIT_RAD = 1.571  # how far upper-arm rotation (arm_2) may turn toward the body. Right arm upper, left arm lower (negated)
# Half the elbow stays in around the shoulder→wrist axis: "down" lower half, "up" upper half (boundary horizontal), None off. The hand target wins.
# 2026-12-16 user: "keep the elbow from rising too high, rotate only above or only below", "ELBOW_SIDE first".
ELBOW_SIDE = "down"

# --- Filter values (used only by enabled filters) ---
# impedance_joint_speed_cap: impedance max joint speed as a fraction of URDF max speed. 0.15 gives arm_0-3 27°/s, arm_4/5 54°/s, arm_6 18°/s.
# Simulator (joint damping 50) full pull: command-actual hand gap 108 → 20 mm (0.3 had no effect, 12/17). Retune from real-robot logs.
# 2026-12-18 user: renamed from JOINT_SPEED_CAP_FRACTION ("change both").
IMPEDANCE_MAX_JOINT_SPEED_RATIO = 0.15

# --- IK defaults, mouse ---
IK_POSTURE_WEIGHT = [1.0] * 7  # per-joint reluctance to move, relative to position error 1000/m and rotation error 100/rad
DEADZONE = 0.05  # mouse input below this is ignored
# A reversed input (after the curve) smaller than this is not treated as a reversal: the cap springs back past center on release.
# Bounces in 461 logs peaked at 0.14 (translation) and 0.08 (rotation); one on the real robot (12/18) made the target jump 17 mm.
REVERSAL_MIN_INPUT = 0.15
# Sensitivity curve (always on): larger is slower for small pushes, 0 is linear. 10 gives 23% at half push. A full push stays 1.
# 2026-12-18 user: "looks fine; keep it always on and remove the flag".
TRANSLATION_CURVE_TEMPERATURE = 10.0
ROTATION_CURVE_TEMPERATURE = 6.0

# Fixed values (rarely changed)
SIDES = ("right", "left")
SIDE_NAMES = {"right": "right arm", "left": "left arm"}
EE_LINKS = {"right": "ee_right", "left": "ee_left"}
SWIVEL_LINKS = ("arm_1", "arm_3", "arm_5")  # points that define the elbow swivel angle: shoulder, elbow, wrist link origins
TWIST_KEYS = ("x", "y", "z", "rx", "ry", "rz")
SUPPORTED_MODELS = ("a", "m")
SIMULATOR_ADDRESSES = ("127.0.0.1:50051", "localhost:50051")
LOG_DIR = Path(__file__).resolve().parent / "logs"
FILTER_NAMES = {
    "impedance_joint_speed_cap": "impedance joint speed cap",
    "joint_limit_slowdown": "joint limit slowdown",
}

CONTROL_PERIOD_S = 0.01  # 100 Hz control loop
MONITOR_HZ = 20.0
MAX_DT_S = 0.05  # if a cycle runs late, the target moves by at most this much time
STREAM_HOLD_TIME_S = 30.0
INPUT_TIMEOUT_S = 0.1  # mouse axis input older than this counts as zero
COMBO_WINDOW_S = 0.4  # pressing both buttons within this time toggles the gripper


class SpaceMouse:
    """Opens two SpaceMice, assigns them to the arms, and produces per-arm base-frame input (-1..1) and button state."""

    AXES = ("x", "y", "z", "roll", "pitch", "yaw")
    LOCKS = ("normal", "position_lock", "rotation_lock")  # cycled with the left button
    LOCK_NAMES = {"normal": "none", "position_lock": "position lock", "rotation_lock": "rotation lock"}
    # HID location (report, byte, bit) of the left/right buttons. Button numbers vary by device (the dongle's right is 14), these don't.
    BUTTON_BITS = ((3, 1, 0), (3, 1, 1))
    # Calibration: a horizontal push above this size held for HOLD_S becomes robot forward (+X).
    PUSH_THRESHOLD = 0.3
    HOLD_S = 0.5
    RELEASE_THRESHOLD = 0.08
    MAX_AXIS_ERROR_DEG = 30.0  # re-measure if the push is further than this from a mouse axis (diagonal)
    DEVICE_AXES = (
        ((0.0, 1.0), "forward (+Y)"),
        ((0.0, -1.0), "backward (-Y)"),
        ((1.0, 0.0), "right (+X)"),
        ((-1.0, 0.0), "left (-X)"),
    )

    def __init__(self, say=print):
        self.say = say
        self._stack = ExitStack()
        self._devices = {}
        self._paths = {}  # arm -> device path
        self._device_to_base = {}  # arm -> rotation from device vectors to base vectors
        self._buttons = {side: ButtonTracker(COMBO_WINDOW_S) for side in SIDES}
        self.locks = {side: self.LOCKS[0] for side in SIDES}
        self.gripper_closed = {side: False for side in SIDES}
        # For the run log: last raw 6-axis values and whether they were fresh
        self.raw_axes = {side: np.zeros(6) for side in SIDES}
        self.raw_fresh = {side: False for side in SIDES}

    def connect(self):
        detected = pyspacemouse.get_connected_devices_by_path()

        if len(detected) < len(SIDES):
            raise ConnectionError(
                f"{len(SIDES)} SpaceMice are needed but only {len(detected)} were detected. "
                "See the SpaceMouse setup in README.md and check them with check_mouse.py."
            )

        for path in sorted(detected):
            # HID_Z_UP: +X right, +Y forward, +Z up
            self._devices[path] = self._stack.enter_context(
                pyspacemouse.open_by_path(path, nonblocking=True, axis_convention=pyspacemouse.AxisConvention.HID_Z_UP)
            )

    def disconnect(self):
        self._stack.close()
        self._devices = {}

    @classmethod
    def button_indices(cls, device):
        """Indices of the left and right buttons in the device's button list."""
        specs = [(spec.channel, spec.byte, spec.bit) for spec in device.info.button_specs]

        if not all(bits in specs for bits in cls.BUTTON_BITS):
            raise ValueError(f"Could not find the left/right buttons (report 3, byte 1, bits 0/1) on {device.info.name}.")

        return tuple(specs.index(bits) for bits in cls.BUTTON_BITS)

    @classmethod
    def read_latest(cls, device):
        """Drain pending input reports (up to 64) and return a copy of the last state."""
        last_t = None

        for _ in range(64):
            state = device.read()

            if state.t == last_t:
                break

            last_t = state.t

        result = {axis: float(getattr(state, axis)) for axis in cls.AXES}
        result["buttons"] = tuple(state.buttons[index] for index in cls.button_indices(device))  # (left, right)
        result["t"] = float(state.t)
        return result

    def calibrate(self):
        """Following terminal prompts, assign mice to the right/left arm and map the pushed direction to robot forward (+X)."""
        for side in SIDES:
            name = SIDE_NAMES[side]
            remaining = [path for path in self._devices if path not in self._paths.values()]

            while True:
                print(f"\n[{name}] Push the {name} mouse toward where the robot should move forward, and hold it.", flush=True)
                path, direction = self._wait_push(remaining)
                print(f"  {name} mouse: {path}")
                print("  Got it. Release the mouse.", flush=True)

                while not all(
                    max(abs(state[axis]) for axis in ("x", "y", "z")) < self.RELEASE_THRESHOLD
                    for state in (self.read_latest(self._devices[p]) for p in remaining)
                ):
                    time.sleep(0.01)

                try:
                    matrix, axis_name, error_deg = self.x_axis_to_matrix(direction)
                except ValueError as exc:
                    print(f"  {exc} Push straight along a mouse axis to measure again.")
                    continue

                print(f"  {name} axes set: mouse {axis_name} = robot forward (+X) ({error_deg:.1f}° off the push)")
                self._paths[side], self._device_to_base[side] = path, matrix
                break

    def _wait_push(self, paths):
        """Wait until exactly one mouse is pushed horizontally, more than vertically, for HOLD_S. Returns (path, mean direction)."""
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
                    print("  Both mice moved. Move only one mouse.")
                    warned = True

                held_path = None

            time.sleep(0.01)

    @classmethod
    def x_axis_to_matrix(cls, x_dir):
        """(device -> base rotation, axis name, deviation [deg]) with the mouse axis nearest the pushed direction as robot +X."""
        x_dir = np.asarray(x_dir, dtype=float) / np.linalg.norm(x_dir)
        axis, name = max(cls.DEVICE_AXES, key=lambda item: np.dot(item[0], x_dir))
        error_deg = float(np.degrees(np.arccos(np.clip(np.dot(axis, x_dir), -1.0, 1.0))))

        if error_deg > cls.MAX_AXIS_ERROR_DEG:
            raise ValueError(f"The push is {error_deg:.1f}° off the mouse {name} axis, so the axis is ambiguous.")

        base_x = np.array([axis[0], axis[1], 0.0])
        base_z = np.array([0.0, 0.0, 1.0])
        # Rows are base axes in device coordinates. +Z is always lifting the mouse, so +Y follows.
        return np.array([base_x, np.cross(base_z, base_x), base_z]), name, error_deg

    def read(self):
        """Return per-arm base-frame input (x, y, z, rx, ry, rz) after locks and shaping, and handle buttons."""
        twists = {}

        for side in SIDES:
            state = self.read_latest(self._devices[self._paths[side]])
            now = time.perf_counter()
            fresh = now - state["t"] <= INPUT_TIMEOUT_S
            self.raw_axes[side] = np.array([state[axis] for axis in self.AXES])
            self.raw_fresh[side] = fresh
            axes = self.raw_axes[side] if fresh else np.zeros(6)
            twists[side] = self.to_base(self.apply_lock(axes, self.locks[side]), self._device_to_base[side])

            for event in self._buttons[side].update(state["buttons"], now):
                self._handle_button(side, event)

        return twists

    def _handle_button(self, side, event):
        if event == ButtonTracker.COMBO:
            self.gripper_closed[side] = not self.gripper_closed[side]
            self.say(f"{SIDE_NAMES[side]} gripper {'close' if self.gripper_closed[side] else 'open'}")
        elif event == ButtonTracker.LEFT:
            self.locks[side] = self.LOCKS[(self.LOCKS.index(self.locks[side]) + 1) % len(self.LOCKS)]
            self.say(f"{SIDE_NAMES[side]} lock: {self.LOCK_NAMES[self.locks[side]]}")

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
        """Apply the deadzone and sensitivity curve to the 6 mouse axes and convert to base-frame input."""
        axes = np.clip(np.asarray(axes, dtype=float), -1.0, 1.0)
        # Stretch the range outside the deadzone back to 0..1.
        axes = np.sign(axes) * np.maximum(np.abs(axes) - DEADZONE, 0.0) / (1.0 - DEADZONE)
        parts = []

        for vector, temperature in ((axes[:3], TRANSLATION_CURVE_TEMPERATURE), (axes[3:], ROTATION_CURVE_TEMPERATURE)):
            vector = vector / max(1.0, np.linalg.norm(vector))  # keep diagonal input at magnitude <= 1
            parts.append(device_to_base @ cls.curve(vector, temperature))

        return np.concatenate(parts)

    @staticmethod
    def curve(vector, temperature):
        """Exponential curve on the vector length (0..1) only; per-axis curves bend diagonals toward the larger axis. 0 is linear."""
        length = np.linalg.norm(vector)

        if length == 0.0 or temperature <= 0.0:
            return vector

        return vector * (np.expm1(np.log1p(temperature) * length) / temperature / length)


class ButtonTracker:
    """Both buttons pressed within window_s is COMBO; otherwise a single press.

    A single press is confirmed on release, or after being held for window_s (so it arrives that much later).
    After an event, no new input is accepted until all buttons are released.
    """

    LEFT, RIGHT, COMBO = "left", "right", "combo"

    def __init__(self, window_s):
        self.window_s = window_s
        self._previous = (False, False)
        self._pending = None  # (index of the button pressed first, press time)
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
    """Solves one arm's hand target into a joint command, one cycle at a time.

    The problem is weighted least squares with per-joint bounds (same as rby1-sdk rb::OptimalControl), solved with scipy lsq_linear (BVLS).
    It continues from the last sent joint command, not the measured angles. Filters are switched with FILTERS.
    """

    # Same weights as the rby1 ROS2 driver: position [1/m], rotation [1/rad]
    POSITION_WEIGHT = 1000.0
    ROTATION_WEIGHT = 100.0
    MIN_STEP_WIDTH = 1e-9  # lsq_linear requires lower < upper
    # Singularities: (axis a, trigger joint, axis b). The trigger joint angle aligns axes a and b (shoulder arm_1, elbow arm_3, wrist arm_5).
    SINGULAR_PAIRS = ((0, 1, 2), (2, 3, 4), (4, 5, 6))
    CAUSES = tuple(f"arm_{joint} limit" for joint in range(7))

    # joint_limit_slowdown: approach speed <= this × remaining angle [1/s] (100°/s at 20°, 50°/s at 10°)
    GOVERNOR_RATE = 5.0
    # Singular stop: weight of the singular-value rows (far above the hand rows so they win) and max re-solves with those rows.
    # The old singular damping only applied to solutions heading into the singularity; the decision flipped each cycle and jumped ±120°/s (11/19 log).
    STOP_WEIGHT = 1e5
    STOP_ITERATIONS = 3
    # Singular stop: weight of the boundary rows when choosing axis scales, far above the keep-scale-at-1 terms (weight 1).
    STOP_AXIS_WEIGHT = 1e6
    STOP_GRADIENT_TOLERANCE = 1e-7  # a predicted singular-value change counts as a violation only when below the allowance by more than this
    # Singular stop: if the solved pose's actual ratio exceeds the boundary by this fraction, try these motion scales in turn (stop if all fail).
    STOP_CHECK_TOLERANCE = 0.01
    STOP_SHRINK_STEPS = (1.0, 0.5, 0.25)
    # Singular stop: announce the next stop again once the ratio falls below this × the boundary
    STOP_RELEASE_SCALE = 0.9
    # ELBOW_SIDE: weight of the swivel row, and how much (vs. max hand step per cycle) the swivel term may change hand motion before it is cut.
    SWIVEL_WEIGHT = 30.0
    PRIORITY_TOLERANCE = 0.05
    # ELBOW_SIDE: return at this speed [rad/s] if already on the wrong side. Skip when the elbow is this close to the axis (arm nearly straight).
    ELBOW_RETURN_SPEED = 0.3
    ELBOW_AXIS_MIN_M = 0.03
    # Announce the cause when less than this fraction of the input direction is reached; announce again after recovering above RELEASE
    SLOWDOWN_LOG_SCALE = 0.3
    SLOWDOWN_RELEASE_SCALE = 0.9
    # Velocity compensation: filter commanded hand velocity with this time constant. Leading by joint velocity bent the hand path by up to 75 mm on reversal (12/16).
    LEAD_FILTER_S = 0.05

    def __init__(self, side, kinematics, limits, velocity_limit, impedance, say=print):
        self.side = side
        self.name = SIDE_NAMES[side]
        self.kinematics = kinematics
        self.lower, self.upper = limits
        self.velocity_limit = velocity_limit
        self.impedance = impedance
        self.say = say
        self.target = None  # hand target (base-frame TCP pose 4x4)
        self.command = None  # joint angles to send [rad]
        self.command_pose = None  # commanded TCP pose at the start of this cycle's IK (the last sent command)
        self.trace = None  # IK internals for the monitor and the run log

    def start(self, q, target):
        """Reset the joint command and target at the ready pose."""
        self.command = np.array(q, dtype=float)
        self.target = target.copy()
        self.command_pose = target.copy()
        self._slowed = False
        self._stopped = False
        self._hand_rate = np.zeros(6)
        self.lead = np.zeros(6)  # hand motion sent ahead by velocity compensation [position m; rotation vector rad]
        self.sent = self.command  # joint angles sent to the robot; equals command when velocity compensation is off

    def step(self, dt):
        """Solve one IK cycle covering dt [s] and update command. kinematics must hold both arms' current joint commands."""
        # Use the time that actually passed. A fixed 10 ms on a 22 ms loop (NVIDIA PC, 12/18) made velocity compensation 2.1× too large.
        dt = dt if dt > 0.0 else CONTROL_PERIOD_S
        q, lower, upper = self.command, self.lower, self.upper
        scale = np.array([LINEAR_VELOCITY] * 3 + [ANGULAR_VELOCITY] * 3) * dt
        current = self.kinematics.tcp(self.side)
        self.command_pose = current
        jacobian = self.kinematics.jacobian(self.side)
        angles = self.axis_pair_angles(jacobian[3:])
        error = self.pose_error(self.target, current, scale[0], scale[3])

        # Approach speed toward joint limits enters the IK as per-joint bounds, so the other joints keep following the input.
        step_lower, step_upper, lower_cause, upper_cause = self.approach_bounds(q, lower, upper, dt)
        sigma_min = np.linalg.svd(jacobian, compute_uv=False)[-1]
        started = time.perf_counter()
        box = self.step_box(q, lower, upper, self.velocity_limit * dt, (step_lower, step_upper))
        solved = self.solve(jacobian, error, box, None)
        solved, elbow_angle, elbow_state = self._keep_elbow_side(jacobian, error, box, scale, solved, dt)
        solved, singular_ratio, singular_stop, singular_shrink = self._stop_at_singularity(jacobian, error, box, solved)
        solve_ms = 1000.0 * (time.perf_counter() - started)

        soft_max_step = IMPEDANCE_MAX_JOINT_SPEED_RATIO * self.velocity_limit * dt
        speed_ratio = float(np.max(np.abs(solved) / soft_max_step))
        # Scale the whole solution; clipping one joint twists the hand direction. Position mode tracks well, so it is not capped (12/17).
        capped = FILTERS["impedance_joint_speed_cap"] and self.impedance and speed_ratio > 1.0
        step = solved / speed_ratio if capped else solved
        # Never leave the joint limits (if already outside, only don't go further).
        command = np.clip(q + step, np.minimum(lower, q), np.maximum(upper, q))
        self.command = command
        self._update_lead(jacobian, command - q, dt)

        at_upper = np.isclose(solved, step_upper, atol=1e-9)
        at_lower = np.isclose(solved, step_lower, atol=1e-9) & ~at_upper
        self.trace = {
            "solved": solved / dt,
            "sigma_min": sigma_min,
            "pair_angles": angles,
            "singular_ratio": singular_ratio,
            "singular_stop": singular_stop,
            "singular_shrink": singular_shrink,
            "speed_ratio": speed_ratio,
            "solve_ms": solve_ms,
            "elbow_swivel": elbow_angle,
            "elbow_side": elbow_state,
            "bounds": [(j, "+", upper_cause[j]) for j in np.flatnonzero(at_upper)]
            + [(j, "-", lower_cause[j]) for j in np.flatnonzero(at_lower)],
        }
        self._report_slowdown(jacobian @ step / scale, error / scale, step, step_lower, step_upper, lower_cause, upper_cause)

    def _keep_elbow_side(self, jacobian, error, box, scale, solved, dt):
        """If the elbow would leave the ELBOW_SIDE half, re-solve with a swivel term that holds it at the boundary (horizontal).

        Returns (joint step, current swivel rad or None, state). State 0 unchanged, 1 held, 2 not held because it changed hand motion.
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
            limit = self.ELBOW_RETURN_SPEED * dt
            change = float(np.clip(change, -limit, limit))

        held, dropped = self.solve_prioritized(jacobian, error, box, scale, (row, change))
        return (solved, angle, 2) if dropped else (held, angle, 1)

    def _stop_at_singularity(self, jacobian, error, box, solved):
        """If the solution drops a singular value below the boundary (1 / SINGULAR_STOP_SPEED_RATIO), re-solve without that input (_hold_singular).

        Returns (joint step, current joint speed ratio, active conditions, shrink). The re-solve omits the ELBOW_SIDE term.
        """
        self._singular = self.singular_values(jacobian)
        self._start_q = self.command.copy()
        ratio = 1.0 / self._singular[0][-1]
        solved, active, shrink = self._hold_singular(jacobian, error, box, np.zeros(7), solved)

        if active and not self._stopped:
            self._stopped = True
            self.say(f"{self.name}: stopping in that direction at a singularity. Other directions still move.")
        elif ratio < self.STOP_RELEASE_SCALE * SINGULAR_STOP_SPEED_RATIO:
            self._stopped = False

        return solved, ratio, active, shrink

    def _hold_singular(self, jacobian, target, box, offset, solved):
        """Keep singular values above the boundary after moving offset + solved from the cycle start. Returns (step, active conditions, shrink).

        1. Find singular values the gradient says will cross, scale each input axis (x, y, z, rx, ry, rz) of target by 0..1 to just reach it, re-solve.
           Joint conditions alone made the IK sacrifice rotation to keep position: an x-only push turned the hand 9.5° (12/17 log).
           Removing the blocked input component slid along the boundary: 18 mm in unpushed y, and z moved 10 mm against the input (12/17 log).
        2. If still crossing, put joint conditions ahead of the hand. 3. Compute the solved pose's actual singular values; shrink motion if crossing.
           Trusting the gradient alone crept inward due to curvature, up to 2.2× the boundary (12/17 log).
        """
        values, gradients = self._singular
        allowed = np.minimum(1.0 / SINGULAR_STOP_SPEED_RATIO - values, 0.0) - gradients @ offset
        active = []
        # Least-squares conditions leave ~1e-9 residual; a 1e-12 tolerance flagged every cycle and fell through to joint conditions.
        violated = lambda x: [i for i in range(len(values)) if gradients[i] @ x < allowed[i] - self.STOP_GRADIENT_TOLERANCE]

        if violated(solved):
            # Without bounds the IK solution is a linear map (hand error -> joint step), so each axis's effect on singular values is known upfront.
            weights = np.array([self.POSITION_WEIGHT] * 3 + [self.ROTATION_WEIGHT] * 3) ** 2
            posture = np.diag(np.asarray(IK_POSTURE_WEIGHT, dtype=float) ** 2)
            mapping = np.linalg.solve(jacobian.T @ (weights[:, None] * jacobian) + posture, jacobian.T * weights)

            for _ in range(self.STOP_ITERATIONS):
                active = sorted(set(active) | set(violated(solved)))
                effect = (gradients[active] @ mapping) * target  # singular value change per axis at scale 1
                matrix = np.vstack([self.STOP_AXIS_WEIGHT * effect, np.eye(6)])
                vector = np.concatenate([self.STOP_AXIS_WEIGHT * allowed[active], np.ones(6)])
                scales = lsq_linear(matrix, vector, bounds=(0.0, 1.0), method="bvls").x
                solved = self.solve(jacobian, scales * target, box, None)

                if not violated(solved):
                    break
            else:
                solved = self.solve(jacobian, target, box, None, [(gradients[i], allowed[i]) for i in active])

        start = self._start_q + offset
        # Already inside the boundary: only don't get worse. Multiplying a margin every cycle compounded 1% per cycle to 2.6× (offline 12/17).
        limit = max(SINGULAR_STOP_SPEED_RATIO * (1.0 + self.STOP_CHECK_TOLERANCE), 1.0 / values[-1])

        for shrink in self.STOP_SHRINK_STEPS:
            moved = start + shrink * solved
            if 1.0 / self.singular_values(self.kinematics.jacobian_at(self.side, moved), gradients=False)[0][-1] <= limit:
                return shrink * solved, len(active), shrink

        return np.zeros_like(solved), len(active), 0.0

    def singular_values(self, jacobian, gradients=True):
        """Singular values (descending) of N = diag(1 / max hand speed) · J · diag(URDF joint speed) and their joint gradients, (6,), (6, 7).

        1 / smallest value = joint speed needed in the worst direction at full mouse input ÷ URDF limit; position and rotation units don't mix.
        With gradients False, None takes the gradients' place.
        """
        task = np.array([1.0 / LINEAR_VELOCITY] * 3 + [1.0 / ANGULAR_VELOCITY] * 3)[:, None]
        joint = self.velocity_limit[None, :]
        left, values, right = np.linalg.svd(task * jacobian * joint, full_matrices=False)

        if not gradients:
            return values, None

        derivatives = task[None] * self.jacobian_derivatives(jacobian) * joint[None]
        # derivative of singular value i = u_i · (dN/dq_j) · v_i
        return values, np.einsum("ai,jab,ib->ij", left, derivatives, right)

    @staticmethod
    def jacobian_derivatives(jacobian):
        """Per-joint derivatives dJ/dq_j (7, 6, 7) of a serial revolute TCP Jacobian [linear; angular].

        Column k's angular rows are axis z_k, linear rows z_k × (TCP - axis point). For j <= k, z_j rotates all of column k; for j > k it only moves the TCP.
        """
        linear, angular = jacobian[:3], jacobian[3:]
        count = jacobian.shape[1]
        result = np.zeros((count, 6, count))

        for j in range(count):
            for k in range(count):
                if j <= k:
                    result[j, :3, k] = np.cross(angular[:, j], linear[:, k])
                    result[j, 3:, k] = np.cross(angular[:, j], angular[:, k])
                else:
                    result[j, :3, k] = np.cross(angular[:, k], linear[:, j])

        return result

    def _update_lead(self, jacobian, step, dt):
        """Impedance velocity compensation: solve the pose ahead by commanded hand velocity × lead time into sent.

        Each joint's lead stays within joint limits, URDF max speed × lead time, and torque limit ÷ stiffness. The next IK continues from command.
        """
        alpha = dt / (self.LEAD_FILTER_S + dt)
        self._hand_rate += alpha * (jacobian @ step / dt - self._hand_rate)
        lead_time = np.array([IMPEDANCE_LINEAR_LEAD_S] * 3 + [IMPEDANCE_ANGULAR_LEAD_S] * 3)

        if not self.impedance or not np.any(lead_time > 0.0):
            self.lead, self.sent = np.zeros(6), self.command
            return

        self.lead = lead_time * self._hand_rate
        unbounded = (np.full(7, -np.inf), np.full(7, np.inf))
        # Leading past torque limit ÷ stiffness only saturates torque. Bounding by URDF speed alone led 54° in limit_x and 36° in limit_z (12/16).
        max_lead = np.minimum(self.velocity_limit * lead_time.max(), np.asarray(ARM_TORQUE_LIMIT) / np.asarray(ARM_STIFFNESS))
        box = self.step_box(self.command, self.lower, self.upper, max_lead, unbounded)
        ahead = self.solve(jacobian, self.lead, box, None)
        # The lead pose must respect the singular boundary too; otherwise the arm overshot ~20 mm while the command stopped (12/17).
        ahead = self._hold_singular(jacobian, self.lead, box, step, ahead)[0]
        self.sent = self.command + ahead

    def engaged_filters(self):
        """Names of filters that changed the command this cycle (for the monitor)."""
        trace = self.trace
        checks = {
            "impedance_joint_speed_cap": FILTERS["impedance_joint_speed_cap"] and self.impedance and trace["speed_ratio"] > 1.0,
            "joint_limit_slowdown": len(trace["bounds"]) > 0,
        }
        return {name for name, engaged in checks.items() if engaged}

    def _report_slowdown(self, reached, wanted, step, step_lower, step_upper, lower_cause, upper_cause):
        """When hardly any progress is made along the input, announce once which joint limit is the cause."""
        if wanted @ wanted < 0.01:  # skip when the target distance is under 10% of one cycle's max step
            return

        progress = reached @ wanted / (wanted @ wanted)

        if progress < self.SLOWDOWN_LOG_SCALE and not self._slowed:
            at_lower = np.flatnonzero(np.isclose(step, step_lower, atol=1e-9))
            at_upper = np.flatnonzero(np.isclose(step, step_upper, atol=1e-9))
            causes = sorted({self.CAUSES[i] for i in [*lower_cause[at_lower], *upper_cause[at_upper]]})

            if causes:
                self._slowed = True
                self.say(f"{self.name}: slowing in that direction near {', '.join(causes)}. The opposite direction still moves.")
        elif progress > self.SLOWDOWN_RELEASE_SCALE:
            self._slowed = False

    @classmethod
    def approach_bounds(cls, q, lower, upper, dt):
        """Per-cycle joint step bounds keeping approach speed <= GOVERNOR_RATE × remaining distance (lower, upper, lower cause, upper cause).

        Causes are joint indices. Motion away from a limit is not restricted.
        Slowing the whole solution trapped the arm in front of a limit (11/19 log, 1 mm/s backward), hence per joint.
        """
        rate = cls.GOVERNOR_RATE * dt
        step_lower, step_upper = np.full(len(q), -np.inf), np.full(len(q), np.inf)
        lower_cause, upper_cause = np.arange(len(q)), np.arange(len(q))

        if FILTERS["joint_limit_slowdown"]:
            step_lower = -rate * np.maximum(q - lower, 0.0)
            step_upper = rate * np.maximum(upper - q, 0.0)

        return step_lower, step_upper, lower_cause, upper_cause

    @classmethod
    def step_box(cls, q, lower, upper, max_step, step_bounds):
        """(lower, upper) per-cycle joint step combining joint limits, max step and step_bounds. Outside a limit, only inward."""
        step_lower = np.maximum(np.minimum(lower - q, 0.0), -max_step)
        step_upper = np.minimum(np.maximum(upper - q, 0.0), max_step)
        step_lower = np.maximum(step_lower, step_bounds[0])
        step_upper = np.maximum(np.minimum(step_upper, step_bounds[1]), step_lower + cls.MIN_STEP_WIDTH)
        return step_lower, step_upper

    @classmethod
    def solve(cls, jacobian, error, box, swivel, stops=()):
        """Joint step [rad] that moves the TCP by error. jacobian is 6×7 ([linear; angular], base orientation).

        Each (row, value) in stops enforces row · step = value ahead of the hand (singular stop).
        """
        weights = np.array([cls.POSITION_WEIGHT] * 3 + [cls.ROTATION_WEIGHT] * 3)
        matrix = np.vstack([weights[:, None] * jacobian, np.diag(np.asarray(IK_POSTURE_WEIGHT, dtype=float))])
        vector = np.concatenate([weights * error, np.zeros(jacobian.shape[1])])

        if swivel is not None:
            row, change = swivel
            matrix = np.vstack([matrix, cls.SWIVEL_WEIGHT * row[None, :]])
            vector = np.append(vector, cls.SWIVEL_WEIGHT * change)

        for row, value in stops:
            matrix = np.vstack([matrix, cls.STOP_WEIGHT * row[None, :]])
            vector = np.append(vector, cls.STOP_WEIGHT * value)

        return lsq_linear(matrix, vector, bounds=box, method="bvls").x

    @classmethod
    def solve_prioritized(cls, jacobian, error, box, scale, swivel):
        """IK where the hand target comes first. Returns (joint step, whether the swivel term was dropped).

        If the swivel term changes hand motion by more than PRIORITY_TOLERANCE, cut it to what is reachable and re-solve; drop it if still over.
        """
        task = cls.solve(jacobian, error, box, None)

        if swivel is None:
            return task, False

        row, change = swivel

        for limited in (False, True):
            # Cutting from the start collapsed the reachable range to a point and arm_6 swung back 40°/s in free_z (12/07).
            request = cls.reachable_swivel(jacobian, task, row, change, box) if limited else change
            full = cls.solve(jacobian, error, box, (row, request))

            if np.linalg.norm(jacobian @ (full - task) / scale) <= cls.PRIORITY_TOLERANCE:
                return full, False

        return task, True

    @staticmethod
    def reachable_swivel(jacobian, task, row, change, box):
        """Clip the swivel change to what moving along the hand-preserving direction from task can reach within the bounds."""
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
        """[position m, rotation vector rad] from current to target (base frame), shortened to one cycle's reach (max_*) if longer."""
        position = target[:3, 3] - current[:3, 3]
        rotation = Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()

        for part, limit in ((position, max_position), (rotation, max_rotation)):
            norm = np.linalg.norm(part)

            if norm > limit:
                part *= limit / norm

        return np.concatenate([position, rotation])

    @classmethod
    def axis_pair_angles(cls, axes):
        """Angle [rad] (0..π/2) between rotation axes a and b for each SINGULAR_PAIRS entry. axes: 3×7 rotation axes."""
        axes = np.asarray(axes, dtype=float) / np.linalg.norm(axes, axis=0)
        return np.array([np.arccos(min(abs(float(axes[:, a] @ axes[:, b])), 1.0)) for a, _, b in cls.SINGULAR_PAIRS])

    @staticmethod
    def wrap_angle(angle):
        return float((angle + np.pi) % (2.0 * np.pi) - np.pi)

    @staticmethod
    def swivel_angle(shoulder, elbow, wrist):
        """Angle [rad] of the elbow around the shoulder→wrist axis; 0 is up (base +z). None if the axis is nearly vertical."""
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
        """Joint derivative of the swivel angle (7,). points: (shoulder, elbow, wrist); point_jacobians: 3×7 position Jacobian of each."""
        base = cls.swivel_angle(*points)
        columns = []

        for joint in range(point_jacobians[0].shape[1]):
            moved = [p + step * jacobian[:, joint] for p, jacobian in zip(points, point_jacobians)]
            columns.append(cls.wrap_angle(cls.swivel_angle(*moved) - base) / step)

        return np.array(columns)


class Kinematics:
    """TCP poses and Jacobians of both arms for one joint configuration. Call set_q() first."""

    def __init__(self, dynamics, model):
        self._dynamics = dynamics
        self.arm_idx = {"right": model.right_arm_idx, "left": model.left_arm_idx}
        # Link indices: 0 base, 1/2 ee (right, left), then 3 SWIVEL_LINKS per arm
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
        """Base-frame TCP pose 4x4."""
        return self._pose(SIDES.index(side) + 1) @ self._tcp

    def jacobian(self, side):
        """TCP Jacobian 6×7 ([linear; angular], base orientation), converted from the SDK body Jacobian ([ee angular; ee origin linear])."""
        index = SIDES.index(side) + 1
        rotation = self._pose(index)[:3, :3]
        body = self._body_jacobian(side, index)
        angular = rotation @ body[:3]
        # TCP velocity = ee origin velocity + angular velocity × (ee origin -> TCP)
        linear = rotation @ body[3:] + np.cross(angular.T, rotation @ np.asarray(TCP_OFFSET_M, dtype=float)).T
        return np.vstack([linear, angular])

    def jacobian_at(self, side, arm_q):
        """TCP Jacobian with only that arm's joints set to arm_q; the original configuration is restored afterwards."""
        original = np.array(self.state.get_q(), dtype=float)
        q = original.copy()
        q[self.arm_idx[side]] = arm_q
        self.set_q(q)

        try:
            return self.jacobian(side)
        finally:
            self.set_q(original)

    def arm_points(self, side):
        """Shoulder, elbow and wrist positions (base frame) and each point's 3×7 position Jacobian."""
        first = 1 + len(SIDES) + SIDES.index(side) * len(SWIVEL_LINKS)
        points, jacobians = [], []

        for index in range(first, first + len(SWIVEL_LINKS)):
            pose = self._pose(index)
            points.append(pose[:3, 3])
            jacobians.append(pose[:3, :3] @ self._body_jacobian(side, index)[3:])

        return points, jacobians


class Gripper:
    """Drives /dev/rby1_gripper directly, like SDK example 35. Opens only on the robot UPC; homing in connect() moves the fingers end to end."""

    IDS = {"right": 0, "left": 1}
    BAUD_RATE = 2_000_000
    HOMING_TORQUE = 0.3
    HOLD_TORQUE = 5.0
    LOOP_PERIOD_S = 0.1
    HOMING_STILL_COUNT = 30  # an end is reached after this many cycles without encoder change (value from example 35)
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
                f"Could not open the gripper port: {upc.GripperDeviceName}. Without a gripper or off the robot UPC, run with --no_gripper."
            )

        if not self._bus.set_baud_rate(self.BAUD_RATE):
            raise RuntimeError("Could not set the gripper baud rate.")

        self._bus.set_torque_constant([1.0] * len(self._ids))

        for side, dev_id in self.IDS.items():
            if not self._bus.ping(dev_id):
                raise RuntimeError(f"The {SIDE_NAMES[side]} gripper (Dynamixel ID {dev_id}) does not respond.")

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
        """Push both ways and use where the encoders stop as the range. Still cycles are cumulative (consecutive never ends if it jitters at the end)."""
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
                        f"Gripper homing did not finish within {self.HOMING_TIMEOUT_S:.0f} s "
                        f"(direction {direction:+.0f}, encoders {q.round(3).tolist()})."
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
            raise RuntimeError("Gripper homing did not find a travel range.")

    def set_closed(self, closed):
        """closed: arm -> bool. On the real gripper closed is the max encoder and open the min. Opens only MAX_GRIPPER_OPEN."""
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
            # DynamixelBus (SDK 0.10) has no close_port; turn torque off and drop the object.
            try:
                self._bus.group_sync_write_torque_enable([(i, 0) for i in self._ids])
            finally:
                self._bus = None


class RobotStopped(RuntimeError):
    """The robot ended control by itself (e.g. joint state fault). reinitialize() can restart it."""


class Robot:
    """RB-Y1 connection, ready pose and teleop commands. Each step() accumulates input into the hand target, solves IK and streams joint commands."""

    COLLISION_QUERY_COUNT = 5
    READY_NEAR_LINK_M = 0.01  # ready pose check: warn if links are closer than this
    READY_NEAR_LIMIT_RAD = np.radians(5.0)  # ready pose check: warn if closer than this to a limit
    # Ready pose check: near a singularity if the smallest Jacobian singular value is below this (0.027 at elbow -29°, 0.172 at the default ready pose)
    READY_MIN_SIGMA = 0.05

    def __init__(self, address, model, impedance, use_gripper, say=print):
        self.address = address
        self.model = model
        self.impedance = impedance
        self.use_gripper = use_gripper
        self.say = say
        self._robot = None
        self._model = None
        self._stream = None
        self._gripper = None
        self._gripper_closed = None
        self._actual = None  # Kinematics of the measured joint configuration
        self._command = None  # Kinematics of the commanded joint configuration
        self.arms = None  # arm -> ArmIk
        self.q = None
        self.last_cycle = None  # for the monitor and run log: values sent and read this cycle

    def connect(self):
        # The model comes from --model as given. 2026-12-17 user: "no auto detection".
        self._robot = rby.create_robot(self.address, self.model)

        if not self._robot.connect():
            raise ConnectionError(f"Could not connect to the robot: {self.address}")

        self._setup_model()
        self._check_ready_pose()
        self.say("No collision checking: arms may hit each other or the torso.")
        self._power_on(UNLIMITED_MODE)

        if self.use_gripper:
            self.say("Gripper homing (the fingers move end to end)")
            self._ensure_tool_flange_12v()
            self._gripper = Gripper()
            self._gripper.connect()

        self.return_to_ready()

    def _setup_model(self):
        """Build the model used for computation from a URDF with narrowed joint limits. The robot's own model and limits are unchanged."""
        self._model = self._robot.model()
        urdf = self.narrow_joint_limits(
            self._robot.get_robot_model(),
            # The elbow (arm_3) keeps its URDF limits: the singular stop halts at -25..-29° before the old -10° upper limit (simulator 12/17).
            # 2026-12-17 user: "remove the elbow limit". It was narrowed to -10° because at -1° the straight arm got stuck and couldn't back out.
            {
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
        self.arms = {
            side: ArmIk(side, self._command, (self._lower[idx], self._upper[idx]), velocity[idx], self.impedance, self.say)
            for side, idx in self._actual.arm_idx.items()
        }

    @staticmethod
    def narrow_joint_limits(urdf, limits):
        """Narrow joint limits in a URDF string by limits ({joint: (lower, upper) [rad], None keeps it}). Widening is rejected."""
        root = ElementTree.fromstring(urdf)

        for name, (lower, upper) in limits.items():
            limit = root.find(f"joint[@name='{name}']/limit")

            if limit is None:
                raise ValueError(f"The URDF has no joint limit for {name}")

            original = float(limit.get("lower")), float(limit.get("upper"))
            lower = original[0] if lower is None else lower
            upper = original[1] if upper is None else upper

            if not original[0] <= lower < upper <= original[1]:
                raise ValueError(f"{name} limits [{lower}, {upper}] are not a narrowed range inside the URDF limits {list(original)}.")

            limit.set("lower", repr(float(lower)))
            limit.set("upper", repr(float(upper)))

        return ElementTree.tostring(root, encoding="unicode")

    def _check_ready_pose(self):
        """Check READY_POSE_DEG before moving. Stop if out of limits or links overlap; only warn if risky."""
        q = np.asarray(self._robot.get_state().position, dtype=float).copy()
        q[self._model.torso_idx] = np.deg2rad(READY_POSE_DEG["torso"])

        for side in SIDES:
            q[self._actual.arm_idx[side]] = np.deg2rad(READY_POSE_DEG[f"{side}_arm"])

        self._actual.set_q(q)
        joints = [(f"torso_{n}", j) for n, j in enumerate(self._model.torso_idx)]
        joints += [(f"{SIDE_NAMES[side]} arm_{n}", j) for side in SIDES for n, j in enumerate(self._actual.arm_idx[side])]
        invalid, risky = [], []

        for name, j in joints:
            margin = min(self._upper[j] - q[j], q[j] - self._lower[j])

            if margin < 0.0:
                limits = f"[{np.degrees(self._lower[j]):.0f}°, {np.degrees(self._upper[j]):.0f}°]"
                invalid.append(f"{name} {np.degrees(q[j]):.0f}° is outside the limits {limits}")
            elif margin < self.READY_NEAR_LIMIT_RAD and not name.startswith("torso"):
                risky.append(f"{name} {np.degrees(q[j]):.0f}° is {np.degrees(margin):.0f}° from its limit")

        for side in SIDES:
            jacobian = self._actual.jacobian(side)
            sigma_min = np.linalg.svd(jacobian, compute_uv=False)[-1]

            for (a, _, b), angle in zip(ArmIk.SINGULAR_PAIRS, ArmIk.axis_pair_angles(jacobian[3:])):
                if angle < IK_SINGULAR_MARGIN_RAD:
                    risky.append(f"{SIDE_NAMES[side]} axes {a}-{b} are {np.degrees(angle):.0f}° apart, near a singularity")

            if sigma_min < self.READY_MIN_SIGMA:
                risky.append(f"{SIDE_NAMES[side]} smallest Jacobian singular value {sigma_min:.3f}, near a singularity")

        for pair in self._dynamics.detect_collisions_or_nearest_links(self._actual.state, self.COLLISION_QUERY_COUNT):
            if pair.distance <= 0.0:
                invalid.append(f"{pair.link1} and {pair.link2} overlap")
            elif pair.distance < self.READY_NEAR_LINK_M:
                risky.append(f"{pair.link1} and {pair.link2} are {pair.distance * 1000:.0f} mm apart")

        if invalid:
            raise ValueError("The ready pose (READY_POSE_DEG) is invalid; the robot will not move: " + "; ".join(invalid))

        if risky:
            self.say("Warning: the ready pose (READY_POSE_DEG) may be risky: " + "; ".join(risky))

    def _power_on(self, unlimited):
        robot = self._robot
        robot.reset_fault_control_manager()

        if not robot.is_power_on(".*") and not robot.power_on(".*"):
            raise RuntimeError("Could not power on.")

        if not robot.is_servo_on(".*") and not robot.servo_on(".*"):
            raise RuntimeError("Could not turn the servos on.")

        robot.reset_fault_control_manager()

        if not robot.enable_control_manager(unlimited_mode_enabled=unlimited):
            raise RuntimeError("Could not enable the control manager.")

    def _tool_flange_voltage(self, side):
        return int(getattr(self._robot.get_state(), f"tool_flange_{side}").output_voltage)

    def _ensure_tool_flange_12v(self):
        """Set gripper power (tool flange) to 12 V. If it was on at another voltage homing failed, so switch it off first."""
        changed = False

        for side in SIDES:
            name = SIDE_NAMES[side]
            voltage = self._tool_flange_voltage(side)

            if voltage == 12:
                continue

            self.say(f"{name} tool flange: {voltage} V now, switching to 12 V.")

            if voltage != 0:
                if not self._robot.set_tool_flange_output_voltage(side, 0):
                    raise RuntimeError(f"Could not switch off the {name} tool flange.")

                time.sleep(0.5)

            if not self._robot.set_tool_flange_output_voltage(side, 12):
                raise RuntimeError(f"Could not set the {name} tool flange to 12 V.")

            deadline = time.monotonic() + 2.0

            while self._tool_flange_voltage(side) != 12:
                if time.monotonic() > deadline:
                    raise RuntimeError(
                        f"The {name} tool flange did not reach 12 V within 2 s (now {self._tool_flange_voltage(side)} V)."
                    )

                time.sleep(0.1)

            changed = True

        # After a power change, wait for the gripper motors to start (0.5 s, same as the official lerobot-robot-rby1).
        if changed:
            time.sleep(0.5)

    def return_to_ready(self):
        """Stop the stream, move to the ready pose, then reopen the stream with that pose as the target."""
        if self._stream is not None and not self._stream.is_done():
            self._stream.cancel()

        # A cancelled control lingers ~0.1 s on the robot and rejects commands meanwhile; wait until it is gone.
        if not self._robot.wait_for_control_ready(2000):
            raise RuntimeError("Robot control did not clear within 2 s; cannot move to the ready pose.")

        self._stream = None
        self._move_to_ready()
        self.start_arms()
        self._stream = self._robot.create_command_stream(priority=1)

    def start_arms(self):
        """Restart the hand targets and joint commands at the measured pose."""
        self._read_state()

        for side, arm in self.arms.items():
            arm.start(self.q[self._actual.arm_idx[side]], self._actual.tcp(side))

        self._pushing = {side: False for side in SIDES}
        self._last_twist = {side: np.zeros(6) for side in SIDES}
        self._set_command_state()

    def _move_to_ready(self):
        """Joint-position move to the ready pose, waiting until done. Ctrl+C cancels the move."""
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
            raise RuntimeError(f"The ready pose move did not finish: {feedback.finish_code}")

    def reinitialize(self):
        """After control stopped, clear faults, enable the control manager in unlimited mode and return to the ready pose.
        If a joint stopped outside its limits, normal mode won't enable. Unlimited stays on until the program exits."""
        if self._stream is not None and not self._stream.is_done():
            self._stream.cancel()

        self._stream = None
        self._power_on(unlimited=True)
        self.return_to_ready()

    def _read_state(self):
        self.q = np.asarray(self._robot.get_state().position, dtype=float)
        self._actual.set_q(self.q)

    def _set_command_state(self):
        """Set the command-side Kinematics to the current joint commands (torso etc. at measured angles)."""
        q = self.q.copy()

        for side, arm in self.arms.items():
            q[self._actual.arm_idx[side]] = arm.command

        self._command.set_q(q)

    def step(self, twists, gripper_closed, dt):
        """Move the hand targets by twists (arm -> base-frame input -1..1) over dt [s] and send one joint command."""
        actuals = self.update_targets(twists, dt)

        if self._stream.is_done():
            raise RobotStopped(self._stop_reason())

        self.solve(dt)

        try:
            self._stream.send_command(self._build_command())
        except RuntimeError as exc:
            raise RobotStopped(self._stop_reason()) from exc

        if self._gripper is not None and gripper_closed != self._gripper_closed:
            self._gripper.set_closed(gripper_closed)

        self._gripper_closed = dict(gripper_closed)
        self.record_cycle(twists, actuals)

    def update_targets(self, twists, dt):
        """Read the robot state and move the hand targets by input. Returns the measured TCP poses (arm -> 4x4)."""
        self._read_state()
        actuals = {side: self._actual.tcp(side) for side in SIDES}
        limit = (TARGET_STEP_LIMIT_M, TARGET_STEP_LIMIT_RAD)

        # The target moves by input only. Pulling it toward the actual hand accumulated sideways drift during impedance rotation (up to 9 cm, 12/17).
        for side, arm in self.arms.items():
            twist = twists[side]
            pushing = bool(np.any(twist != 0.0))

            if pushing:
                # On reversal, drop input accumulated in the old direction; otherwise the hand keeps going until it is paid back.
                # Checking every cycle dragged the target toward the actual hand that drifted ahead in impedance (12/17, 777 mm).
                last = self._last_twist[side]
                reversed_parts, kept = np.zeros(6), twist.copy()

                for part in (slice(0, 3), slice(3, 6)):
                    if twist[part] @ last[part] < 0.0:
                        # A small flip is a bounce: it neither cancels nor replaces the last direction.
                        if np.linalg.norm(twist[part]) >= REVERSAL_MIN_INPUT:
                            reversed_parts[part] = last[part]
                        else:
                            kept[part] = last[part]

                target = self.cancel_pending(arm.target, actuals[side], reversed_parts)
                arm.target = self.integrate_limited(target, actuals[side], twist, dt, *limit)
                self._last_twist[side] = kept
            elif not self.impedance and self._pushing[side]:
                # Position mode drops unreached input on release and stops (12/16 user: "make holding on release the default"). Also matching the joint command had no effect and was reverted.
                # In impedance dropping it overshot 6 mm by inertia and got pulled back 7 mm, a visible twitch (12/17 user: "turn holding off for impedance").
                arm.target = self.cancel_pending(arm.target, actuals[side], self._last_twist[side])

            self._pushing[side] = pushing

        return actuals

    def solve(self, dt):
        """Solve one IK cycle covering dt [s] for both arms from the current joint commands."""
        self._set_command_state()

        for side, arm in self.arms.items():
            arm.step(dt)

    def record_cycle(self, twists, actuals):
        """Keep this cycle's values for the monitor and run log."""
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
        """Base-frame rotation vector from the actual pose to the target pose."""
        return Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).as_rotvec()

    @classmethod
    def cancel_pending(cls, target, actual, direction):
        """Remove only the part of the target leading the actual pose along direction (base-frame input). Other directions are kept."""
        result = np.array(target, dtype=float, copy=True)
        linear, angular = direction[:3], direction[3:]

        if np.any(linear != 0.0):
            unit = linear / np.linalg.norm(linear)
            ahead = (result[:3, 3] - actual[:3, 3]) @ unit

            if ahead > 0.0:
                result[:3, 3] -= ahead * unit

        if np.any(angular != 0.0):
            unit = angular / np.linalg.norm(angular)
            rotation = cls._rotation_lead(result, actual)
            ahead = rotation @ unit

            if ahead > 0.0:
                result[:3, :3] = Rotation.from_rotvec(rotation - ahead * unit).as_matrix() @ actual[:3, :3]

        return result

    @classmethod
    def integrate_limited(cls, pose, actual, twist, dt, max_position, max_rotation):
        """Move pose by base-frame input over dt, never leading the actual pose by more than max_position [m] / max_rotation [rad] along the input."""
        result = np.array(pose, dtype=float, copy=True)
        velocity = twist[:3] * LINEAR_VELOCITY
        speed = np.linalg.norm(velocity)

        if speed > 0.0:
            unit = velocity / speed
            room = max_position - (result[:3, 3] - actual[:3, 3]) @ unit
            result[:3, 3] += unit * min(speed * dt, max(room, 0.0))

        angular = twist[3:] * ANGULAR_VELOCITY
        rate = np.linalg.norm(angular)

        if rate > 0.0:
            unit = angular / rate
            room = max_rotation - cls._rotation_lead(result, actual) @ unit
            # Base-frame rotation, so multiply from the left.
            result[:3, :3] = Rotation.from_rotvec(unit * min(rate * dt, max(room, 0.0))).as_matrix() @ result[:3, :3]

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
        """Build the stop reason from the control manager state and the last control error message."""
        state = self._robot.get_control_manager_state().state
        message = "no cause found in the robot log"

        for entry in reversed(self._robot.get_last_log(50)):
            found = re.search(r'"message":"([^"]+)"', str(entry))

            if found:
                message = found.group(1)
                break

        return f"The robot stopped control: {message} ({state.name})"

    def disconnect(self):
        """Stop the command stream and disconnect. Power and servos stay on."""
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
    """Writes one row per control cycle to logs/teleop_<time>.csv. Positions base frame [m], orientations rotation vectors [rad], joints [deg].

    command is the commanded pose at the start of that cycle's IK (the last sent command). ik_bounds lists joints at a bound as "joint+/-cause"
    (cause 0-6 joint limit, 7 impedance lead). ik_singular_ratio is the needed joint speed ratio, ik_singular_stop the number of singular stop
    conditions, ik_singular_shrink the motion fraction kept after the actual singular value check (1 = not shrunk).
    The settings used go to the _settings.yaml of the same name.
    sent_q is the joint angles actually sent; lead is the hand motion sent ahead by velocity compensation (off: sent_q = cmd_q, lead = 0).
    """

    FLUSH_EVERY = 100

    def __init__(self, directory, settings):
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"teleop_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        # JSON is also valid YAML.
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
                "sigma_min", "singular_ratio", "singular_stop", "singular_shrink", "speed_ratio", "solve_ms", "bounds",
            )]
            header += [f"{side}_sent_q{index}_deg" for index in range(7)] + [f"{side}_lead_{key}" for key in TWIST_KEYS]
            header += [f"{side}_elbow_swivel_deg", f"{side}_elbow_side"]

        self._writer.writerow(header + ["events"])
        self._start = time.perf_counter()
        self._rows = 0
        self._texts = []

    def add_text(self, text):
        """Message to attach to the events column of the next row."""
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
            row += [f"{ik['sigma_min']:.5f}", f"{ik['singular_ratio']:.3f}", ik["singular_stop"], f"{ik['singular_shrink']:.2f}", f"{ik['speed_ratio']:.3f}",
                    f"{ik['solve_ms']:.3f}",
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
    """Draws state to the terminal at MONITOR_HZ and collects key presses. Without a terminal it only prints log lines."""

    LOG_LINES = 8
    ENGAGED_HOLD_S = 0.5  # keep an engaged filter visible this long (so one engaged cycle still shows)
    RED, YELLOW, GREEN, DIM, BOLD, RESET = "\033[1;31m", "\033[33m", "\033[32m", "\033[2m", "\033[1m", "\033[0m"

    def __init__(self, title):
        self.title = title
        self.stage = "starting"
        self._texts = deque(maxlen=200)
        self._keys = deque()
        self._cycle = None
        self._mouse = None
        self._engaged_at = {side: {} for side in SIDES}
        self._periods = deque(maxlen=100)
        self._running = False
        self._threads = []
        self._terminal = None  # terminal settings to restore

    def say(self, text):
        """One log line: into the log area while drawing, printed directly otherwise."""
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
            tty.setcbreak(sys.stdin)  # keys without Enter; Ctrl+C still works
            self._threads.append(threading.Thread(target=self._read_keys, daemon=True))

        if sys.stdout.isatty():
            self._running = True
            # Alternate screen, hidden cursor, and long lines truncated instead of wrapped.
            sys.stdout.write("\033[?1049h\033[?25l\033[?7l")
            self._threads.append(threading.Thread(target=self._draw_loop, daemon=True))

        for thread in self._threads:
            thread.start()

    def stop(self):
        """Restore the terminal and print the collected log to the normal screen."""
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
        """Pad to a display width; wide (CJK) characters take two cells."""
        return text + " " * (width - sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in text))

    def lines(self):
        """Lines to draw."""
        periods = list(self._periods) or [0.0]
        color = self.GREEN if self.stage == "running" else self.RED
        lines = [
            f"{self.BOLD}--- RB-Y1 3D mouse teleop | {self.title} | {time.strftime('%H:%M:%S')} ---{self.RESET}",
            f"State: {color}{self.stage}{self.RESET}   control period mean {1000 * np.mean(periods):.1f} ms, max {1000 * max(periods):.1f} ms",
        ]

        if self._cycle is not None:
            for side in SIDES:
                lines += self._arm_lines(side, self._cycle[side])

        lines += ["", *self._filter_lines(), "",
                  "Keys: r ready pose  i reinitialize  Ctrl+C quit | Mouse: left button cycles lock, both buttons toggle gripper", "-" * 100]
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
        engaged_text = ", ".join(FILTER_NAMES[name] for name in FILTERS if name in engaged) or "none"
        mouse = self._mouse
        reach = arm["lead"]
        return [
            "",
            f"{self.BOLD}[{SIDE_NAMES[side]}]{self.RESET} lock: {mouse.LOCK_NAMES[mouse.locks[side]]}"
            f" | gripper: {'closed' if mouse.gripper_closed[side] else 'open'}"
            f" | velocity comp {1000 * np.linalg.norm(reach[:3]):5.1f} mm {np.degrees(np.linalg.norm(reach[3:])):4.1f}°"
            f" | engaged filters: {self.YELLOW if engaged else ''}{engaged_text}{self.RESET}",
            "  " + self._label("input (-1..1)", 20) + "".join(f"  {k:>2}{v:+5.2f}" for k, v in zip(TWIST_KEYS, arm["input"])),
            f"  {self._label('hand position mm', 20)}" + "".join(f"  {k} {v:7.1f}" for k, v in zip("xyz", position))
            + f"   command-actual {1000 * np.linalg.norm(gap[:3]):5.1f} mm {np.degrees(np.linalg.norm(gap[3:])):5.1f}°"
            + f"   target-actual {1000 * np.linalg.norm(lead[:3]):5.1f} mm {np.degrees(np.linalg.norm(lead[3:])):5.1f}°",
            "  " + self._label("joint", 20) + "".join(f"{f'arm_{j}':>8}" for j in range(7)),
            row("command deg", command),
            row("actual deg", actual),
            row("command-actual deg", command - actual),
            "  " + self._label("singularity", 20) + self._singular_text(arm["ik"])
            + "   axis angles " + " ".join(f"{name} {v:3.0f}°" for name, v in zip(("shoulder", "elbow", "wrist"), pairs))
            + self._elbow_text(arm["ik"]),
        ]

    def _singular_text(self, ik):
        """Needed joint speed ratio: yellow above 80% of the stop boundary, red while stopping."""
        ratio = ik["singular_ratio"]
        color = self.RED if ik["singular_stop"] or ik["singular_shrink"] < 1.0 else self.YELLOW if ratio > 0.8 * SINGULAR_STOP_SPEED_RATIO else ""
        text = f"{color}needed joint speed {min(ratio, 99.9):4.2f}x{self.RESET}"
        return text + f" (stop at {SINGULAR_STOP_SPEED_RATIO:.2f}x)"

    def _elbow_text(self, ik):
        """Elbow swivel (0° up, ±180° down): yellow while ELBOW_SIDE holds it, red if the hand prevents it."""
        if ELBOW_SIDE is None:
            return ""

        angle = "  -" if ik["elbow_swivel"] is None else f"{np.degrees(ik['elbow_swivel']):4.0f}"
        color = (self.RESET, self.YELLOW, self.RED)[ik["elbow_side"]]
        return f"   {color}elbow swivel {angle}°{self.RESET}"

    def _filter_lines(self):
        cells = [
            f"{self.GREEN if on else self.DIM}{number:2d} {self._label(FILTER_NAMES[name], 26)}{'on' if on else 'off'}{self.RESET}"
            for number, (name, on) in enumerate(FILTERS.items(), start=1)
        ]
        return ["Filters: " + "  ".join(cells[:4]), "         " + "  ".join(cells[4:8]), "         " + "  ".join(cells[8:])]


def check_settings():
    """Reject invalid settings before the robot moves."""
    positive = ("LINEAR_VELOCITY", "ANGULAR_VELOCITY", "TARGET_STEP_LIMIT_M", "TARGET_STEP_LIMIT_RAD",
                "IK_SINGULAR_MARGIN_RAD", "IMPEDANCE_MAX_JOINT_SPEED_RATIO", "SINGULAR_STOP_SPEED_RATIO")
    not_negative = ("IMPEDANCE_LINEAR_LEAD_S", "IMPEDANCE_ANGULAR_LEAD_S", "TRANSLATION_CURVE_TEMPERATURE", "ROTATION_CURVE_TEMPERATURE",
                    "REVERSAL_MIN_INPUT")
    errors = [f"{name} must be greater than 0" for name in positive if not globals()[name] > 0.0]
    errors += [f"{name} must be 0 or greater" for name in not_negative if not globals()[name] >= 0.0]

    if set(FILTERS) != set(FILTER_NAMES):
        errors.append(f"FILTERS names do not match: {sorted(set(FILTERS) ^ set(FILTER_NAMES))}")

    if not COMMAND_MINIMUM_TIME_S > CONTROL_PERIOD_S:
        errors.append(f"COMMAND_MINIMUM_TIME_S must be greater than the control period ({CONTROL_PERIOD_S} s)")

    if ELBOW_SIDE not in (None, "down", "up"):
        errors.append('ELBOW_SIDE must be "down", "up" or None')

    if not 0 <= MAX_GRIPPER_OPEN <= 1000:
        errors.append("MAX_GRIPPER_OPEN must be 0-1000")

    if len(IK_POSTURE_WEIGHT) != 7 or min(IK_POSTURE_WEIGHT) < 0.0:
        errors.append("IK_POSTURE_WEIGHT must be 7 values of 0 or greater")

    if errors:
        raise ValueError("Invalid settings: " + "; ".join(errors))


def settings_snapshot(address, model, mode, use_gripper):
    """Settings of this run for the run log, with lowercase names."""
    names = [name for name, value in globals().items() if name.isupper() and isinstance(value, (bool, int, float, str, list, dict, type(None)))]
    values = {name.lower(): globals()[name] for name in names if name != "FILTER_NAMES"}
    return {**values, "robot_address": address, "robot_model": model, "impedance_enabled": mode == "impedance", "use_gripper": use_gripper}


def confirm_filters_off(address, mode):
    """At a non-simulator address, list disabled filters and ask for confirmation."""
    off = [FILTER_NAMES[name] for name, on in FILTERS.items() if not on and (name != "impedance_joint_speed_cap" or mode == "impedance")]

    if address in SIMULATOR_ADDRESSES or not off:
        return

    print(f"\nWarning: {address} is not a simulator address. The real robot will move.")
    print(f"Disabled filters: {', '.join(off)}")
    print("With filters off, joints may suddenly speed up near singularities and joint limits.")

    if input("Type yes to run anyway: ").strip().lower() != "yes":
        raise SystemExit("Not started.")


def control_loop(robot, mouse, monitor, run_log):
    stopped = False  # the robot ended control by itself; waiting for reinitialize (i)
    last = None  # previous cycle time; None means the target does not move this cycle
    next_time = time.perf_counter()

    while True:
        key = monitor.pop_key()

        if key == "r" and stopped:
            monitor.say("Control is stopped, ignoring. Press i to reinitialize.")
        elif key == "i" and not stopped:
            monitor.say("Control is running, no need to reinitialize. (i ignored)")
        elif key in ("r", "i"):
            monitor.stage = "moving to ready pose (mouse input ignored)"

            if key == "i":
                monitor.say("Reinitialize: clearing faults and re-enabling the control manager in unlimited mode.")

                try:
                    robot.reinitialize()
                except RuntimeError as exc:
                    monitor.say(f"Reinitialize failed: {exc}")
                    monitor.stage = "stopped: reinitialize failed (press i to retry)"
                    continue

                monitor.say("Reinitialized. Controlling in unlimited mode from now on.")
            else:
                robot.return_to_ready()

            stopped, last, next_time = False, None, time.perf_counter()
            monitor.stage = "running"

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
            monitor.say(f"{exc} Press i to reinitialize.")
            monitor.stage = "stopped (press i to reinitialize)"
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


def main(address, model, mode, use_gripper, log):
    check_settings()
    confirm_filters_off(address, mode)
    monitor = Monitor(f"{'impedance' if mode == 'impedance' else 'position'} control | {address}{'' if use_gripper else ' | no gripper'}")
    run_log = RunLog(LOG_DIR, settings_snapshot(address, model, mode, use_gripper)) if log else None

    def say(text):
        monitor.say(text)

        if run_log is not None:
            run_log.add_text(text)

    mouse = SpaceMouse(say)
    robot = Robot(address, model, mode == "impedance", use_gripper, say)

    def stop(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)

    try:
        print("\n[1/3] Connecting and calibrating the 3D mice")
        mouse.connect()
        mouse.calibrate()
        print(f"\n[2/3] Connecting the robot and moving to the ready pose ({address})")
        robot.connect()
        print("\n[3/3] Teleop started")
        monitor.stage = "running"
        monitor.start()
        control_loop(robot, mouse, monitor, run_log)
    except KeyboardInterrupt:
        print("\nExiting.", flush=True)
    finally:
        try:
            robot.disconnect()
        finally:
            monitor.stop()
            mouse.disconnect()

            if run_log is not None:
                run_log.close()
                print(f"Run log: {run_log.path}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--address", default=ROBOT_ADDRESS, help=f"robot address (default {ROBOT_ADDRESS}, simulator)")
    parser.add_argument("--model", choices=SUPPORTED_MODELS, required=True, help="robot model (m for the simulator); not read from the robot, so give the right one")
    parser.add_argument("--mode", choices=("position", "impedance"), default="position", help="joint position / joint impedance (default position)")
    parser.add_argument("--no_gripper", action="store_true", help="run without the gripper (simulator, robots without a gripper)")
    parser.add_argument("--log", action="store_true", help="write a run log (CSV) to logs/")
    args = parser.parse_args()

    try:
        main(args.address, args.model, args.mode, not args.no_gripper, args.log)
    except (ConnectionError, RuntimeError, ValueError) as error:
        sys.exit(f"Error: {error}")
