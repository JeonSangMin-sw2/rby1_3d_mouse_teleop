"""Teleoperate both RB-Y1 arms with two 3D mice (SpaceMouse), from a PC off the robot. This single file is the whole program.

PC version of examples/rby1_3d_mouse_teleop.py: the same teleop, plus a gripper driven through examples/gripper_server.py on the UPC
(--gripper_user), over an SSH tunnel to the --address host port 2222. Changes to the teleop itself go into both files.

    python examples/rby1_3d_mouse_teleop_pc.py --address 192.168.1.40:50051 --model a --mode impedance --gripper_user   # PC, gripper via UPC
    python examples/rby1_3d_mouse_teleop_pc.py --address 127.0.0.1:50051 --model m --mode position --no_gripper         # simulator

Sequence: mouse setup -> robot connection and power -> gripper -> ready pose -> 100 Hz teleop + terminal monitor (20 Hz).
On first use, follow the SpaceMouse setup in README.md and check the mice with check_mouse.py.
Change values in the user settings below. Keys: r ready pose, i reinitialize (after the robot stopped), Ctrl+C quit.
"""

import argparse
import atexit
import csv
import json
import re
import select
import shutil
import signal
import socket
import subprocess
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

# User settings: everything from here to ELBOW_SIDE. Tuned values that should not change live in the classes that use them.

# --- Robot ---
READY_POSE_DEG = {  # default A/M ready pose from the rby1-sdk examples
    "torso": [0.0, 45.0, -90.0, 45.0, 0.0, 0.0],
    "right_arm": [0.0, -5.0, 0.0, -120.0, 0.0, 70.0, 0.0],
    "left_arm": [0.0, 5.0, 0.0, -120.0, 0.0, 70.0, 0.0],
}
TCP_OFFSET_M = [0.0, 0.0, -0.11]  # point the hand moves and rotates about, in the gripper body (ee) frame [m]
MAX_GRIPPER_OPEN = 1000  # how far the gripper opens, 0-1000

# --- Hand speed ---
LINEAR_VELOCITY = 0.1  # hand speed at full mouse push [m/s]
ANGULAR_VELOCITY = 0.5  # hand rotation speed at full mouse twist [rad/s]
# Hand tremor filter: time constant [s] of a low-pass on the mouse axes; the response lags by about this much. 0 turns it off.
# On the 12/22-23 real logs 0.03 cut push/twist tremor 17/11%, 0.05 27/22%, 0.1 50/42%. 2026-12-29 user: "build it but keep it at 0".
MOUSE_FILTER_S = 0.0

# --- Impedance gains (--mode impedance) ---
# rby1-lerobot config_rby1.py default (4ccfb03) with arm_0 1075 -> 900. 2026-12-21 user: "lerobot default ... j0 only goes over 1000, so lower it to about 900".
# 2026-12-23 user: "split stiffness into left and right, 300 for now, same values". 2026-12-29 user lowered all joints to the values below.
LEFT_ARM_STIFFNESS = [400.0, 400.0, 400.0, 200.0, 150.0, 150.0, 100.0]
RIGHT_ARM_STIFFNESS = [400.0, 400.0, 400.0, 200.0, 150.0, 150.0, 100.0]
ARM_TORQUE_LIMIT = [40.0, 40.0, 40.0, 30.0, 30.0, 30.0, 30.0]
ARM_DAMPING_RATIO = 1.0  # one value for all 7 joints. 2.0 calmed j6 but made j0-j5 torque chatter (12/23 log)
# j6 acceleration limit of the impedance command's trajectory [rad/s²]; the other joints keep the robot's URDF limits. None sends no limit (robot uses URDF).
# 2026-12-23 user: "adjust only j6" and "set the URDF max for now": 10.0 in every A/M URDF of rby1-sdk. rby1_ft uses these when recording too.
LEFT_ARM_J6_ACCELERATION_LIMIT = 10.0
RIGHT_ARM_J6_ACCELERATION_LIMIT = 10.0
# Velocity compensation: send a pose ahead by commanded hand velocity × this time (straight line in hand space). 0 disables it.
# Larger than the robot delay overshoots on stop. 0.3 (simulator) made the real robot (K150) run 11 mm ahead and slide 16-23 mm during rotation.
# 2026-12-18 user: "Fix both" → 0.2 (measured real-robot lag 0.20 s) and 0.1, since joints follow a rotation lead unevenly (arm_0 0%, arm_3/4 75%).
# With arm stiffness 900-300, 0.2 ran 8 mm past the stop (max 19, 12/21 log). 2026-12-21 user: 0.1 / 0.05 "seems fine".
IMPEDANCE_LINEAR_LEAD_S = 0.1
IMPEDANCE_ANGULAR_LEAD_S = 0.05

# --- Elbow ---
# Half the elbow stays in around the shoulder→wrist axis: "down" lower half, "up" upper half (boundary horizontal), None off. The hand target wins.
# 2026-12-16 user: "keep the elbow from rising too high, rotate only above or only below", "ELBOW_SIDE first".
ELBOW_SIDE = "down"

# Fixed values shared by the classes and the LeRobot plugin
SIDES = ("right", "left")
CONTROL_PERIOD_S = 0.01  # 100 Hz control loop
MAX_DT_S = 0.05  # if a cycle runs late, the target moves by at most this much time
LOG_DIR = Path(__file__).resolve().parent / "logs"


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
    DEADZONE = 0.05  # translation or rotation input shorter than this (vector length) is ignored
    INPUT_TIMEOUT_S = 0.1  # mouse axis input older than this counts as zero
    COMBO_WINDOW_S = 0.4  # pressing both buttons within this time toggles the gripper
    # Sensitivity curve (always on): larger is slower for small pushes, 0 is linear. 10 gives 23% at half push. A full push stays 1.
    # 2026-12-18 user: "looks fine; keep it always on and remove the flag". 2026-12-21 user: fixed here as part of the mouse.
    TRANSLATION_CURVE_TEMPERATURE = 10.0
    ROTATION_CURVE_TEMPERATURE = 6.0

    def __init__(self, say=print):
        self.say = say
        self._stack = ExitStack()
        self._devices = {}
        self._paths = {}  # arm -> device path
        self._device_to_base = {}  # arm -> rotation from device vectors to base vectors
        self._buttons = {side: self.ButtonTracker(self.COMBO_WINDOW_S) for side in SIDES}
        self.locks = {side: self.LOCKS[0] for side in SIDES}
        self.gripper_closed = {side: False for side in SIDES}
        # For the run log: last raw 6-axis values and whether they were fresh
        self.raw_axes = {side: np.zeros(6) for side in SIDES}
        self.raw_fresh = {side: False for side in SIDES}
        self._smoothed = {side: np.zeros(6) for side in SIDES}  # MOUSE_FILTER_S output
        self._smoothed_at = {side: None for side in SIDES}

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
            name = f"{side} arm"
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
            fresh = now - state["t"] <= self.INPUT_TIMEOUT_S
            self.raw_axes[side] = np.array([state[axis] for axis in self.AXES])
            self.raw_fresh[side] = fresh
            axes = self._smooth(side, self.raw_axes[side] if fresh else np.zeros(6), now)
            twists[side] = self.to_base(self.apply_lock(axes, self.locks[side]), self._device_to_base[side])

            for event in self._buttons[side].update(state["buttons"], now):
                self._handle_button(side, event)

        return twists

    def _smooth(self, side, axes, now):
        """Low-pass the 6 mouse axes by MOUSE_FILTER_S. A released push or twist is zeroed at once, so the hand does not coast."""
        if MOUSE_FILTER_S <= 0.0:
            return axes

        last, self._smoothed_at[side] = self._smoothed_at[side], now
        dt = CONTROL_PERIOD_S if last is None else now - last
        smoothed = self._smoothed[side] + dt / (dt + MOUSE_FILTER_S) * (axes - self._smoothed[side])

        for part in (slice(0, 3), slice(3, 6)):
            if np.linalg.norm(axes[part]) <= self.DEADZONE:
                smoothed[part] = 0.0

        self._smoothed[side] = smoothed
        return smoothed

    def _handle_button(self, side, event):
        if event == self.ButtonTracker.COMBO:
            self.gripper_closed[side] = not self.gripper_closed[side]
            self.say(f"{side} arm gripper {'close' if self.gripper_closed[side] else 'open'}")
        elif event == self.ButtonTracker.LEFT:
            self.locks[side] = self.LOCKS[(self.LOCKS.index(self.locks[side]) + 1) % len(self.LOCKS)]
            self.say(f"{side} arm lock: {self.LOCK_NAMES[self.locks[side]]}")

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
        parts = []

        for vector, temperature in ((axes[:3], cls.TRANSLATION_CURVE_TEMPERATURE), (axes[3:], cls.ROTATION_CURVE_TEMPERATURE)):
            vector = vector / max(1.0, np.linalg.norm(vector))  # keep diagonal input at magnitude <= 1
            parts.append(device_to_base @ cls.curve(cls.radial_deadzone(vector), temperature))

        return np.concatenate(parts)

    @classmethod
    def radial_deadzone(cls, vector):
        """Remove DEADZONE from the vector length (0..1) and stretch the rest back to 0..1; the direction is kept.

        A per-axis deadzone bent small diagonal pushes 10-16° toward the larger axis (12/21 log). 2026-12-21 user chose the radial one.
        """
        length = np.linalg.norm(vector)

        if length <= cls.DEADZONE:
            return np.zeros_like(vector)

        return vector * ((length - cls.DEADZONE) / (1.0 - cls.DEADZONE) / length)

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


class IkSolver:
    """Solves one arm's hand target into a joint command, one cycle at a time, and holds that arm's kinematics.

    The problem is weighted least squares with per-joint bounds (same as rby1-sdk rb::OptimalControl), solved with scipy lsq_linear (BVLS).
    It continues from the last sent joint command, not the measured angles.
    """

    # Same weights as the rby1 ROS2 driver: position [1/m], rotation [1/rad]
    POSITION_WEIGHT = 1000.0
    ROTATION_WEIGHT = 100.0
    POSTURE_WEIGHT = [1.0] * 7  # per-joint reluctance to move, relative to position error 1000/m and rotation error 100/rad
    MIN_STEP_WIDTH = 1e-9  # lsq_linear requires lower < upper
    SWIVEL_LINKS = ("arm_1", "arm_3", "arm_5")  # points that define the elbow swivel angle: shoulder, elbow, wrist link origins
    # Singular stop: never move to a pose where the worst-direction joint speed at full mouse input exceeds this × the URDF limit.
    # 1 means going only as far as the input can be followed within URDF speeds. 2026-12-17 user: boundary 1.0, "singular_stop always exists".
    SINGULAR_STOP_SPEED_RATIO = 1.0
    # Impedance joint speed cap: if a joint exceeds URDF max speed × this, slow the whole hand uniformly. 0.15 gives arm_0-3 27°/s, arm_4/5 54°/s, arm_6 18°/s.
    # Simulator (joint damping 50) full pull: command-actual hand gap 108 → 20 mm (0.3 had no effect, 12/17). 2026-12-17 user: "apply it to impedance only".
    IMPEDANCE_MAX_JOINT_SPEED_RATIO = 0.15
    # The speed cap and joint limit slowdown were filter switches; 2026-12-21 user: always on ("all as recommended").
    # Removed (2026-12-18 user): acceleration limit, elbow retract, posture adjustment, stop settling, per-joint lead limit, mouse axis filter.
    # In the simulator retract and settling never engaged; the acceleration limit overshot the singular boundary 1.38x and drifted 32° at zero input.
    LIMITER_NAMES = ("joint speed cap", "joint limit slowdown")
    # Singularities: (axis a, trigger joint, axis b). The trigger joint angle aligns axes a and b (shoulder arm_1, elbow arm_3, wrist arm_5).
    SINGULAR_PAIRS = ((0, 1, 2), (2, 3, 4), (4, 5, 6))
    CAUSES = tuple(f"arm_{joint} limit" for joint in range(7))

    # Joint limit slowdown: approach speed <= this × remaining angle [1/s] (100°/s at 20°, 50°/s at 10°).
    # 2026-12-18 user: "no problem in use and it prevents inertia errors, so keep it on".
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

    def __init__(self, side, dynamics, model, limits, velocity_limit, impedance, say=print):
        self.side = side
        self.name = f"{side} arm"
        self._dynamics = dynamics
        self.arm_idx = getattr(model, f"{side}_arm_idx")
        # Link indices: 0 base, 1 ee, then the 3 SWIVEL_LINKS. The probe state checks a candidate pose without touching the main one.
        links = ["base", f"ee_{side}", *(f"link_{side}_{link}" for link in self.SWIVEL_LINKS)]
        self._state = dynamics.make_state(links, model.robot_joint_names)
        self._probe = dynamics.make_state(links, model.robot_joint_names)
        self._q = None
        self._tcp = np.eye(4)
        self._tcp[:3, 3] = TCP_OFFSET_M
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

    def step(self, measured_q, dt):
        """Solve one IK cycle covering dt [s] from the joint command, with the rest of the body at measured_q (full robot joints)."""
        # Use the time that actually passed. A fixed 10 ms on a 22 ms loop (NVIDIA PC, 12/18) made velocity compensation 2.1× too large.
        dt = dt if dt > 0.0 else CONTROL_PERIOD_S
        q, lower, upper = self.command, self.lower, self.upper
        commanded = np.array(measured_q, dtype=float)
        commanded[self.arm_idx] = q
        self.set_q(commanded)
        scale = np.array([LINEAR_VELOCITY] * 3 + [ANGULAR_VELOCITY] * 3) * dt
        current = self.tcp()
        self.command_pose = current
        jacobian = self.jacobian()
        angles = self.axis_pair_angles(jacobian[3:])
        error = self.pose_error(self.target, current, scale[0], scale[3])

        # Approach speed toward joint limits enters the IK as per-joint bounds, so the other joints keep following the input.
        step_lower, step_upper, lower_cause, upper_cause = self.approach_bounds(q, lower, upper, dt)
        started = time.perf_counter()
        box = self.step_box(q, lower, upper, self.velocity_limit * dt, (step_lower, step_upper))
        solved = self.solve(jacobian, error, box, None)
        solved, elbow_angle, elbow_state = self._keep_elbow_side(jacobian, error, box, scale, solved, dt)
        solved, singular_ratio, singular_stop, singular_shrink = self._stop_at_singularity(jacobian, error, box, solved)
        solve_ms = 1000.0 * (time.perf_counter() - started)

        soft_max_step = self.IMPEDANCE_MAX_JOINT_SPEED_RATIO * self.velocity_limit * dt
        speed_ratio = float(np.max(np.abs(solved) / soft_max_step))
        # Scale the whole solution; clipping one joint twists the hand direction. Position mode tracks well, so it is not capped (12/17).
        capped = self.impedance and speed_ratio > 1.0
        step = solved / speed_ratio if capped else solved
        # Never leave the joint limits (if already outside, only don't go further).
        command = np.clip(q + step, np.minimum(lower, q), np.maximum(upper, q))
        self.command = command
        self._update_lead(jacobian, command - q, dt)

        at_upper = np.isclose(solved, step_upper, atol=1e-9)
        at_lower = np.isclose(solved, step_lower, atol=1e-9) & ~at_upper
        self.trace = {
            "solved": solved / dt,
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

        points, point_jacobians = self.arm_points()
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

        held, dropped = self.solve_prioritized(jacobian, error, box, scale, (row, change), solved)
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
        elif ratio < self.STOP_RELEASE_SCALE * self.SINGULAR_STOP_SPEED_RATIO:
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
        allowed = np.minimum(1.0 / self.SINGULAR_STOP_SPEED_RATIO - values, 0.0) - gradients @ offset
        active = []
        # Least-squares conditions leave ~1e-9 residual; a 1e-12 tolerance flagged every cycle and fell through to joint conditions.
        violated = lambda x: [i for i in range(len(values)) if gradients[i] @ x < allowed[i] - self.STOP_GRADIENT_TOLERANCE]

        if violated(solved):
            # Without bounds the IK solution is a linear map (hand error -> joint step), so each axis's effect on singular values is known upfront.
            weights = np.array([self.POSITION_WEIGHT] * 3 + [self.ROTATION_WEIGHT] * 3) ** 2
            posture = np.diag(np.asarray(self.POSTURE_WEIGHT, dtype=float) ** 2)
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
        limit = max(self.SINGULAR_STOP_SPEED_RATIO * (1.0 + self.STOP_CHECK_TOLERANCE), 1.0 / values[-1])

        for shrink in self.STOP_SHRINK_STEPS:
            moved = start + shrink * solved
            if 1.0 / self.singular_values(self.jacobian_at(moved), gradients=False)[0][-1] <= limit:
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
        linear, angular = jacobian[:3].T, jacobian[3:].T
        count = jacobian.shape[1]
        # All pairs at once; a 7×7 loop of np.cross took about half of each IK cycle (profile 12/21).
        axis_linear = np.cross(angular[:, None, :], linear[None, :, :])  # [j, k] = z_j × linear_k
        axis_angular = np.cross(angular[:, None, :], angular[None, :, :])
        upper = np.triu(np.ones((count, count), dtype=bool))[:, :, None]  # j <= k
        result = np.zeros((count, 6, count))
        result[:, :3, :] = np.where(upper, axis_linear, axis_linear.transpose(1, 0, 2)).transpose(0, 2, 1)
        result[:, 3:, :] = np.where(upper, axis_angular, 0.0).transpose(0, 2, 1)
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
        max_lead = np.minimum(self.velocity_limit * lead_time.max(), np.asarray(ARM_TORQUE_LIMIT) / np.asarray(arm_stiffness(self.side)))
        box = self.step_box(self.command, self.lower, self.upper, max_lead, unbounded)
        ahead = self.solve(jacobian, self.lead, box, None)
        # The lead pose must respect the singular boundary too; otherwise the arm overshot ~20 mm while the command stopped (12/17).
        ahead = self._hold_singular(jacobian, self.lead, box, step, ahead)[0]
        self.sent = self.command + ahead

    def engaged_limiters(self):
        """LIMITER_NAMES entries that slowed the command this cycle (for the monitor)."""
        engaged = (self.impedance and self.trace["speed_ratio"] > 1.0, len(self.trace["bounds"]) > 0)
        return {name for name, on in zip(self.LIMITER_NAMES, engaged) if on}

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
        step_lower = -rate * np.maximum(q - lower, 0.0)
        step_upper = rate * np.maximum(upper - q, 0.0)
        return step_lower, step_upper, np.arange(len(q)), np.arange(len(q))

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
        matrix = np.vstack([weights[:, None] * jacobian, np.diag(np.asarray(cls.POSTURE_WEIGHT, dtype=float))])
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
    def solve_prioritized(cls, jacobian, error, box, scale, swivel, task):
        """IK where the hand target comes first. task is the solution without the swivel term. Returns (joint step, whether the swivel term was dropped).

        If the swivel term changes hand motion by more than PRIORITY_TOLERANCE, cut it to what is reachable and re-solve; drop it if still over.
        """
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

    # Kinematics of this arm: TCP pose, Jacobians and elbow points at the configuration given to set_q (full robot joints).
    def set_q(self, q, state=None):
        state = self._state if state is None else state
        state.set_q(q)
        self._dynamics.compute_forward_kinematics(state)

        if state is self._state:
            self._q = np.array(q, dtype=float)

    def tcp_at(self, q):
        """Base-frame TCP pose 4x4 at q (full robot joints). Leaves the solver configured at q."""
        self.set_q(q)
        return self.tcp()

    def _pose(self, index, state=None):
        return np.array(self._dynamics.compute_transformation(self._state if state is None else state, 0, index))

    def _body_jacobian(self, index, state=None):
        return np.asarray(self._dynamics.compute_body_jacobian(self._state if state is None else state, 0, index))[:, self.arm_idx]

    def tcp(self):
        """Base-frame TCP pose 4x4."""
        return self._pose(1) @ self._tcp

    def jacobian(self, state=None):
        """TCP Jacobian 6×7 ([linear; angular], base orientation), converted from the SDK body Jacobian ([ee angular; ee origin linear])."""
        rotation = self._pose(1, state)[:3, :3]
        body = self._body_jacobian(1, state)
        angular = rotation @ body[:3]
        # TCP velocity = ee origin velocity + angular velocity × (ee origin -> TCP)
        linear = rotation @ body[3:] + np.cross(angular.T, rotation @ np.asarray(TCP_OFFSET_M, dtype=float)).T
        return np.vstack([linear, angular])

    def jacobian_at(self, arm_q):
        """TCP Jacobian with this arm's joints at arm_q and the rest as given to set_q, computed on the probe state."""
        q = self._q.copy()
        q[self.arm_idx] = arm_q
        self.set_q(q, self._probe)
        return self.jacobian(self._probe)

    def arm_points(self):
        """Shoulder, elbow and wrist positions (base frame) and each point's 3×7 position Jacobian."""
        points, jacobians = [], []

        for index in range(2, 2 + len(self.SWIVEL_LINKS)):
            pose = self._pose(index)
            points.append(pose[:3, 3])
            jacobians.append(pose[:3, :3] @ self._body_jacobian(index)[3:])

        return points, jacobians


class Gripper:
    """Drives /dev/rby1_gripper directly, like SDK example 35. Opens only on the robot UPC; homing in connect() moves the fingers end to end.

    With remote="host:port" every call goes instead to examples/gripper_server.py running on the UPC (one text line per call).
    With rpc_ip="..." the same, through an SSH tunnel this class opens itself: user@rpc_ip port 2222 (the RPC forwards it to the
    UPC's SSH) to the server on the UPC's loopback. ssh asks for the password on the terminal; an SSH key avoids that.
    Gripper power (tool flange 12 V) is not switched here: the teleop sets it in Robot, and for the server it is switched by hand.
    """

    IDS = {"right": 0, "left": 1}
    BAUD_RATE = 2_000_000
    HOMING_TORQUE = 0.3
    HOLD_TORQUE = 5.0
    LOOP_PERIOD_S = 0.1
    HOMING_STILL_COUNT = 30  # an end is reached after this many cycles without encoder change (value from example 35)
    HOMING_TIMEOUT_S = 15.0
    # Remote reply waits: init covers both homing directions plus setup.
    REMOTE_TIMEOUT_S = {"init": 2 * HOMING_TIMEOUT_S + 10.0}
    REMOTE_DEFAULT_TIMEOUT_S = 5.0
    SSH_PORT = 2222
    SERVER_PORT = 5555  # gripper_server.py default, on the UPC's loopback
    TUNNEL_TIMEOUT_S = 60.0  # room to type the SSH password (and accept a new host key)

    def __init__(self, remote=None, rpc_ip=None, user="nvidia"):
        if remote is not None and rpc_ip is not None:
            raise ValueError("Give remote (host:port) or rpc_ip (SSH tunnel), not both.")

        self._ssh_target = None if rpc_ip is None else f"{user}@{rpc_ip}"
        self._remote = remote if rpc_ip is None else f"{self._ssh_target} (SSH tunnel)"
        self._tunnel = None  # the ssh process
        self._tunnel_port = None
        self._sock = None
        self._reader = None
        self._bus = None
        self._ids = list(self.IDS.values())
        self._min_q = np.full(len(self._ids), np.inf)
        self._max_q = np.full(len(self._ids), -np.inf)
        self._target_q = None
        self._closed = None
        self._homed = False
        self._lock = threading.Lock()
        self._bus_lock = threading.Lock()  # the loop thread writes while status() reads
        self._running = False
        self._thread = None

    def connect(self):
        """Initialize: homing, then hold both grippers open. Calling it again re-homes (needed after power is switched off and on)."""
        if self._remote is not None:
            self._call("init")
            return

        self._stop()

        if self._bus is None:
            bus = rby.DynamixelBus(upc.GripperDeviceName)

            if not bus.open_port():
                raise RuntimeError(
                    f"Could not open the gripper port: {upc.GripperDeviceName}. Without a gripper or off the robot UPC, run with --no_gripper."
                )

            if not bus.set_baud_rate(self.BAUD_RATE):
                raise RuntimeError("Could not set the gripper baud rate.")

            self._bus = bus

        self._bus.set_torque_constant([1.0] * len(self._ids))

        for side, dev_id in self.IDS.items():
            if not self._bus.ping(dev_id):
                raise RuntimeError(f"The {side} arm gripper (Dynamixel ID {dev_id}) does not respond.")

        self._bus.group_sync_write_torque_enable([(i, 1) for i in self._ids])
        self._home()
        self._set_mode(rby.DynamixelBus.CurrentBasedPositionControlMode)
        self._bus.group_sync_write_send_torque([(i, self.HOLD_TORQUE) for i in self._ids])
        self._homed = True
        self.set_closed({side: False for side in self.IDS})
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def status(self):
        """Whether homed, the last closed command, encoders (None when the read fails, e.g. gripper power off) and homed range per arm."""
        if self._remote is not None:
            return self._call("status")

        encoders = None

        if self._homed:
            with self._bus_lock:
                read = self._bus.group_fast_sync_read_encoder(self._ids)

            # A failed or partial read is reported as null rather than an old value; the server treats it as no response.
            by_id = dict(read) if read is not None else {}

            if all(dev_id in by_id for dev_id in self._ids):
                encoders = {side: float(by_id[dev_id]) for side, dev_id in self.IDS.items()}

        return {
            "initialized": self._homed,
            "closed": None if self._closed is None else dict(self._closed),
            "encoder": encoders,
            "range": None if not self._homed else {
                side: [float(self._min_q[k]), float(self._max_q[k])] for k, side in enumerate(self.IDS)
            },
        }

    def _call(self, command):
        """Send one command line and wait for its reply: "ok [json]" or "error <message>"."""
        if self._sock is None:
            self._sock = self._open_connection()
            self._reader = self._sock.makefile("r", encoding="utf-8", newline="\n")

        try:
            self._sock.settimeout(self.REMOTE_TIMEOUT_S.get(command.split()[0], self.REMOTE_DEFAULT_TIMEOUT_S))
            self._sock.sendall((command + "\n").encode("utf-8"))
            reply = self._reader.readline()
        except (OSError, ValueError) as error:
            # After a timeout a late reply could be read as the answer to the next command, so drop the connection.
            self._close_remote()
            raise ConnectionError(f"Gripper server {self._remote}: {command!r} failed ({error}).{self._tunnel_note()}") from error

        if not reply:
            self._close_remote()
            raise ConnectionError(f"Gripper server {self._remote} closed the connection during {command!r}.{self._tunnel_note()}")

        kind, _, body = reply.strip().partition(" ")

        if kind == "error":
            raise RuntimeError(f"Gripper server: {command!r} failed: {body}")

        if kind != "ok":
            self._close_remote()
            raise RuntimeError(f"Gripper server sent an unexpected reply to {command!r}: {reply.strip()!r}")

        return json.loads(body) if body else None

    def _close_remote(self):
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None
                self._reader = None

    def _open_connection(self):
        if self._ssh_target is None:
            try:
                host, _, port = self._remote.rpartition(":")
                return socket.create_connection((host, int(port)), timeout=self.REMOTE_DEFAULT_TIMEOUT_S)
            except (OSError, ValueError) as error:
                raise ConnectionError(f"Gripper server {self._remote}: connection failed ({error}).") from error

        if self._tunnel is None or self._tunnel.poll() is not None:
            self._open_tunnel()

        where = f"SSH tunnel to {self._ssh_target} port {self.SSH_PORT}"
        deadline = time.monotonic() + self.TUNNEL_TIMEOUT_S

        while True:
            try:
                return socket.create_connection(("127.0.0.1", self._tunnel_port), timeout=self.REMOTE_DEFAULT_TIMEOUT_S)
            except ConnectionRefusedError:
                pass  # ssh binds the local port only after login; the first connection that gets through is the real one
            except OSError as error:
                raise ConnectionError(f"{where}: connection failed ({error}).") from error

            if self._tunnel.poll() is not None:
                raise ConnectionError(f"{where} failed: {self._tunnel_end_message()}")

            if time.monotonic() > deadline:
                self._close_tunnel()
                raise ConnectionError(f"{where} was not ready within {self.TUNNEL_TIMEOUT_S:.0f} s.")

            time.sleep(0.2)

    def _open_tunnel(self):
        self._close_tunnel()

        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]

        command = [
            "ssh", "-N", "-p", str(self.SSH_PORT),
            "-o", "ExitOnForwardFailure=yes",
            "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3",  # notice a dead link within about 15 s
            "-L", f"127.0.0.1:{port}:127.0.0.1:{self.SERVER_PORT}",
            self._ssh_target,
        ]

        # ssh asks for a password or host key confirmation on /dev/tty, so stdin is not needed. stderr is kept for error messages.
        try:
            self._tunnel = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        except OSError as error:
            raise ConnectionError(f"Could not start ssh: {error}") from error

        self._tunnel_port = port
        atexit.register(self._tunnel.terminate)  # no ssh left running if the program ends without disconnect()

    def _tunnel_end_message(self):
        """ssh's own error output once it has exited; forgets the process."""
        tunnel, self._tunnel = self._tunnel, None
        message = " ".join(tunnel.stderr.read().split())
        tunnel.stderr.close()
        return message or f"ssh exited with code {tunnel.returncode}"

    def _tunnel_note(self):
        """A sentence to add to a failed tunneled call: why the tunnel ended, or that it is up and the server side is the question."""
        if self._ssh_target is None:
            return ""

        if self._tunnel is not None and self._tunnel.poll() is not None:
            return f" The SSH tunnel ended: {self._tunnel_end_message()}"

        return " The SSH tunnel is up: the server ended this connection, or examples/gripper_server.py is not running on the UPC."

    def _close_tunnel(self):
        if self._tunnel is None:
            return

        tunnel, self._tunnel = self._tunnel, None

        if tunnel.poll() is None:
            tunnel.terminate()

            try:
                tunnel.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                tunnel.kill()
                tunnel.wait()

        tunnel.stderr.close()

    def _set_mode(self, mode):
        self._bus.group_sync_write_torque_enable([(i, 0) for i in self._ids])
        self._bus.group_sync_write_operating_mode([(i, mode) for i in self._ids])
        self._bus.group_sync_write_torque_enable([(i, 1) for i in self._ids])

    def _home(self):
        """Push both ways and use where the encoders stop as the range. Still cycles are cumulative (consecutive never ends if it jitters at the end)."""
        self._set_mode(rby.DynamixelBus.CurrentControlMode)
        q = np.zeros(len(self._ids))
        # A power cycle can move the encoder origin, so a re-home starts from an empty range.
        self._min_q = np.full(len(self._ids), np.inf)
        self._max_q = np.full(len(self._ids), -np.inf)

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
        if self._remote is not None:
            self._call(f"closed {int(bool(closed['right']))} {int(bool(closed['left']))}")
            return

        if not self._homed:
            raise RuntimeError("The gripper is not initialized: call connect() first.")

        opening = np.array([0.0 if closed[side] else MAX_GRIPPER_OPEN / 1000.0 for side in self.IDS])

        with self._lock:
            self._target_q = self._max_q - opening * (self._max_q - self._min_q)
            self._closed = {side: bool(closed[side]) for side in self.IDS}

    def _loop(self):
        while self._running:
            with self._lock:
                target = self._target_q

            with self._bus_lock:
                self._bus.group_sync_write_send_position([(dev_id, q) for dev_id, q in zip(self._ids, target.tolist())])

            time.sleep(self.LOOP_PERIOD_S)

    def _stop(self):
        """Stop the position loop and turn torque off; the port stays open for the next connect()."""
        self._running = False
        self._homed = False
        self._closed = None

        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

        if self._bus is not None:
            self._bus.group_sync_write_torque_enable([(i, 0) for i in self._ids])

    def disconnect(self):
        """Torque off and release the port. Remote: the server does that ("release"), then the connection closes.

        Without an open connection there is nothing to release: the server already let go when it dropped the connection,
        or (after a client crash) it holds the last command until a client sends release or the gripper loses power.
        """
        if self._remote is not None:
            try:
                if self._sock is not None:
                    self._call("release")
            finally:
                try:
                    self._close_remote()
                finally:
                    self._close_tunnel()

            return

        try:
            self._stop()
        finally:
            # DynamixelBus (SDK 0.10) has no close_port; dropping the object releases it.
            self._bus = None


class BackgroundGripper:
    """Runs a remote Gripper's set_closed on its own thread, so the 100 Hz control loop never waits on the network.

    Only the latest command is kept. A failure (gripper lost, connection) is reported through say and the arms keep going;
    the next change is tried again. connect() and disconnect() block, as they do for the local gripper.
    """

    def __init__(self, gripper, say):
        self._gripper = gripper
        self._say = say
        self._pending = None
        self._wake = threading.Condition()
        self._running = False
        self._thread = None

    def connect(self):
        self._gripper.connect()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def set_closed(self, closed):
        with self._wake:
            self._pending = dict(closed)
            self._wake.notify()

    def _loop(self):
        while True:
            with self._wake:
                while self._running and self._pending is None:
                    self._wake.wait()

                if not self._running:
                    return

                closed, self._pending = self._pending, None

            try:
                self._gripper.set_closed(closed)
            # Any error is shown and the thread keeps going: dying here would drop every later gripper command unseen (e.g. ValueError from a malformed reply).
            except Exception as error:
                self._say(f"Gripper command failed: {type(error).__name__}: {error}")

    def disconnect(self):
        """Stop sending (a command not yet sent is dropped), then release the gripper and close the tunnel."""
        with self._wake:
            self._running = False
            self._wake.notify()

        if self._thread is not None:
            # A call in progress ends within its socket timeout; the gripper connection is only used by that thread until now.
            self._thread.join(timeout=Gripper.REMOTE_DEFAULT_TIMEOUT_S + 1.0)
            self._thread = None

        self._gripper.disconnect()


class Robot:
    """RB-Y1 connection, ready pose and teleop commands. Each step() accumulates input into the hand target, solves IK and streams joint commands."""

    READY_MINIMUM_TIME_S = 5.0
    STREAM_HOLD_TIME_S = 30.0
    # Minimum time for one joint command to reach its target [s]. At 0.1 a full push reached only 71% of max speed (simulator 12/12).
    # 0.05 adds sideways wobble after reversing (free_z 12→22 mm/s). 2026-12-29 user: 0.01, one CONTROL_PERIOD_S; less moves in steps.
    COMMAND_MINIMUM_TIME_S = 0.01
    # How far the target may lead the actual hand along the input direction. Beyond it, input in that direction stops accumulating.
    # 2026-12-17 user: "call it target_step_limit", "reduce to 3 cm", "merge" (position and impedance share it). It bounds target-actual distance, not per-cycle change.
    # Lead needed at full push ≈ delay × max speed (position ~10 mm, impedance ~20 mm). 1 cm cut position full-push speed by 6% (simulator).
    TARGET_STEP_LIMIT_M = 0.03
    TARGET_STEP_LIMIT_RAD = 0.35
    # A reversed input (after the curve) smaller than this is not treated as a reversal: the cap springs back past center on release.
    # Bounces in 461 logs peaked at 0.14 (translation) and 0.08 (rotation); one on the real robot (12/18) made the target jump 17 mm.
    REVERSAL_MIN_INPUT = 0.15
    ARM_2_INWARD_LIMIT_RAD = 1.571  # how far upper-arm rotation (arm_2) may turn toward the body. Right arm upper, left arm lower (negated)
    COLLISION_QUERY_COUNT = 5
    READY_NEAR_LINK_M = 0.01  # ready pose check: warn if links are closer than this
    READY_NEAR_LIMIT_RAD = np.radians(5.0)  # ready pose check: warn if closer than this to a limit
    READY_MIN_AXIS_ANGLE_RAD = 0.52  # ready pose check: warn if the angle between axes that align at a singularity is below this (~30°)
    # Ready pose check: near a singularity if the smallest Jacobian singular value is below this (0.027 at elbow -29°, 0.172 at the default ready pose)
    READY_MIN_SIGMA = 0.05

    def __init__(self, address, model, impedance, use_gripper, say=print, gripper_user=None):
        """gripper_user: drive the gripper through gripper_server.py on the UPC, over SSH as this user to the address host."""
        self.address = address
        self.model = model
        self.impedance = impedance
        self.use_gripper = use_gripper
        self.gripper_user = gripper_user
        self.say = say
        self._robot = None
        self._model = None
        self._stream = None
        self._gripper = None
        self._gripper_closed = None
        self.arms = None  # arm -> IkSolver
        self.q = None
        self._state = None  # last robot state, for the run log
        self.last_cycle = None  # for the monitor and run log: values sent and read this cycle

    def connect(self):
        # The model comes from --model as given. 2026-12-17 user: "no auto detection".
        self._robot = rby.create_robot(self.address, self.model)

        if not self._robot.connect():
            raise ConnectionError(f"Could not connect to the robot: {self.address}")

        self._setup_model()

        if self.impedance:
            self._say_acceleration_limit()

        self._check_ready_pose()
        self.say("No collision checking: arms may hit each other or the torso.")
        # Normal mode checks joint ranges; i (reinitialize) switches to unlimited when a joint stopped outside them.
        self._power_on(unlimited=False)

        if self.use_gripper:
            self.say("Gripper homing (the fingers move end to end)")
            self._ensure_tool_flange_12v()
            self._gripper = self._make_gripper()
            self._gripper.connect()

        self.return_to_ready()

    def _make_gripper(self):
        if self.gripper_user is None:
            return Gripper()

        host = self.address.rpartition(":")[0]
        self.say(f"Gripper through gripper_server.py on the UPC: SSH {self.gripper_user}@{host} port {Gripper.SSH_PORT}")
        return BackgroundGripper(Gripper(rpc_ip=host, user=self.gripper_user), self.say)

    def _setup_model(self):
        """Build the model used for computation from a URDF with narrowed joint limits. The robot's own model and limits are unchanged."""
        self._model = self._robot.model()
        urdf = self.narrow_joint_limits(
            self._robot.get_robot_model(),
            # The elbow (arm_3) keeps its URDF limits: the singular stop halts at -25..-29° before the old -10° upper limit (simulator 12/17).
            # 2026-12-17 user: "remove the elbow limit". It was narrowed to -10° because at -1° the straight arm got stuck and couldn't back out.
            {
                "right_arm_2": (None, self.ARM_2_INWARD_LIMIT_RAD),
                "left_arm_2": (-self.ARM_2_INWARD_LIMIT_RAD, None),
            },
        )
        dynamics = type(self._robot.get_dynamics())(rby.dynamics.load_robot_from_urdf_data(urdf, "base"))
        self._dynamics = dynamics
        # Whole-body state for joint limits and the ready pose collision check; each IkSolver keeps its own arm's kinematics.
        links = ["base", *(f"ee_{side}" for side in SIDES), *(f"link_{side}_{link}" for side in SIDES for link in IkSolver.SWIVEL_LINKS)]
        self._body = dynamics.make_state(links, self._model.robot_joint_names)
        self._lower = np.asarray(dynamics.get_limit_q_lower(self._body))
        self._upper = np.asarray(dynamics.get_limit_q_upper(self._body))
        velocity = np.asarray(dynamics.get_limit_qdot_upper(self._body))
        self._arm_idx = {side: getattr(self._model, f"{side}_arm_idx") for side in SIDES}
        self.arms = {
            side: IkSolver(side, dynamics, self._model, (self._lower[idx], self._upper[idx]), velocity[idx], self.impedance, self.say)
            for side, idx in self._arm_idx.items()
        }
        acceleration = np.asarray(dynamics.get_limit_qddot_upper(self._body))
        self._urdf_acceleration = {side: acceleration[idx] for side, idx in self._arm_idx.items()}
        # The SDK takes all 7 joints, so a j6 setting goes out with the URDF values of the others. None sends nothing (the robot uses URDF).
        self.acceleration_limit = {
            side: None if arm_j6_acceleration_limit(side) is None else np.append(urdf[:6], arm_j6_acceleration_limit(side))
            for side, urdf in self._urdf_acceleration.items()
        }

    def _say_acceleration_limit(self):
        for side, limit in self.acceleration_limit.items():
            source, shown = ("j6 from settings", limit) if limit is not None else ("robot URDF", self._urdf_acceleration[side])
            self.say(f"{side} arm impedance acceleration limit [rad/s²] ({source}): {np.round(shown, 2).tolist()}")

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
            q[self._arm_idx[side]] = np.deg2rad(READY_POSE_DEG[f"{side}_arm"])

        self._body.set_q(q)
        self._dynamics.compute_forward_kinematics(self._body)
        joints = [(f"torso_{n}", j) for n, j in enumerate(self._model.torso_idx)]
        joints += [(f"{side} arm arm_{n}", j) for side in SIDES for n, j in enumerate(self._arm_idx[side])]
        invalid, risky = [], []

        for name, j in joints:
            margin = min(self._upper[j] - q[j], q[j] - self._lower[j])

            if margin < 0.0:
                limits = f"[{np.degrees(self._lower[j]):.0f}°, {np.degrees(self._upper[j]):.0f}°]"
                invalid.append(f"{name} {np.degrees(q[j]):.0f}° is outside the limits {limits}")
            elif margin < self.READY_NEAR_LIMIT_RAD and not name.startswith("torso"):
                risky.append(f"{name} {np.degrees(q[j]):.0f}° is {np.degrees(margin):.0f}° from its limit")

        for side, arm in self.arms.items():
            arm.set_q(q)
            jacobian = arm.jacobian()
            sigma_min = np.linalg.svd(jacobian, compute_uv=False)[-1]

            for (a, _, b), angle in zip(IkSolver.SINGULAR_PAIRS, IkSolver.axis_pair_angles(jacobian[3:])):
                if angle < self.READY_MIN_AXIS_ANGLE_RAD:
                    risky.append(f"{side} arm axes {a}-{b} are {np.degrees(angle):.0f}° apart, near a singularity")

            if sigma_min < self.READY_MIN_SIGMA:
                risky.append(f"{side} arm smallest Jacobian singular value {sigma_min:.3f}, near a singularity")

        for pair in self._dynamics.detect_collisions_or_nearest_links(self._body, self.COLLISION_QUERY_COUNT):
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
            name = f"{side} arm"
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
            arm.start(self.q[self._arm_idx[side]], arm.tcp_at(self.q))

        self._pushing = {side: False for side in SIDES}
        self._last_twist = {side: np.zeros(6) for side in SIDES}

    def _move_to_ready(self):
        """Joint-position move to the ready pose, waiting until done. Ctrl+C cancels the move."""
        def joint(name):
            return (
                rby.JointPositionCommandBuilder()
                .set_position(np.deg2rad(READY_POSE_DEG[name]))
                .set_minimum_time(self.READY_MINIMUM_TIME_S)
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
        self._state = self._robot.get_state()
        self.q = np.asarray(self._state.position, dtype=float)

    def step(self, twists, gripper_closed, dt):
        """Move the hand targets by twists (arm -> base-frame input -1..1) over dt [s] and send one joint command.

        Returns None, or the reason when the robot ended control by itself (e.g. joint state fault; reinitialize() can restart it).
        """
        actuals = self.update_targets(twists, dt)

        if self._stream.is_done():
            return self._stop_reason()

        self.solve(dt)

        try:
            self._stream.send_command(self._build_command())
        except RuntimeError:
            return self._stop_reason()

        if self._gripper is not None and gripper_closed != self._gripper_closed:
            self._gripper.set_closed(gripper_closed)

        self._gripper_closed = dict(gripper_closed)
        self.record_cycle(twists, actuals)
        return None

    def update_targets(self, twists, dt):
        """Read the robot state and move the hand targets by input. Returns the measured TCP poses (arm -> 4x4)."""
        self._read_state()
        actuals = {side: arm.tcp_at(self.q) for side, arm in self.arms.items()}
        limit = (self.TARGET_STEP_LIMIT_M, self.TARGET_STEP_LIMIT_RAD)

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
                        if np.linalg.norm(twist[part]) >= self.REVERSAL_MIN_INPUT:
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
        for arm in self.arms.values():
            arm.step(self.q, dt)

    def record_cycle(self, twists, actuals):
        """Keep this cycle's values for the monitor and run log."""
        state = self._state
        self.last_cycle = {
            side: {
                "input": twists[side],
                "target": arm.target,
                "command": arm.command_pose,
                "actual": actuals[side],
                "q": self.q[idx],
                "q_command": arm.command,
                "q_sent": arm.sent,
                "lead": arm.lead,
                "ik": arm.trace,
                "engaged": arm.engaged_limiters(),
                # Position mode: q_reference is the robot's interpolated reference (splits the lag). Impedance: it follows q (simulator 12/21); see torques.
                "q_reference": np.asarray(state.target_position, dtype=float)[idx],
                "torque": np.asarray(state.torque, dtype=float)[idx],
                "torque_feedforward": np.asarray(state.target_feedforward_torque, dtype=float)[idx],
                "torque_gravity": np.asarray(state.gravity, dtype=float)[idx],
            }
            for side, arm in self.arms.items()
            for idx in [self._arm_idx[side]]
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
            builder.set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(self.STREAM_HOLD_TIME_S))
            builder.set_minimum_time(self.COMMAND_MINIMUM_TIME_S)
            builder.set_position(arm.sent)

            if self.impedance:
                builder.set_stiffness(arm_stiffness(side))
                builder.set_torque_limit(ARM_TORQUE_LIMIT)
                builder.set_damping_ratio(ARM_DAMPING_RATIO)

                if self.acceleration_limit[side] is not None:
                    builder.set_acceleration_limit(self.acceleration_limit[side])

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


class Monitor:
    """Draws state to the terminal at DRAW_HZ, collects key presses, and optionally writes the run log.

    Without a terminal it only prints log lines. With log_dir, every update() also writes one CSV row (see _write_row).
    """

    DRAW_HZ = 20.0
    LOG_LINES = 8
    TWIST_KEYS = ("x", "y", "z", "rx", "ry", "rz")
    ENGAGED_HOLD_S = 0.5  # keep an engaged limiter visible this long (so one engaged cycle still shows)
    FLUSH_EVERY = 100  # run log rows between flushes
    RED, YELLOW, GREEN, DIM, BOLD, RESET = "\033[1;31m", "\033[33m", "\033[32m", "\033[2m", "\033[1m", "\033[0m"

    def __init__(self, title, log_dir=None, settings=None):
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
        self.log_path = None
        self._log_file = None

        if log_dir is not None:
            self._open_log(log_dir, settings)

    def say(self, text):
        """One log line: into the log area while drawing, printed directly otherwise, and into the run log's events column."""
        line = f"{time.strftime('%H:%M:%S')} {text}"
        self._texts.append(line)

        if self._log_file is not None:
            self._log_events.append(text)

        if not self._running:
            print(line, flush=True)

    def update(self, cycle, mouse, period_s):
        self._cycle, self._mouse = cycle, mouse
        self._periods.append(period_s)
        now = time.monotonic()

        for side in SIDES:
            for name in cycle[side]["engaged"]:
                self._engaged_at[side][name] = now

        if self._log_file is not None:
            self._write_row(mouse, cycle)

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
        """Restore the terminal, print the collected log to the normal screen, and close the run log."""
        was_running, self._running = self._running, False

        if was_running:
            self._threads[-1].join(timeout=1.0)
            sys.stdout.write("\033[?7h\033[?25h\033[?1049l")
            print("\n".join(self._texts), flush=True)

        if self._terminal is not None:
            import termios

            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._terminal)
            self._terminal = None

        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None
            print(f"Run log: {self.log_path}", flush=True)

    def _open_log(self, directory, settings):
        """Run log: logs/teleop_<time>.csv, one row per control cycle, and the settings used in the _settings.yaml of the same name.

        Positions base frame [m], orientations rotation vectors [rad], joints [deg], torques [Nm].
        command is the commanded pose at the start of that cycle's IK (the last sent command). ik_bounds lists joints at a bound as "joint+/-cause"
        (cause 0-6 joint limit). ik_singular_ratio is the needed joint speed ratio, ik_singular_stop the number of singular stop
        conditions, ik_singular_shrink the motion fraction kept after the actual singular value check (1 = not shrunk).
        sent_q is the joint angles actually sent; lead is the hand motion sent ahead by velocity compensation (off: sent_q = cmd_q, lead = 0).
        ref_q is the robot's joint reference (position mode: after its interpolation); torque, ff_torque and gravity are the measured, feedforward and gravity torques.
        """
        directory.mkdir(parents=True, exist_ok=True)
        self.log_path = directory / f"teleop_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        # JSON is also valid YAML.
        self.log_path.with_name(f"{self.log_path.stem}_settings.yaml").write_text(
            json.dumps(settings, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        self._log_file = open(self.log_path, "w", newline="", encoding="utf-8")
        self._log_writer = csv.writer(self._log_file)
        header = ["time_s"]

        for side in SIDES:
            header += [f"{side}_raw_{key}" for key in SpaceMouse.AXES] + [f"{side}_raw_fresh"]
            header += [f"{side}_{name}_{key}" for name in ("input", "target", "command", "actual") for key in self.TWIST_KEYS]
            header += [f"{side}_q{index}_deg" for index in range(7)] + [f"{side}_lock", f"{side}_gripper_closed"]

        for side in SIDES:
            header += [f"{side}_cmd_q{index}_deg" for index in range(7)] + [f"{side}_ik_step{index}_dps" for index in range(7)]
            header += [f"{side}_ik_{key}" for key in (
                "singular_ratio", "singular_stop", "singular_shrink", "speed_ratio", "solve_ms", "bounds",
            )]
            header += [f"{side}_sent_q{index}_deg" for index in range(7)] + [f"{side}_lead_{key}" for key in self.TWIST_KEYS]
            header += [f"{side}_elbow_swivel_deg", f"{side}_elbow_side"]

        for side in SIDES:
            header += [f"{side}_ref_q{index}_deg" for index in range(7)]
            header += [f"{side}_{name}{index}_nm" for name in ("torque", "ff_torque", "gravity") for index in range(7)]

        self._log_writer.writerow(header + ["events"])
        self._log_start = time.perf_counter()
        self._log_rows = 0
        self._log_events = []

    @staticmethod
    def _pose_values(pose):
        return [*pose[:3, 3], *Rotation.from_matrix(pose[:3, :3]).as_rotvec()]

    def _write_row(self, mouse, cycle):
        events, self._log_events = self._log_events, []
        row = [f"{time.perf_counter() - self._log_start:.4f}"]

        for side in SIDES:
            arm = cycle[side]
            row += [f"{v:.4f}" for v in mouse.raw_axes[side]] + [int(mouse.raw_fresh[side])]
            row += [f"{v:.4f}" for v in arm["input"]]
            row += [f"{v:.5f}" for name in ("target", "command", "actual") for v in self._pose_values(arm[name])]
            row += [f"{v:.2f}" for v in np.rad2deg(arm["q"])] + [mouse.locks[side], int(mouse.gripper_closed[side])]

        for side in SIDES:
            ik = cycle[side]["ik"]
            row += [f"{v:.3f}" for v in np.rad2deg(cycle[side]["q_command"])] + [f"{v:.2f}" for v in np.rad2deg(ik["solved"])]
            row += [f"{ik['singular_ratio']:.3f}", ik["singular_stop"], f"{ik['singular_shrink']:.2f}", f"{ik['speed_ratio']:.3f}",
                    f"{ik['solve_ms']:.3f}",
                    " ".join(f"{j}{sign}{cause}" for j, sign, cause in ik["bounds"])]
            row += [f"{v:.3f}" for v in np.rad2deg(cycle[side]["q_sent"])] + [f"{v:.5f}" for v in cycle[side]["lead"]]
            swivel = ik["elbow_swivel"]
            row += ["" if swivel is None else f"{np.degrees(swivel):.1f}", ik["elbow_side"]]

        for side in SIDES:
            arm = cycle[side]
            row += [f"{v:.3f}" for v in np.rad2deg(arm["q_reference"])]
            row += [f"{v:.2f}" for name in ("torque", "torque_feedforward", "torque_gravity") for v in arm[name]]

        self._log_writer.writerow(row + [" | ".join(repr(text) for text in events)])
        self._log_rows += 1

        if self._log_rows % self.FLUSH_EVERY == 0:
            self._log_file.flush()

    def _read_keys(self):
        while self._terminal is not None:
            if select.select([sys.stdin], [], [], 0.1)[0]:
                self._keys.append(sys.stdin.read(1).lower())

    def _draw_loop(self):
        while self._running:
            rows = shutil.get_terminal_size().lines
            sys.stdout.write("\033[H" + "".join(f"{line}\033[K\n" for line in self.lines()[:rows - 1]) + "\033[J")
            sys.stdout.flush()
            time.sleep(1.0 / self.DRAW_HZ)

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

        lines += ["", "Keys: r ready pose  i reinitialize  Ctrl+C quit | Mouse: left button cycles lock, both buttons toggle gripper", "-" * 100]
        return lines + list(self._texts)[-self.LOG_LINES:]

    def _arm_lines(self, side, arm):
        def row(name, values):
            return f"  {self._label(name, 20)}" + "".join(f"{v:8.1f}" for v in values)

        command, actual = np.degrees(arm["q_command"]), np.degrees(arm["q"])
        pairs = np.degrees(arm["ik"]["pair_angles"])
        gap = IkSolver.pose_error(arm["command"], arm["actual"], np.inf, np.inf)
        lead = IkSolver.pose_error(arm["target"], arm["actual"], np.inf, np.inf)
        position = 1000 * arm["actual"][:3, 3]
        engaged = [name for name, at in list(self._engaged_at[side].items()) if time.monotonic() - at < self.ENGAGED_HOLD_S]
        engaged_text = ", ".join(name for name in IkSolver.LIMITER_NAMES if name in engaged) or "none"
        mouse = self._mouse
        reach = arm["lead"]
        return [
            "",
            f"{self.BOLD}[{side} arm]{self.RESET} lock: {mouse.LOCK_NAMES[mouse.locks[side]]}"
            f" | gripper: {'closed' if mouse.gripper_closed[side] else 'open'}"
            f" | velocity comp {1000 * np.linalg.norm(reach[:3]):5.1f} mm {np.degrees(np.linalg.norm(reach[3:])):4.1f}°"
            f" | slowed by: {self.YELLOW if engaged else ''}{engaged_text}{self.RESET}",
            "  " + self._label("input (-1..1)", 20) + "".join(f"  {k:>2}{v:+5.2f}" for k, v in zip(self.TWIST_KEYS, arm["input"])),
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
        boundary = IkSolver.SINGULAR_STOP_SPEED_RATIO
        color = self.RED if ik["singular_stop"] or ik["singular_shrink"] < 1.0 else self.YELLOW if ratio > 0.8 * boundary else ""
        text = f"{color}needed joint speed {min(ratio, 99.9):4.2f}x{self.RESET}"
        return text + f" (stop at {boundary:.2f}x)"

    def _elbow_text(self, ik):
        """Elbow swivel (0° up, ±180° down): yellow while ELBOW_SIDE holds it, red if the hand prevents it."""
        if ELBOW_SIDE is None:
            return ""

        angle = "  -" if ik["elbow_swivel"] is None else f"{np.degrees(ik['elbow_swivel']):4.0f}"
        color = (self.RESET, self.YELLOW, self.RED)[ik["elbow_side"]]
        return f"   {color}elbow swivel {angle}°{self.RESET}"


def check_settings():
    """Reject invalid user settings before the robot moves."""
    positive = ("LINEAR_VELOCITY", "ANGULAR_VELOCITY")
    not_negative = ("MOUSE_FILTER_S", "IMPEDANCE_LINEAR_LEAD_S", "IMPEDANCE_ANGULAR_LEAD_S")
    errors = [f"{name} must be greater than 0" for name in positive if not globals()[name] > 0.0]
    errors += [f"{name} must be 0 or greater" for name in not_negative if not globals()[name] >= 0.0]

    if ELBOW_SIDE not in (None, "down", "up"):
        errors.append('ELBOW_SIDE must be "down", "up" or None')

    if not 0 <= MAX_GRIPPER_OPEN <= 1000:
        errors.append("MAX_GRIPPER_OPEN must be 0-1000")

    for name in ("LEFT_ARM_J6_ACCELERATION_LIMIT", "RIGHT_ARM_J6_ACCELERATION_LIMIT"):
        if globals()[name] is not None and not globals()[name] > 0.0:
            errors.append(f"{name} must be None or greater than 0")

    if errors:
        raise ValueError("Invalid settings: " + "; ".join(errors))


def arm_stiffness(side):
    return RIGHT_ARM_STIFFNESS if side == "right" else LEFT_ARM_STIFFNESS


def arm_j6_acceleration_limit(side):
    return RIGHT_ARM_J6_ACCELERATION_LIMIT if side == "right" else LEFT_ARM_J6_ACCELERATION_LIMIT


def settings_snapshot(address, model, mode, use_gripper):
    """Settings of this run for the run log: user settings, then each class's fixed values as class.name, all lowercase."""
    simple = (bool, int, float, str, list, tuple, dict, type(None))
    values = {name.lower(): value for name, value in globals().items() if name.isupper() and isinstance(value, simple)}

    for owner in (SpaceMouse, IkSolver, Robot):
        values.update({f"{owner.__name__}.{name}".lower(): value for name, value in vars(owner).items() if name.isupper() and isinstance(value, simple)})

    return {**values, "robot_address": address, "robot_model": model, "impedance_enabled": mode == "impedance", "use_gripper": use_gripper}


def control_loop(robot, mouse, monitor):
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
        stop_reason = robot.step(twists, mouse.gripper_closed, min(period, MAX_DT_S))

        if stop_reason is not None:
            stopped = True
            monitor.say(f"{stop_reason} Press i to reinitialize.")
            monitor.stage = "stopped (press i to reinitialize)"
            continue

        monitor.update(robot.last_cycle, mouse, period)
        next_time += CONTROL_PERIOD_S
        delay = next_time - time.perf_counter()

        if delay > 0:
            time.sleep(delay)
        else:
            next_time = time.perf_counter()


def main(address, model, mode, use_gripper, log, gripper_user=None):
    check_settings()
    gripper = " | no gripper" if not use_gripper else "" if gripper_user is None else f" | gripper via UPC ({gripper_user})"
    title = f"{'impedance' if mode == 'impedance' else 'position'} control | {address}{gripper}"
    snapshot = {**settings_snapshot(address, model, mode, use_gripper), "gripper_user": gripper_user}
    monitor = Monitor(title, LOG_DIR, snapshot) if log else Monitor(title)
    mouse = SpaceMouse(monitor.say)
    robot = Robot(address, model, mode == "impedance", use_gripper, monitor.say, gripper_user)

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
        control_loop(robot, mouse, monitor)
    except KeyboardInterrupt:
        print("\nExiting.", flush=True)
    finally:
        try:
            robot.disconnect()
        finally:
            monitor.stop()
            mouse.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--address", required=True, help="robot address (simulator 127.0.0.1:50051, real robot e.g. 192.168.30.1:50051)")
    parser.add_argument("--model", choices=("a", "m"), required=True, help="robot model (m for the simulator); not read from the robot, so give the right one")
    parser.add_argument("--mode", choices=("position", "impedance"), default="position", help="joint position / joint impedance (default position)")
    parser.add_argument("--no_gripper", action="store_true", help="run without the gripper (simulator, robots without a gripper)")
    # 2026-12-22 user: --address and the RPC IP are the same, so only the SSH user is added; "nvidia" for now.
    parser.add_argument(
        "--gripper_user", nargs="?", const="nvidia", default=None,
        help="drive the gripper through gripper_server.py on the UPC, over SSH as this user (nvidia if no value) to the --address host, port 2222",
    )
    parser.add_argument("--log", action="store_true", help="write a run log (CSV) to logs/")
    args = parser.parse_args()

    if args.no_gripper and args.gripper_user is not None:
        parser.error("--gripper_user drives the gripper; it cannot be combined with --no_gripper")

    try:
        main(args.address, args.model, args.mode, not args.no_gripper, args.log, args.gripper_user)
    except (ConnectionError, RuntimeError, ValueError) as error:
        sys.exit(f"Error: {error}")
