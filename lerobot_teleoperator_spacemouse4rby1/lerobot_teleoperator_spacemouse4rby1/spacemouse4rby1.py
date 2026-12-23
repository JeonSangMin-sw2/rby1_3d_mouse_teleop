"""LeRobot teleoperator: two SpaceMice drive both RB-Y1 arms through the standalone example's IK and filters.

A 100 Hz background thread reads the mice, moves the hand targets and solves IK, like the standalone example.
get_action() returns the latest joint positions (and gripper open/closed) at the recording rate, and the follower
lerobot_robot_rby1.Rby1 (action_mode="joint") executes them. The robot connection here is read-only: it reads the
measured pose that bounds how far the hand target may lead. Power, ready pose and commands belong to the follower.
"""

import logging
import threading
import time

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from lerobot_robot_rby1.constants import LEFT_ARM_NAMES, POS_SUFFIX, RIGHT_ARM_NAMES

from . import rby1_3d_mouse_teleop as core
from .config_spacemouse4rby1 import SpaceMouse4Rby1Config

logger = logging.getLogger(__name__)
ARM_NAMES = {"right": RIGHT_ARM_NAMES, "left": LEFT_ARM_NAMES}


class ArmTracker(core.Robot):
    """Read-only robot connection that turns mouse input into joint positions. Never powers, moves or commands the robot."""

    def connect(self):
        self._robot = core.rby.create_robot(self.address, self.model)

        if not self._robot.connect():
            raise ConnectionError(f"Could not connect to the robot: {self.address}")

        self._setup_model()

    def track(self, twists, dt):
        """One control cycle without sending. Returns the joint positions to command (arm -> 7 angles [rad])."""
        self.update_targets(twists, dt)
        self.solve(dt)
        return {side: arm.sent.copy() for side, arm in self.arms.items()}


class SpaceMouse4Rby1(Teleoperator):
    config_class = SpaceMouse4Rby1Config
    name = "spacemouse4rby1"

    def __init__(self, config: SpaceMouse4Rby1Config):
        super().__init__(config)
        self.config = config
        self._mouse = None
        self._arms = None
        self._thread = None
        self._running = False
        self._lock = threading.Lock()
        self._joints = None
        self._gripper_closed = None
        self._error = None

    @property
    def action_features(self) -> dict[str, type]:
        names = [f"{name}{POS_SUFFIX}" for side in core.SIDES for name in ARM_NAMES[side]]

        if self.config.use_gripper:
            names += [f"{side}_gripper_0{POS_SUFFIX}" for side in core.SIDES]

        return {name: float for name in names}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._arms is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        """The mouse directions are measured in every connect(), since they depend on where the mice sit."""

    def configure(self) -> None:
        pass

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} is already connected.")

        # The IK bounds its impedance lead by torque limit ÷ stiffness, so it must use the follower's gains.
        core.LEFT_ARM_STIFFNESS = list(self.config.joint_impedance_arm_stiffness)
        core.RIGHT_ARM_STIFFNESS = list(self.config.joint_impedance_arm_stiffness)
        core.ARM_TORQUE_LIMIT = list(self.config.joint_impedance_arm_torque_limit)
        core.ARM_DAMPING_RATIO = self.config.joint_impedance_damping_ratio
        core.check_settings()

        if core.LEFT_ARM_J6_ACCELERATION_LIMIT is not None or core.RIGHT_ARM_J6_ACCELERATION_LIMIT is not None:
            logger.warning(
                "LEFT/RIGHT_ARM_J6_ACCELERATION_LIMIT are ignored when recording: "
                "the follower sends URDF limits × --robot.joint_acceleration_limit_scale."
            )
        mouse = core.SpaceMouse(say=logger.info)
        arms = None
        mouse.connect()

        try:
            mouse.calibrate()
            arms = ArmTracker(self.config.robot_address, self.config.robot_model, self.config.use_joint_impedance, False, logger.info)
            arms.connect()
        except BaseException:
            if arms is not None:
                arms.disconnect()

            mouse.disconnect()
            raise

        self._mouse, self._arms = mouse, arms

    def get_action(self) -> dict[str, float]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        if self._thread is None:
            self._start_tracking()

        with self._lock:
            if self._error is not None:
                raise RuntimeError("SpaceMouse tracking stopped.") from self._error

            joints, closed = self._joints, dict(self._gripper_closed)

        action = {}

        for side in core.SIDES:
            for name, value in zip(ARM_NAMES[side], joints[side]):
                action[f"{name}{POS_SUFFIX}"] = float(value)

        if self.config.use_gripper:
            for side in core.SIDES:
                # Dataset convention of lerobot_robot_rby1: 1.0 open, 0.0 closed.
                action[f"{side}_gripper_0{POS_SUFFIX}"] = 0.0 if closed[side] else 1.0

        return action

    def send_feedback(self, feedback: dict) -> None:
        pass

    def _start_tracking(self):
        """Start from the measured pose. Runs on the first get_action because LeRobot connects the teleoperator before the follower moves to its ready pose."""
        self._arms.start_arms()
        self._joints = {side: arm.sent.copy() for side, arm in self._arms.arms.items()}
        self._gripper_closed = dict(self._mouse.gripper_closed)
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="spacemouse4rby1", daemon=True)
        self._thread.start()

    def _loop(self):
        last = None
        next_time = time.perf_counter()

        try:
            while self._running:
                twists = self._mouse.read()
                now = time.perf_counter()
                period = 0.0 if last is None else now - last
                last = now
                joints = self._arms.track(twists, min(period, core.MAX_DT_S))

                with self._lock:
                    self._joints, self._gripper_closed = joints, dict(self._mouse.gripper_closed)

                next_time += core.CONTROL_PERIOD_S
                delay = next_time - time.perf_counter()

                if delay > 0:
                    time.sleep(delay)
                else:
                    next_time = time.perf_counter()
        except Exception as exc:
            logger.exception("SpaceMouse tracking stopped")

            with self._lock:
                self._error = exc

    def disconnect(self) -> None:
        if not self.is_connected:
            return

        self._running = False

        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

        try:
            self._arms.disconnect()
        finally:
            self._mouse.disconnect()
            self._arms = self._mouse = None
