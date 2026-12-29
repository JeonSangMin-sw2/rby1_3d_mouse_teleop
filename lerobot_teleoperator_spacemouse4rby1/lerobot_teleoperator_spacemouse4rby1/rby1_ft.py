"""RB-Y1 follower that can add the wrist force/torque sensors to the observation. Everything else is lerobot_robot_rby1.Rby1."""

from dataclasses import dataclass, field, replace

import numpy as np

from lerobot.robots.config import RobotConfig
from lerobot_robot_rby1.action_period import ActionPeriodEstimator
from lerobot_robot_rby1.config_rby1 import Rby1Config
from lerobot_robot_rby1.rby1 import Rby1

from . import rby1_3d_mouse_teleop as core

FT_AXES = ("x", "y", "z")
FLOAT32_MAX = float(np.finfo(np.float32).max)


def shared_arm_stiffness() -> list[float]:
    # rby1-lerobot takes one stiffness list for both arms, so per-arm values cannot be recorded as set.
    if list(core.LEFT_ARM_STIFFNESS) != list(core.RIGHT_ARM_STIFFNESS):
        raise ValueError(
            "rby1_ft uses one arm stiffness for both arms (rby1-lerobot), but LEFT_ARM_STIFFNESS and RIGHT_ARM_STIFFNESS "
            "in rby1_3d_mouse_teleop.py differ. Make them equal."
        )

    return list(core.LEFT_ARM_STIFFNESS)


@RobotConfig.register_subclass("rby1_ft")
@dataclass
class Rby1FTConfig(Rby1Config):
    # Joint impedance on by default with the standalone teleop's gains (one source), so a short command matches the standalone run.
    # 2026-12-21 user: "impedance default on". CLI flags still override; the teleop config reads these defaults too.
    use_joint_impedance: bool = True
    joint_impedance_arm_stiffness: list[float] = field(default_factory=lambda: shared_arm_stiffness())
    joint_impedance_arm_torque_limit: list[float] = field(default_factory=lambda: list(core.ARM_TORQUE_LIMIT))
    joint_impedance_damping_ratio: float = core.ARM_DAMPING_RATIO
    # None follows the measured command period (--dataset.fps), as the standalone teleop uses one period. A number is sent as is.
    # 2026-12-29 user: "can't this be done with just the hz?". Shorter than the period moves in steps, longer only lags.
    joint_min_time: float | None = None
    # URDF limits as in the standalone teleop (rby1-lerobot default: 30). j6 comes from LEFT/RIGHT_ARM_J6_ACCELERATION_LIMIT.
    joint_acceleration_limit_scale: float = 1.0
    # Add <side>_ft.force_x..z [N] and <side>_ft.torque_x..z [Nm] of the enabled arms to the observation.
    # 2026-12-22 user: "turn it on by default" (a recording without FT happened). Without a sensor (simulator) pass use_ft_sensor=false.
    use_ft_sensor: bool = True


class Rby1FT(Rby1):
    config_class = Rby1FTConfig
    name = "rby1_ft"
    INITIAL_PERIOD_S = 1 / 30  # until the command period is measured; the startup ramp hides it
    MIN_TIME_MARGIN = 1.02  # so a slightly late command does not find the arm already stopped

    def __init__(self, config: Rby1FTConfig) -> None:
        self._auto_min_time = config.joint_min_time is None

        if self._auto_min_time:
            # Rby1 needs a number. Use a copy so the caller's config still says None.
            config = replace(config, joint_min_time=self.INITIAL_PERIOD_S * self.MIN_TIME_MARGIN)

        super().__init__(config)
        self._command_period = ActionPeriodEstimator(self.INITIAL_PERIOD_S)

    @property
    def _ft_sensor_ft(self) -> dict[str, type]:
        if not self._config.use_ft_sensor:
            return {}

        sides = [side for side, on in (("right", self._config.use_right_arm), ("left", self._config.use_left_arm)) if on]
        return {f"{side}_ft.{quantity}_{axis}": float for side in sides for quantity in ("force", "torque") for axis in FT_AXES}

    @property
    def observation_features(self) -> dict:
        return {**super().observation_features, **self._ft_sensor_ft}

    def connect(self, calibrate: bool = True) -> None:
        super().connect(calibrate)
        self._command_period.reset()

        if self._config.use_joint_impedance:
            self._apply_j6_acceleration_limit()

        if not self._config.use_ft_sensor:
            return

        # The simulator has no FT sensor and reports uninitialized values (~1e233) that turn into inf in the float32 dataset.
        values = self._read_ft(self._robot.get_state())
        bad = [key for key, value in values.items() if not abs(value) <= FLOAT32_MAX]

        if bad:
            self.disconnect()
            raise RuntimeError(
                f"Force/torque values do not fit a float32 dataset ({', '.join(bad)}). Is there an FT sensor? Otherwise use use_ft_sensor=false."
            )

    def _apply_j6_acceleration_limit(self) -> None:
        for side in core.SIDES:
            limit = core.arm_j6_acceleration_limit(side)

            if limit is not None:
                # Rby1 multiplies every limit by the scale when sending, so divide it out to send exactly this value.
                self._max_qddot[getattr(self._model, f"{side}_arm_idx")[-1]] = limit / self._config.joint_acceleration_limit_scale

    def _ramp_minimum_time(self, now: float) -> float:
        # Rby1 calls this once per joint command, so the calls are the command period.
        if self._auto_min_time:
            self._config.joint_min_time = self._command_period.update(now) * self.MIN_TIME_MARGIN

        return super()._ramp_minimum_time(now)

    def _read_ee_observation(self, obs: dict, state) -> None:
        # Rby1.get_observation passes its one robot state here before waiting for gripper and cameras, so FT and joints share a sample.
        super()._read_ee_observation(obs, state)
        obs.update(self._read_ft(state))

    def _read_ft(self, state) -> dict[str, float]:
        values = {}

        for key in self._ft_sensor_ft:
            side, name = key.split("_ft.")
            quantity, axis = name.split("_")
            values[key] = float(getattr(getattr(state, f"ft_sensor_{side}"), quantity)[FT_AXES.index(axis)])

        return values
