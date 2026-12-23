"""RB-Y1 follower that can add the wrist force/torque sensors to the observation. Everything else is lerobot_robot_rby1.Rby1."""

from dataclasses import dataclass, field

import numpy as np

from lerobot.robots.config import RobotConfig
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
    # Add <side>_ft.force_x..z [N] and <side>_ft.torque_x..z [Nm] of the enabled arms to the observation.
    # 2026-12-22 user: "turn it on by default" (a recording without FT happened). Without a sensor (simulator) pass use_ft_sensor=false.
    use_ft_sensor: bool = True


class Rby1FT(Rby1):
    config_class = Rby1FTConfig
    name = "rby1_ft"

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

        if not self._config.use_ft_sensor:
            return

        # The simulator has no FT sensor and reports uninitialized values (~1e233) that turn into inf in the float32 dataset.
        values = self._read_ft()
        bad = [key for key, value in values.items() if not abs(value) <= FLOAT32_MAX]

        if bad:
            self.disconnect()
            raise RuntimeError(
                f"Force/torque values do not fit a float32 dataset ({', '.join(bad)}). Is there an FT sensor? Otherwise use use_ft_sensor=false."
            )

    def get_observation(self) -> dict:
        obs = super().get_observation()

        if self._config.use_ft_sensor:
            obs.update(self._read_ft())

        return obs

    def _read_ft(self) -> dict[str, float]:
        state = self._robot.get_state()
        values = {}

        for key in self._ft_sensor_ft:
            side, name = key.split("_ft.")
            quantity, axis = name.split("_")
            values[key] = float(getattr(getattr(state, f"ft_sensor_{side}"), quantity)[FT_AXES.index(axis)])

        return values
