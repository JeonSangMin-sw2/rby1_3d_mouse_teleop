"""RB-Y1 follower that can add the wrist force/torque sensors to the observation. Everything else is lerobot_robot_rby1.Rby1."""

from dataclasses import dataclass

import numpy as np

from lerobot.robots.config import RobotConfig
from lerobot_robot_rby1.config_rby1 import Rby1Config
from lerobot_robot_rby1.rby1 import Rby1

FT_AXES = ("x", "y", "z")
FLOAT32_MAX = float(np.finfo(np.float32).max)


@RobotConfig.register_subclass("rby1_ft")
@dataclass
class Rby1FTConfig(Rby1Config):
    # Add <side>_ft.force_x..z [N] and <side>_ft.torque_x..z [Nm] of the enabled arms to the observation.
    use_ft_sensor: bool = False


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
