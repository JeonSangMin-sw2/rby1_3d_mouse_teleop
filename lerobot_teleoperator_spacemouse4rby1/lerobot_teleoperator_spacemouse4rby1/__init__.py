"""SpaceMouse teleoperator for RB-Y1 and an Rby1 follower with optional force/torque observation.

Importing the package registers the teleoperator "spacemouse4rby1" and the robot "rby1_ft"; LeRobot imports it on startup.
"""

from .config_spacemouse4rby1 import SpaceMouse4Rby1Config
from .rby1_ft import Rby1FT, Rby1FTConfig
from .spacemouse4rby1 import SpaceMouse4Rby1

__all__ = ["SpaceMouse4Rby1Config", "SpaceMouse4Rby1", "Rby1FTConfig", "Rby1FT"]
