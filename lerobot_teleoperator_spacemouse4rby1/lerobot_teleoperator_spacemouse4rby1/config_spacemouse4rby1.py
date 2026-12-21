"""Configuration of the SpaceMouse teleoperator for RB-Y1."""

from dataclasses import MISSING, dataclass, field, fields

from lerobot.teleoperators.config import TeleoperatorConfig

from .rby1_ft import Rby1FTConfig


def robot_default(name):
    """Default of an Rby1FTConfig field (the rby1_ft follower), so changes to the follower defaults carry over here."""
    spec = next(item for item in fields(Rby1FTConfig) if item.name == name)
    return spec.default_factory() if spec.default is MISSING else spec.default


@TeleoperatorConfig.register_subclass("spacemouse4rby1")
@dataclass(kw_only=True)
class SpaceMouse4Rby1Config(TeleoperatorConfig):
    """Two SpaceMice drive both arms through this package's IK; the action is joint positions for Rby1 (action_mode="joint").

    The robot connection here is read-only (state for the hand targets). Power, ready pose and commands belong to the follower robot.
    Fields copied from Rby1FTConfig must match the follower's values; pass the same overrides to both.
    With --robot.type=rby1 (rby1-lerobot defaults: impedance off, other gains) pass the follower's values here explicitly.
    """

    robot_address: str = field(default_factory=lambda: robot_default("address"))
    # "a" or "m". Required and never detected, like the standalone example.
    robot_model: str
    use_gripper: bool = field(default_factory=lambda: robot_default("use_gripper"))
    use_joint_impedance: bool = field(default_factory=lambda: robot_default("use_joint_impedance"))
    joint_impedance_arm_stiffness: list[float] = field(default_factory=lambda: robot_default("joint_impedance_arm_stiffness"))
    joint_impedance_arm_torque_limit: list[float] = field(default_factory=lambda: robot_default("joint_impedance_arm_torque_limit"))
    joint_impedance_damping_ratio: float = field(default_factory=lambda: robot_default("joint_impedance_damping_ratio"))

    def __post_init__(self):
        if self.robot_model not in ("a", "m"):
            raise ValueError(f'robot_model must be "a" or "m", got {self.robot_model!r}.')
