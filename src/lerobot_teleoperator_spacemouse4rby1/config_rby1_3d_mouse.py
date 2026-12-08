"""LeRobot teleoperator rby1_3d_mouse 설정. 동작 값은 settings.yaml을 쓴다(robot_address 제외)."""

from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("rby1_3d_mouse")
@dataclass(kw_only=True)
class Rby13DMouseConfig(TeleoperatorConfig):
    # 로봇 주소. --robot.address와 같은 값을 준다. 다르면 다른 로봇의 자세로 푼 관절 목표를 보내게 되어 기본값을 두지 않는다.
    address: str


@TeleoperatorConfig.register_subclass("rby1_3d_mouse_replay")
@dataclass(kw_only=True)
class Rby13DMouseReplayConfig(Rby13DMouseConfig):
    # 시뮬레이터 시험용: 마우스 대신 replay.SCENARIOS의 한 구간을 side 팔에 넣는다.
    scenario: str = "free_z"
    side: str = "right"
