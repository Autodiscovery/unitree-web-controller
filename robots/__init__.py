"""
Multi-robot registry & factory for Unitree G1, H2, H2-X, R1, and H1.
"""

from typing import Callable, Dict, Optional

from robots.base import BaseRobotController, Pose2D, RobotProfile
from robots.g1 import G1_PROFILE, G1RobotController
from robots.h1 import H1_PROFILE
from robots.h2 import H2_PROFILE, H2X_PROFILE, H2RobotController
from robots.r1 import R1_PROFILE, R1RobotController


SUPPORTED_ROBOTS = ("g1", "h2", "h2x", "r1", "h1")

PROFILES: Dict[str, RobotProfile] = {
    "g1": G1_PROFILE,
    "h2": H2_PROFILE,
    "h2x": H2X_PROFILE,
    "h2-x": H2X_PROFILE,
    "r1": R1_PROFILE,
    "h1": H1_PROFILE,
}


def normalize_robot_key(robot_type: str) -> str:
    key = (robot_type or "g1").strip().lower().replace("_", "-")
    if key == "h2-x":
        return "h2x"
    if key == "auto":
        return detect_robot_type()
    if key not in PROFILES:
        raise ValueError(
            f"Unknown robot type '{robot_type}'. Supported: {', '.join(SUPPORTED_ROBOTS)}, auto"
        )
    return key


def detect_robot_type() -> str:
    """
    Attempt lightweight robot type detection; defaults to 'g1'.
    Can be overridden via UNITREE_ROBOT_TYPE env var.
    """
    import os

    env_val = os.getenv("UNITREE_ROBOT_TYPE", "").strip().lower().replace("_", "-")
    if env_val in PROFILES:
        return "h2x" if env_val == "h2-x" else env_val
    return "g1"


def get_robot_profile(robot_type: str) -> RobotProfile:
    key = normalize_robot_key(robot_type)
    return PROFILES[key]


def create_robot_controller(
    robot_type: str,
    on_status_change: Optional[Callable[[Dict], None]] = None,
    estop_hook: Optional[Callable[[], None]] = None,
) -> Optional[BaseRobotController]:
    key = normalize_robot_key(robot_type)
    if key == "g1":
        return G1RobotController(on_status_change=on_status_change, estop_hook=estop_hook)
    if key == "h2":
        return H2RobotController(H2_PROFILE, on_status_change=on_status_change, estop_hook=estop_hook)
    if key == "h2x":
        return H2RobotController(H2X_PROFILE, on_status_change=on_status_change, estop_hook=estop_hook)
    if key == "r1":
        return R1RobotController(on_status_change=on_status_change, estop_hook=estop_hook)
    if key == "h1":
        return None
    raise ValueError(f"Unsupported robot type: {robot_type}")


__all__ = [
    "SUPPORTED_ROBOTS",
    "PROFILES",
    "Pose2D",
    "RobotProfile",
    "BaseRobotController",
    "get_robot_profile",
    "create_robot_controller",
    "normalize_robot_key",
]
