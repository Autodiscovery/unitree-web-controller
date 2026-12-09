"""
Base abstractions for multi-robot support (Unitree G1, H2, H2-X, R1, H1).

Provides a unified RobotProfile + BaseRobotController contract shared by:
  - 3D Motor Temperature Dashboard (dashboard_3d.py)
  - Web Remote Control UI
  - Waypoint Following Navigation & Mission Runner (nav/)
  - On-Robot Offline Voice Controller (voice/)
"""

import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from threading import Lock
from typing import Callable, Dict, List, Optional, Tuple


@dataclass
class Pose2D:
    """2D robot pose in meters and radians (yaw in [-pi, pi])."""
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    timestamp: float = field(default_factory=time.time)
    source: str = "odom"

    def to_dict(self) -> Dict:
        return {
            "x": round(float(self.x), 4),
            "y": round(float(self.y), 4),
            "yaw": round(float(self.yaw), 4),
            "yaw_deg": round(math.degrees(float(self.yaw)), 1),
            "timestamp": self.timestamp,
            "source": self.source,
        }


@dataclass
class NavLimits:
    """Humanoid-safe navigation & motion primitive limits per robot model."""
    footprint_radius: float = 0.35       # meters
    safety_margin: float = 0.10          # meters added to footprint for planning
    critical_stop_dist: float = 0.45     # meters immediate stop threshold
    caution_dist: float = 1.20           # meters slowdown zone
    max_vx: float = 0.60                 # m/s forward
    max_vx_back: float = 0.25            # m/s backward
    max_vy: float = 0.20                 # m/s lateral
    max_omega: float = 0.60              # rad/s yaw rate
    max_acc_x: float = 0.50              # m/s^2
    max_acc_omega: float = 1.00          # rad/s^2
    step_length_m: float = 0.35          # meters per voice "step"
    obstacle_z_min: float = 0.15         # meters above ground
    obstacle_z_max: float = 1.85         # meters above ground


@dataclass
class RobotProfile:
    """Static configuration & capability metadata for a Unitree humanoid."""
    robot_type: str                      # "G1", "H2", "H2-X", "R1", "H1"
    cli_key: str                         # "g1", "h2", "h2x", "r1", "h1"
    display_name: str
    lowstate_family: str                 # "hg" (unitree_hg) or "go" (unitree_go)
    dof_count: int
    motor_names: Dict[int, str]
    motor_to_mesh: Dict[int, str]
    urdf_filename: str
    urdf_path: str
    template_name: str = "index_g1.html"
    default_port: int = 8081
    default_host: str = "0.0.0.0"
    walk_fsm_ids: Tuple[int, ...] = (500,)
    stand_fsm_ids: Tuple[int, ...] = (4,)
    fsm_names: Dict[int, str] = field(default_factory=dict)
    supports_g1_audio_multicast: bool = False
    supports_xr_teleop: bool = False
    lidar_type: str = "livox_mid360"     # "livox_mid360" or "unitree_l2"
    nav_limits: NavLimits = field(default_factory=NavLimits)

    def to_public_dict(self) -> Dict:
        return {
            "robot_type": self.robot_type,
            "cli_key": self.cli_key,
            "display_name": self.display_name,
            "dof_count": self.dof_count,
            "supports_g1_audio_multicast": self.supports_g1_audio_multicast,
            "supports_xr_teleop": self.supports_xr_teleop,
            "lidar_type": self.lidar_type,
            "nav_limits": {
                "footprint_radius": self.nav_limits.footprint_radius,
                "max_vx": self.nav_limits.max_vx,
                "max_vy": self.nav_limits.max_vy,
                "max_omega": self.nav_limits.max_omega,
                "step_length_m": self.nav_limits.step_length_m,
                "critical_stop_dist": self.nav_limits.critical_stop_dist,
            },
        }


def wrap_angle(rad: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(rad), math.cos(rad))


class BaseRobotController(ABC):
    """
    Unified high-level controller interface for G1, H2, H2-X, and R1.

    Used identically by Web Remote Control, Waypoint Navigation, and Voice Control.
    """

    def __init__(
        self,
        profile: RobotProfile,
        on_status_change: Optional[Callable[[Dict], None]] = None,
        estop_hook: Optional[Callable[[], None]] = None,
    ):
        self.profile = profile
        self.on_status_change = on_status_change
        self.estop_hook = estop_hook
        self._odom_lock = Lock()
        self._latest_odom: Optional[Pose2D] = None
        self._odom_subscribers = []
        self._manual_override_cb: Optional[Callable[[], None]] = None

    def set_manual_override_callback(self, cb: Optional[Callable[[], None]]):
        """Register callback fired whenever manual RC sticks or E-stop engage."""
        self._manual_override_cb = cb

    def _notify_manual_override(self):
        if self._manual_override_cb is not None:
            try:
                self._manual_override_cb()
            except Exception:
                pass

    def init_odom_subscriber(self):
        """Subscribe to onboard odometry topics (rt/odommodestate + rt/state_estimator/fusion_odom)."""
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

            sub_odom = ChannelSubscriber("rt/odommodestate", SportModeState_)
            sub_odom.Init(self._on_sport_odom, 5)
            self._odom_subscribers.append(sub_odom)
        except Exception as exc:
            print(f"  [{self.profile.robot_type}] rt/odommodestate subscriber skipped: {exc}")

        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_

            sub_fus = ChannelSubscriber("rt/state_estimator/fusion_odom", Odometry_)
            sub_fus.Init(self._on_fusion_odom, 5)
            self._odom_subscribers.append(sub_fus)
        except Exception:
            pass

    def _on_sport_odom(self, msg):
        try:
            pos = msg.position
            rpy = msg.imu_state.rpy
            pose = Pose2D(
                x=float(pos[0]),
                y=float(pos[1]),
                yaw=wrap_angle(float(rpy[2])),
                timestamp=time.time(),
                source="rt/odommodestate",
            )
            with self._odom_lock:
                # Prefer fusion_odom if received within the last 0.5s
                if (
                    self._latest_odom is None
                    or self._latest_odom.source != "rt/state_estimator/fusion_odom"
                    or (pose.timestamp - self._latest_odom.timestamp) > 0.5
                ):
                    self._latest_odom = pose
        except Exception:
            pass

    def _on_fusion_odom(self, msg):
        try:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            # Quaternion -> yaw
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            pose = Pose2D(
                x=float(p.x),
                y=float(p.y),
                yaw=wrap_angle(yaw),
                timestamp=time.time(),
                source="rt/state_estimator/fusion_odom",
            )
            with self._odom_lock:
                self._latest_odom = pose
        except Exception:
            pass

    def get_odom(self) -> Optional[Pose2D]:
        with self._odom_lock:
            return self._latest_odom

    def update_simulated_odom(self, pose: Pose2D):
        """Allow tests or simulators to inject odometry."""
        with self._odom_lock:
            self._latest_odom = pose

    def clamp_velocity(self, vx: float, vy: float, omega: float) -> Tuple[float, float, float]:
        lim = self.profile.nav_limits
        vx = max(-lim.max_vx_back, min(lim.max_vx, float(vx)))
        vy = max(-lim.max_vy, min(lim.max_vy, float(vy)))
        omega = max(-lim.max_omega, min(lim.max_omega, float(omega)))
        return vx, vy, omega

    # --- Required lifecycle & web-remote compatibility methods ---
    @abstractmethod
    def init_dds(self):
        pass

    @abstractmethod
    def start(self):
        pass

    @abstractmethod
    def stop(self):
        pass

    @abstractmethod
    def get_status(self) -> Dict:
        pass

    @abstractmethod
    def get_fsm_id(self) -> Optional[int]:
        pass

    @abstractmethod
    def set_velocity(self, vx: float, vy: float, omega: float, duration: float = 0.5) -> Tuple[bool, str]:
        pass

    @abstractmethod
    def stop_move(self) -> Tuple[bool, str]:
        pass

    @abstractmethod
    def trigger_estop(self) -> Dict:
        pass

    @abstractmethod
    def trigger_command(self, cmd_id: str, transport: str = "sdk") -> Dict:
        pass

    def set_sticks(self, lx: float, ly: float, rx: float, ry: float, transport: str = "rc"):
        if abs(lx) > 0.05 or abs(ly) > 0.05 or abs(rx) > 0.05 or abs(ry) > 0.05:
            self._notify_manual_override()

    def set_raw_keys(self, keys: List[str]):
        if keys:
            self._notify_manual_override()

    def cancel_active(self):
        pass

    def enter_dev_mode(self) -> Dict:
        return {"ok": False, "error": f"Development mode switch not implemented for {self.profile.robot_type}"}

    # --- Unified high-level actions for Voice & Navigation ---
    def is_walk_ready(self) -> bool:
        fsm = self.get_fsm_id()
        return fsm in self.profile.walk_fsm_ids

    @abstractmethod
    def ensure_walk_ready(self, auto_enter_walk: bool = False) -> Tuple[bool, str]:
        pass

    @abstractmethod
    def stand_up(self) -> Tuple[bool, str]:
        pass

    @abstractmethod
    def lie_down(self) -> Tuple[bool, str]:
        pass

    @abstractmethod
    def wave_hello(self) -> Tuple[bool, str]:
        pass
