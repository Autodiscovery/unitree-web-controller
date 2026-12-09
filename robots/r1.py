"""
Unitree R1 profile and controller.

Implements R1-specific behaviors verified in unitree_sdk2py.r1.loco and
unitree_ui/docs/r1_action_list.md:
  - FSM IDs: 0 ZeroTorque, 1 Damping, 4 Stance/Lock, 7 SitDown, 701 Qishen
    (Stand up from ground), 702 Tangxia (Lie down), 811/830 Run/AmpMotion,
    602-608 Dances/Kung Fu.
  - Direct SetVelocity (api_id 7105) drive (WirelessController_.keys() is
    ignored by R1 firmware).
  - Optimistic FSM tracking for unreported states (5, 6, 7, 813, 814).
"""

import time
from threading import Lock
from typing import Callable, Dict, Optional, Set, Tuple

from config_g1 import (
    DEFAULT_HOST,
    DEFAULT_PORT,
    MOTOR_NAMES as G1_MOTOR_NAMES,
    MOTOR_TO_MESH as G1_MOTOR_TO_MESH,
    URDF_FILENAME as G1_URDF_FILENAME,
    URDF_PATH as G1_URDF_PATH,
)
from robots.base import BaseRobotController, NavLimits, RobotProfile


# R1 24-DOF motor map (subset of humanoid joint layout)
R1_MOTOR_NAMES: Dict[int, str] = {i: G1_MOTOR_NAMES[i] for i in range(24)}
R1_MOTOR_TO_MESH: Dict[int, str] = {i: G1_MOTOR_TO_MESH[i] for i in range(24)}

R1_FSM_NAMES: Dict[int, str] = {
    0: "Zero Torque",
    1: "Damping",
    4: "Stance (Lock)",
    5: "Keep",
    7: "Sit Down",
    602: "Dance 2",
    603: "Dance 3",
    604: "Niuniu Dance",
    607: "Kung Fu",
    608: "Jeet Kune Do",
    701: "Qishen (Get Up)",
    702: "Tangxia (Lie Down)",
    811: "AmpMotion22Dof (Run)",
    815: "AmpLocomotion",
    816: "ArmSdkLocomotion",
    830: "Locomotion20Dofs (AIR)",
    831: "LocomotionArmsdk",
}

R1_UNREPORTED_FSM: Set[int] = {5, 6, 7, 800, 804, 805, 813, 814}

R1_PROFILE = RobotProfile(
    robot_type="R1",
    cli_key="r1",
    display_name="Unitree R1 (24-DOF)",
    lowstate_family="hg",
    dof_count=24,
    motor_names=R1_MOTOR_NAMES,
    motor_to_mesh=R1_MOTOR_TO_MESH,
    urdf_filename=G1_URDF_FILENAME,
    urdf_path=G1_URDF_PATH,
    template_name="index_g1.html",
    default_port=DEFAULT_PORT,
    default_host=DEFAULT_HOST,
    walk_fsm_ids=(811, 815, 816, 830, 831),
    stand_fsm_ids=(4,),
    fsm_names=dict(R1_FSM_NAMES),
    supports_g1_audio_multicast=False,
    supports_xr_teleop=False,
    lidar_type="unitree_l2",
    nav_limits=NavLimits(
        footprint_radius=0.32,
        safety_margin=0.10,
        critical_stop_dist=0.45,
        caution_dist=1.15,
        max_vx=0.70,
        max_vx_back=0.25,
        max_vy=0.25,
        max_omega=0.70,
        step_length_m=0.30,
        obstacle_z_min=0.12,
        obstacle_z_max=1.55,
    ),
)


class R1RobotController(BaseRobotController):
    """Unified high-level controller for Unitree R1."""

    def __init__(
        self,
        on_status_change: Optional[Callable[[Dict], None]] = None,
        estop_hook: Optional[Callable[[], None]] = None,
    ):
        super().__init__(R1_PROFILE, on_status_change=on_status_change, estop_hook=estop_hook)
        self._lock = Lock()
        self._loco = None
        self._cached_fsm: Optional[int] = None
        self._optimistic_fsm: Optional[int] = None
        self._dds_ready = False

    def init_dds(self):
        try:
            from unitree_sdk2py.r1.loco.r1_loco_client import LocoClient
            self._loco = LocoClient()
            self._loco.SetTimeout(3.0)
            self._loco.Init()
            self._dds_ready = True
        except Exception as exc:
            print(f"  [R1] R1 LocoClient init warning: {exc}")

        self.init_odom_subscriber()

    def start(self):
        pass

    def stop(self):
        self.stop_move()

    def _set_fsm(self, fsm_id: int, label: str) -> Tuple[bool, str]:
        if self._loco is None:
            return False, "R1 LocoClient not initialized"
        try:
            code = self._loco.SetFsmId(fsm_id)
            if code in (0, None):
                with self._lock:
                    self._cached_fsm = fsm_id
                    if fsm_id in R1_UNREPORTED_FSM:
                        self._optimistic_fsm = fsm_id
                    else:
                        self._optimistic_fsm = None
                return True, f"R1 -> {label} (FSM {fsm_id})"
            if code == 1001:
                return False, f"R1 FSM rejected transition to {label} ({fsm_id}) from current state (code 1001)"
            if code == 1003:
                return False, f"R1 firmware does not support FSM {fsm_id} (code 1003)"
            return False, f"R1 SetFsmId({fsm_id}) returned code {code}"
        except Exception as exc:
            return False, f"R1 SetFsmId error: {exc}"

    def get_fsm_id(self) -> Optional[int]:
        with self._lock:
            return self._optimistic_fsm if self._optimistic_fsm is not None else self._cached_fsm

    def get_status(self) -> Dict:
        fsm = self.get_fsm_id()
        odom = self.get_odom()
        return {
            "robot_type": self.profile.robot_type,
            "robot_profile": self.profile.to_public_dict(),
            "dds_ready": self._dds_ready,
            "motion_mode": {
                "name": self.profile.display_name,
                "fsm_id": fsm,
                "fsm_name": self.profile.fsm_names.get(fsm, f"FSM {fsm}" if fsm is not None else "Unknown"),
                "is_dev_mode": False,
                "updated_at": time.time(),
            },
            "odom": odom.to_dict() if odom is not None else None,
        }

    def set_velocity(self, vx: float, vy: float, omega: float, duration: float = 0.5) -> Tuple[bool, str]:
        vx, vy, omega = self.clamp_velocity(vx, vy, omega)
        if self._loco is None:
            return False, "R1 LocoClient not initialized"
        try:
            code = self._loco.SetVelocity(vx, vy, omega, float(duration))
            return (code in (0, None)), f"R1 SetVelocity({vx:.2f}, {vy:.2f}, {omega:.2f})"
        except Exception as exc:
            return False, str(exc)

    def stop_move(self) -> Tuple[bool, str]:
        if self._loco is None:
            return True, "R1 LocoClient inactive"
        try:
            self._loco.StopMove()
            return True, "R1 Stopped"
        except Exception as exc:
            return False, str(exc)

    def trigger_estop(self) -> Dict:
        self._notify_manual_override()
        if self.estop_hook:
            self.estop_hook()
        self.stop_move()
        ok, msg = self._set_fsm(1, "Damping")
        return {"ok": ok, "message": msg}

    def trigger_command(self, cmd_id: str, transport: str = "sdk") -> Dict:
        cmd_map = {
            "damping": lambda: self._set_fsm(1, "Damping"),
            "zero_torque": lambda: self._set_fsm(0, "Zero Torque"),
            "locked_standing": lambda: self._set_fsm(4, "Stance (Lock)"),
            "regular_mode": lambda: self._set_fsm(811, "Run / AmpMotion"),
            "running_mode": lambda: self._set_fsm(811, "Run / AmpMotion"),
            "sit": lambda: self._set_fsm(7, "Sit Down"),
            "lie_stand": self.stand_up,
            "lie_down": self.lie_down,
            "stop_move": self.stop_move,
            "wave_above_head": self.wave_hello,
        }
        fn = cmd_map.get(cmd_id)
        if fn is None:
            return {"ok": False, "error": f"Command '{cmd_id}' not supported on R1"}
        ok, msg = fn()
        return {"ok": ok, "message": msg} if ok else {"ok": False, "error": msg}

    def set_sticks(self, lx: float, ly: float, rx: float, ry: float, transport: str = "rc"):
        super().set_sticks(lx, ly, rx, ry, transport=transport)
        lim = self.profile.nav_limits
        self.set_velocity(ly * lim.max_vx, -lx * lim.max_vy, -rx * lim.max_omega, duration=0.4)

    def ensure_walk_ready(self, auto_enter_walk: bool = False) -> Tuple[bool, str]:
        fsm = self.get_fsm_id()
        if fsm in self.profile.walk_fsm_ids:
            return True, f"R1 ready in FSM {fsm}"
        if auto_enter_walk and fsm == 4:
            return self._set_fsm(811, "Run / AmpMotion")
        return False, f"R1 is in FSM {fsm}; switch to Run (811) first"

    def stand_up(self) -> Tuple[bool, str]:
        fsm = self.get_fsm_id()
        if fsm in self.profile.walk_fsm_ids:
            return True, "R1 already in walking/running mode"
        if fsm in (702, 7):  # Lying down / sitting -> Qishen (701)
            return self._set_fsm(701, "Qishen (Get Up)")
        if fsm == 4:
            return self._set_fsm(811, "Run / AmpMotion")
        # From Damping / ZeroTorque -> Stance (4) first (R1 rule: Qishen requires Stance)
        return self._set_fsm(4, "Stance (Lock)")

    def lie_down(self) -> Tuple[bool, str]:
        self.stop_move()
        return self._set_fsm(702, "Tangxia (Lie Down)")

    def wave_hello(self) -> Tuple[bool, str]:
        self.stop_move()
        if self._loco is None:
            return False, "R1 LocoClient not initialized"
        try:
            self._loco.WaveHand(False)
            return True, "R1 waving hello"
        except Exception as exc:
            return False, f"R1 WaveHand error: {exc}"
