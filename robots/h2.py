"""
Unitree H2 and H2-X profiles and controller.

Based on unitree_sdk2py.h2.loco.h2_loco_client.LocoClient and verified H2
FSM transition table from unitree_ui (SetFsmId silently drops invalid
transitions, so transitions are guarded client-side).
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


# H2 31-joint motor names (pelvis/legs 0-11, waist 12-14, arms 15-28, neck/head 29-30)
H2_MOTOR_NAMES: Dict[int, str] = {
    **G1_MOTOR_NAMES,
    29: "Neck Pitch",
    30: "Neck Yaw",
}

H2_MOTOR_TO_MESH: Dict[int, str] = {
    **G1_MOTOR_TO_MESH,
    29: "torso_link",
    30: "torso_link",
}

# H2-X extended profile (adds configurable hand/extra DOF slots)
H2X_MOTOR_NAMES: Dict[int, str] = {
    **H2_MOTOR_NAMES,
    31: "Left Hand Grip",
    32: "Right Hand Grip",
}

H2X_MOTOR_TO_MESH: Dict[int, str] = {
    **H2_MOTOR_TO_MESH,
    31: "left_wrist_yaw_link",
    32: "right_wrist_yaw_link",
}

H2_FSM_NAMES: Dict[int, str] = {
    0: "Zero Torque",
    1: "Damping (Passive)",
    2: "Protection",
    3: "Sit",
    4: "Fix Stand",
    550: "Mimic / Dance",
    601: "Hybrid Walk",
    701: "Walk (Remote)",
    703: "Phase Walk",
    802: "Get Up",
    803: "Lie Down",
    1100: "Inbox",
    1101: "Ready Box",
}

# Client-side transition guard (H2 SetFsmId returns 0 even on refused transitions)
H2_ALLOWED_TRANSITIONS: Dict[int, Set[int]] = {
    0: {1, 4},
    1: {0, 1, 4, 802},
    2: {1, 4},
    3: {1, 4, 802},
    4: {1, 3, 601, 701, 703, 802, 803},
    601: {1, 4, 703, 803},
    701: {1, 4, 601, 703, 803},
    703: {1, 4, 601, 803},
    802: {1, 4, 601, 703},
    803: {1, 4, 802},
}

H2_PROFILE = RobotProfile(
    robot_type="H2",
    cli_key="h2",
    display_name="Unitree H2 (31-DOF)",
    lowstate_family="hg",
    dof_count=31,
    motor_names=H2_MOTOR_NAMES,
    motor_to_mesh=H2_MOTOR_TO_MESH,
    urdf_filename=G1_URDF_FILENAME,  # Fallback URDF until H2 URDF is dropped in assets/h2/
    urdf_path=G1_URDF_PATH,
    template_name="index_g1.html",
    default_port=DEFAULT_PORT,
    default_host=DEFAULT_HOST,
    walk_fsm_ids=(601, 701, 703),
    stand_fsm_ids=(4,),
    fsm_names=dict(H2_FSM_NAMES),
    supports_g1_audio_multicast=False,
    supports_xr_teleop=False,
    lidar_type="livox_mid360",
    nav_limits=NavLimits(
        footprint_radius=0.45,
        safety_margin=0.12,
        critical_stop_dist=0.50,
        caution_dist=1.35,
        max_vx=0.50,
        max_vx_back=0.20,
        max_vy=0.15,
        max_omega=0.50,
        step_length_m=0.45,
        obstacle_z_min=0.15,
        obstacle_z_max=2.05,
    ),
)

H2X_PROFILE = RobotProfile(
    robot_type="H2-X",
    cli_key="h2x",
    display_name="Unitree H2-X",
    lowstate_family="hg",
    dof_count=33,
    motor_names=H2X_MOTOR_NAMES,
    motor_to_mesh=H2X_MOTOR_TO_MESH,
    urdf_filename=G1_URDF_FILENAME,
    urdf_path=G1_URDF_PATH,
    template_name="index_g1.html",
    default_port=DEFAULT_PORT,
    default_host=DEFAULT_HOST,
    walk_fsm_ids=(601, 701, 703),
    stand_fsm_ids=(4,),
    fsm_names=dict(H2_FSM_NAMES),
    supports_g1_audio_multicast=False,
    supports_xr_teleop=False,
    lidar_type="livox_mid360",
    nav_limits=NavLimits(
        footprint_radius=0.48,
        safety_margin=0.12,
        critical_stop_dist=0.55,
        caution_dist=1.40,
        max_vx=0.50,
        max_vx_back=0.20,
        max_vy=0.15,
        max_omega=0.50,
        step_length_m=0.45,
        obstacle_z_min=0.15,
        obstacle_z_max=2.10,
    ),
)


class H2RobotController(BaseRobotController):
    """Unified high-level controller for Unitree H2 and H2-X."""

    def __init__(
        self,
        profile: RobotProfile = H2_PROFILE,
        on_status_change: Optional[Callable[[Dict], None]] = None,
        estop_hook: Optional[Callable[[], None]] = None,
    ):
        super().__init__(profile, on_status_change=on_status_change, estop_hook=estop_hook)
        self._lock = Lock()
        self._loco = None
        self._arm = None
        self._cached_fsm: Optional[int] = None
        self._last_fsm_poll = 0.0
        self._dds_ready = False

    def init_dds(self):
        try:
            from unitree_sdk2py.h2.loco.h2_loco_client import LocoClient
            self._loco = LocoClient()
            self._loco.SetTimeout(3.0)
            self._loco.Init()
            self._dds_ready = True
        except Exception as exc:
            print(f"  [{self.profile.robot_type}] H2 LocoClient init warning: {exc}")

        try:
            from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient
            self._arm = G1ArmActionClient()
            self._arm.SetTimeout(3.0)
            self._arm.Init()
        except Exception:
            self._arm = None

        self.init_odom_subscriber()

    def start(self):
        self.get_fsm_id()

    def stop(self):
        self.stop_move()

    def can_transition(self, target_fsm: int) -> bool:
        if target_fsm == 1:  # Damp is always allowed
            return True
        cur = self.get_fsm_id()
        if cur is None:
            return True
        allowed = H2_ALLOWED_TRANSITIONS.get(cur)
        return True if allowed is None else (target_fsm in allowed)

    def _set_fsm_guarded(self, target_fsm: int, label: str) -> Tuple[bool, str]:
        if not self.can_transition(target_fsm):
            cur = self.get_fsm_id()
            cur_name = self.profile.fsm_names.get(cur, str(cur))
            return False, f"{self.profile.robot_type} cannot switch to {label} ({target_fsm}) from {cur_name} ({cur})"
        if self._loco is None:
            return False, f"{self.profile.robot_type} LocoClient not initialized"
        try:
            code = self._loco.SetFsmId(target_fsm)
            if code in (0, None):
                with self._lock:
                    self._cached_fsm = target_fsm
                return True, f"Switched to {label} (FSM {target_fsm})"
            return False, f"SetFsmId({target_fsm}) returned code {code}"
        except Exception as exc:
            return False, f"SetFsmId error: {exc}"

    def get_fsm_id(self) -> Optional[int]:
        now = time.monotonic()
        if self._loco is not None and (now - self._last_fsm_poll) > 0.5:
            try:
                code, val = self._loco.GetFsmId()
                self._last_fsm_poll = now
                if code == 0 and val is not None:
                    with self._lock:
                        self._cached_fsm = int(val)
            except Exception:
                pass
        with self._lock:
            return self._cached_fsm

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
            return False, f"{self.profile.robot_type} LocoClient not initialized"
        try:
            code = self._loco.SetVelocity(vx, vy, omega, float(duration))
            return (code in (0, None)), f"SetVelocity({vx:.2f}, {vy:.2f}, {omega:.2f})"
        except Exception as exc:
            return False, str(exc)

    def stop_move(self) -> Tuple[bool, str]:
        if self._loco is None:
            return True, "LocoClient inactive"
        try:
            self._loco.StopMove()
            return True, "Stopped"
        except Exception as exc:
            return False, str(exc)

    def trigger_estop(self) -> Dict:
        self._notify_manual_override()
        if self.estop_hook:
            self.estop_hook()
        self.stop_move()
        ok, msg = self._set_fsm_guarded(1, "Damping")
        return {"ok": ok, "message": msg}

    def trigger_command(self, cmd_id: str, transport: str = "sdk") -> Dict:
        cmd_map = {
            "damping": lambda: self._set_fsm_guarded(1, "Damping"),
            "zero_torque": lambda: self._set_fsm_guarded(0, "Zero Torque"),
            "locked_standing": lambda: self._set_fsm_guarded(4, "Fix Stand"),
            "regular_mode": lambda: self._set_fsm_guarded(601, "Hybrid Walk"),
            "phase_walk": lambda: self._set_fsm_guarded(703, "Phase Walk"),
            "sit": lambda: self._set_fsm_guarded(3, "Sit"),
            "lie_stand": self.stand_up,
            "lie_down": self.lie_down,
            "stop_move": self.stop_move,
            "wave_above_head": self.wave_hello,
        }
        fn = cmd_map.get(cmd_id)
        if fn is None:
            return {"ok": False, "error": f"Command '{cmd_id}' not supported on {self.profile.robot_type}"}
        ok, msg = fn()
        return {"ok": ok, "message": msg} if ok else {"ok": False, "error": msg}

    def set_sticks(self, lx: float, ly: float, rx: float, ry: float, transport: str = "rc"):
        super().set_sticks(lx, ly, rx, ry, transport=transport)
        lim = self.profile.nav_limits
        self.set_velocity(ly * lim.max_vx, -lx * lim.max_vy, -rx * lim.max_omega, duration=0.4)

    def ensure_walk_ready(self, auto_enter_walk: bool = False) -> Tuple[bool, str]:
        fsm = self.get_fsm_id()
        if fsm in self.profile.walk_fsm_ids:
            return True, f"Ready in FSM {fsm}"
        if auto_enter_walk and fsm == 4:
            return self._set_fsm_guarded(601, "Hybrid Walk")
        return False, f"{self.profile.robot_type} is in FSM {fsm}; switch to Hybrid Walk (601) or Phase Walk (703) first"

    def stand_up(self) -> Tuple[bool, str]:
        fsm = self.get_fsm_id()
        if fsm in self.profile.walk_fsm_ids:
            return True, "Already standing in Walk mode"
        if fsm == 803:  # Lying down
            return self._set_fsm_guarded(802, "Get Up")
        if fsm == 4:
            return self._set_fsm_guarded(601, "Hybrid Walk")
        return self._set_fsm_guarded(4, "Fix Stand")

    def lie_down(self) -> Tuple[bool, str]:
        self.stop_move()
        return self._set_fsm_guarded(803, "Lie Down")

    def wave_hello(self) -> Tuple[bool, str]:
        self.stop_move()
        # H2 arm gestures require Phase Walk (703)
        fsm = self.get_fsm_id()
        if fsm != 703 and self.can_transition(703):
            self._set_fsm_guarded(703, "Phase Walk")
        if self._arm is not None:
            try:
                self._arm.ExecuteAction(26)
                return True, "Waving hello (H2 Arm #26)"
            except Exception:
                pass
        if self._loco is not None:
            try:
                self._loco.WaveHand(False)
                return True, "Waving hello (H2 LocoClient.WaveHand)"
            except Exception as exc:
                return False, f"H2 WaveHand failed: {exc}"
        return False, "H2 controller not initialized"
