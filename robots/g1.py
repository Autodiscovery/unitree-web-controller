"""
Unitree G1 profile and unified controller wrapper.

Wraps G1RemoteController so all existing G1 Web UI features (LocoClient,
G1ArmActionClient, MotionSwitcher, Virtual RC sticks, Raw R3 pad, E-STOP)
continue working identically while exposing the BaseRobotController contract
for Waypoint Navigation and On-Robot Voice Control.
"""

from typing import Callable, Dict, List, Optional, Tuple

from config_g1 import (
    DEFAULT_HOST,
    DEFAULT_PORT,
    MOTOR_NAMES,
    MOTOR_TO_MESH,
    URDF_FILENAME,
    URDF_PATH,
)
from g1_remote_control import G1_FSM_NAMES, G1RemoteController
from robots.base import BaseRobotController, NavLimits, RobotProfile


G1_PROFILE = RobotProfile(
    robot_type="G1",
    cli_key="g1",
    display_name="Unitree G1 (29-DOF)",
    lowstate_family="hg",
    dof_count=29,
    motor_names=MOTOR_NAMES,
    motor_to_mesh=MOTOR_TO_MESH,
    urdf_filename=URDF_FILENAME,
    urdf_path=URDF_PATH,
    template_name="index_g1.html",
    default_port=DEFAULT_PORT,
    default_host=DEFAULT_HOST,
    walk_fsm_ids=(500, 501, 801, 802, 812),
    stand_fsm_ids=(4, 200),
    fsm_names=dict(G1_FSM_NAMES),
    supports_g1_audio_multicast=True,
    supports_xr_teleop=True,
    lidar_type="livox_mid360",
    nav_limits=NavLimits(
        footprint_radius=0.35,
        safety_margin=0.10,
        critical_stop_dist=0.45,
        caution_dist=1.20,
        max_vx=0.60,
        max_vx_back=0.25,
        max_vy=0.20,
        max_omega=0.60,
        step_length_m=0.35,
        obstacle_z_min=0.15,
        obstacle_z_max=1.80,
    ),
)


class G1RobotController(BaseRobotController):
    """Unified controller for Unitree G1 backed by G1RemoteController."""

    def __init__(
        self,
        on_status_change: Optional[Callable[[Dict], None]] = None,
        estop_hook: Optional[Callable[[], None]] = None,
    ):
        super().__init__(G1_PROFILE, on_status_change=on_status_change, estop_hook=estop_hook)
        self._rc = G1RemoteController(
            on_status_change=on_status_change,
            estop_hook=self._handle_estop_hook,
        )

    def _handle_estop_hook(self):
        self._notify_manual_override()
        if self.estop_hook is not None:
            self.estop_hook()

    def init_dds(self):
        self._rc.init_dds()
        self.init_odom_subscriber()

    def start(self):
        self._rc.start()

    def stop(self):
        self._rc.stop()

    def get_status(self) -> Dict:
        st = self._rc.get_status()
        st["robot_type"] = self.profile.robot_type
        st["robot_profile"] = self.profile.to_public_dict()
        odom = self.get_odom()
        st["odom"] = odom.to_dict() if odom is not None else None
        return st

    def get_fsm_id(self) -> Optional[int]:
        st = self._rc.get_status()
        mm = st.get("motion_mode") or {}
        fsm = mm.get("fsm_id")
        if fsm is not None:
            return int(fsm)
        if self._rc._loco_client is not None:
            try:
                code, val = self._rc._loco_client.GetFsmId()
                if code == 0 and val is not None:
                    return int(val)
            except Exception:
                pass
        return None

    def set_velocity(self, vx: float, vy: float, omega: float, duration: float = 0.5) -> Tuple[bool, str]:
        vx, vy, omega = self.clamp_velocity(vx, vy, omega)
        fsm = self.get_fsm_id()
        # In Running (801/802) and Climb (812) modes on G1 > 8.6.0.0, LocoClient.SetVelocity
        # is ignored by firmware; drive via rt/wirelesscontroller sticks instead.
        if fsm in (801, 802, 812) or getattr(self._rc, "_loco_client", None) is None:
            lim = self.profile.nav_limits
            ly = max(-1.0, min(1.0, vx / max(0.3, lim.max_vx)))
            lx = max(-1.0, min(1.0, -vy / max(0.2, lim.max_vy)))
            rx = max(-1.0, min(1.0, -omega / max(0.3, lim.max_omega)))
            self._rc.set_sticks(lx, ly, rx, 0.0, transport="rc")
            return True, f"WirelessController({lx:.2f}, {ly:.2f}, {rx:.2f})"
        loco = getattr(self._rc, "_loco_client", None)
        try:
            code = loco.SetVelocity(vx, vy, omega, float(duration))
            if code in (0, None):
                return True, f"SetVelocity({vx:.2f}, {vy:.2f}, {omega:.2f})"
            return False, f"LocoClient.SetVelocity returned code {code}"
        except Exception as exc:
            return False, f"G1 SetVelocity error: {exc}"

    def stop_move(self) -> Tuple[bool, str]:
        self._rc.set_sticks(0.0, 0.0, 0.0, 0.0, transport="rc")
        loco = getattr(self._rc, "_loco_client", None)
        if loco is None:
            return True, "Sticks zeroed (LocoClient inactive)"
        try:
            loco.StopMove()
            return True, "Stopped movement"
        except Exception as exc:
            return False, f"StopMove error: {exc}"

    def trigger_estop(self) -> Dict:
        self._notify_manual_override()
        return self._rc.trigger_estop()

    def trigger_command(self, cmd_id: str, transport: str = "sdk") -> Dict:
        return self._rc.trigger_command(cmd_id, transport=transport)

    def set_sticks(self, lx: float, ly: float, rx: float, ry: float, transport: str = "rc"):
        super().set_sticks(lx, ly, rx, ry, transport=transport)
        self._rc.set_sticks(lx, ly, rx, ry, transport=transport)

    def set_raw_keys(self, keys: List[str]):
        super().set_raw_keys(keys)
        self._rc.set_raw_keys(keys)

    def cancel_active(self):
        self._rc.cancel_active()

    def enter_dev_mode(self) -> Dict:
        return self._rc.enter_dev_mode()

    def ensure_walk_ready(self, auto_enter_walk: bool = False) -> Tuple[bool, str]:
        fsm = self.get_fsm_id()
        if fsm in self.profile.walk_fsm_ids:
            return True, f"Ready in FSM {fsm}"
        if auto_enter_walk and fsm in (4, 200):
            res = self._rc.trigger_command("regular_mode", transport="sdk")
            if res.get("ok"):
                return True, "Entered Regular Walk Mode (FSM 500)"
            return False, res.get("error", "Failed to enter Walk Mode")
        fsm_label = self.profile.fsm_names.get(fsm, str(fsm))
        return False, f"Robot is in {fsm_label} (FSM {fsm}); switch to Regular Walk Mode first"

    def stand_up(self) -> Tuple[bool, str]:
        fsm = self.get_fsm_id()
        if fsm in self.profile.walk_fsm_ids:
            return True, "Already standing in Walk Mode"
        if fsm in (2, 3, 706):  # Squat / Sit
            res = self._rc.trigger_command("squat_stand", transport="sdk")
            return bool(res.get("ok")), res.get("message") or res.get("error") or "Standing from squat"
        if fsm == 1:  # Damp -> Lock Stand
            res = self._rc.trigger_command("locked_standing", transport="sdk")
            return bool(res.get("ok")), res.get("message") or res.get("error") or "Standing up to Lock Stand"
        if fsm == 4:  # Lock Stand -> Regular Walk
            res = self._rc.trigger_command("regular_mode", transport="sdk")
            return bool(res.get("ok")), res.get("message") or res.get("error") or "Entering Walk Mode"
        if fsm == 0:
            # From Zero Torque: use Lie2StandUp if robot is lying flat, else LockStand
            res = self._rc.trigger_command("lie_stand", transport="sdk")
            return bool(res.get("ok")), res.get("message") or res.get("error") or "Executing Lie -> Stand Up (FSM 702)"
        res = self._rc.trigger_command("locked_standing", transport="sdk")
        return bool(res.get("ok")), res.get("message") or res.get("error") or "Standing up"

    def lie_down(self) -> Tuple[bool, str]:
        self.stop_move()
        fsm = self.get_fsm_id()
        if fsm in (0, 1):
            return True, "Already damped / down"
        # Safe controlled crouch/sit before damping
        res = self._rc.trigger_command("sit", transport="sdk")
        if res.get("ok"):
            return True, "Transitioning to Sit / Down posture (FSM 3)"
        res2 = self._rc.trigger_command("damping", transport="sdk")
        return bool(res2.get("ok")), res2.get("message") or res2.get("error") or "Damping"

    def wave_hello(self) -> Tuple[bool, str]:
        self.stop_move()
        res = self._rc.trigger_command("wave_above_head", transport="sdk")
        if res.get("ok"):
            return True, "Waving hello (High Wave #26)"
        loco = getattr(self._rc, "_loco_client", None)
        if loco is not None:
            try:
                loco.WaveHand(False)
                return True, "Waving hello (LocoClient.WaveHand)"
            except Exception as exc:
                return False, f"WaveHand failed: {exc}"
        return False, res.get("error", "Unable to wave")
