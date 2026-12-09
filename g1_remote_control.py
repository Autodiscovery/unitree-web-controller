"""
Unitree G1 Remote Control Manager (merged & adapted from H2 branch).

Supports:
  - Virtual RC publisher on rt/wirelesscontroller (50 Hz active-only loop,
    0.6s dead-man stick watchdog, 8 zero-tail frames on release, timed combos)
  - Direct Unitree G1 LocoClient RPC (FSM transitions, standing, squatting,
    lie-to-stand, high/low stand, velocity drive, Damp E-stop, GetFsmId)
  - Direct Unitree G1ArmActionClient RPC (all built-in G1 arm gestures +
    Release Arm, plus live rt/arm/action/state subscriber)
  - MotionSwitcherClient (live mode check + confirmed Development Mode release)
"""

import json
import math
import time
from threading import Event, Lock, Thread
from typing import Callable, Dict, List, Optional


RC_KEY_BITS = {
    "R1": 1 << 0,
    "L1": 1 << 1,
    "START": 1 << 2,
    "SELECT": 1 << 3,
    "R2": 1 << 4,
    "L2": 1 << 5,
    "F1": 1 << 6,
    "F2": 1 << 7,
    "A": 1 << 8,
    "B": 1 << 9,
    "X": 1 << 10,
    "Y": 1 << 11,
    "UP": 1 << 12,
    "RIGHT": 1 << 13,
    "DOWN": 1 << 14,
    "LEFT": 1 << 15,
}

# Unitree G1 High-Level FSM IDs (Motion Control > 8.6.0.0 compatible)
G1_FSM_NAMES = {
    0: "Zero Moment (Zero Torque)",
    1: "Damping",
    2: "Squat",
    3: "Seated Mode",
    4: "Locked Standing",
    200: "Start / Balance",
    500: "Regular Mode (1-DoF Waist)",
    501: "Regular Mode (3-DoF Waist)",
    503: "Dance Mode",
    550: "Mimic / Dance Motion",
    702: "Lie -> Stand",
    706: "Squat <-> Stand",
    801: "Running Mode",
    802: "Running Mode",
    812: "Climb Mode",
}

# Unitree G1 Remote Control Commands (Motion Control Version > 8.6.0.0)
G1_RC_COMMANDS = {
    # --- Mode & Safety (G1 > 8.6.0.0) ---
    "zero_torque": {
        "label": "Zero Moment (Zero Torque)",
        "combo": "L2 + Y",
        "keys": ["L2", "Y"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "zero_torque",
        "confirm": True,
        "note": "Cuts all motor torque immediately (robot will drop if unsupported).",
    },
    "damping": {
        "label": "① Damping (Soft E-Stop)",
        "combo": "L2 + B",
        "keys": ["L2", "B"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "damp",
        "priority": "estop",
        "note": "Enters passive damping mode immediately.",
    },
    "damping_protect": {
        "label": "Damping Protection (5s)",
        "combo": "L2 + B (Hold 5s)",
        "keys": ["L2", "B"],
        "mode": "long_5s",
        "category": "mode",
        "priority": "estop",
        "note": "In motion control mode, long-press L2+B for 5s to enter damping protection.",
    },
    "locked_standing": {
        "label": "② Locked Standing",
        "combo": "L2 + Up",
        "keys": ["L2", "UP"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "lock_stand",
        "note": "Rises into locked ready standing pose (FSM 4). Requires manual assistance.",
    },
    "lie_stand": {
        "label": "⑤ Lie -> Stand",
        "combo": "L2 + X",
        "keys": ["L2", "X"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "lie_stand",
        "confirm": True,
        "note": "Stand up from flat hard floor facing upward (FSM 702).",
    },
    "sit": {
        "label": "④ Seated Mode",
        "combo": "L2 + Left (2s)",
        "keys": ["L2", "LEFT"],
        "mode": "long_2s",
        "category": "mode",
        "loco_rpc": "sit",
        "confirm": True,
        "note": "Long-press L2+Left (2s) to transition into Seated Mode (FSM 3).",
    },
    "squat_stand": {
        "label": "⑥ Squat <-> Stand",
        "combo": "L2 + A",
        "keys": ["L2", "A"],
        "mode": "short",
        "category": "mode",
        "loco_rpc": "squat_stand",
        "note": "Toggle between Squat and Stand Up (FSM 706).",
    },
    "adapt_rise": {
        "label": "Adapt Rise",
        "combo": "R1 + R2 + X",
        "keys": ["R1", "R2", "X"],
        "mode": "short",
        "category": "mode",
        "confirm": True,
        "note": "Adaptive stand-up recovery (R1 + R2 + X).",
    },
    # --- Motion Control Switching (G1 > 8.6.0.0) ---
    "running_mode": {
        "label": "③ Running Mode",
        "combo": "R2 + A (2s)",
        "keys": ["R2", "A"],
        "mode": "long_2s",
        "category": "motion",
        "loco_rpc": "run_mode",
        "confirm": True,
        "note": "Long-press R2+A (2s) to enter Running Mode (FSM 801/802).",
    },
    "running_low_speed": {
        "label": "Running Low Speed",
        "combo": "R2 + Down",
        "keys": ["R2", "DOWN"],
        "mode": "short",
        "category": "motion",
        "note": "Switch to Low Speed inside Running Mode.",
    },
    "running_high_speed": {
        "label": "Running High Speed",
        "combo": "R2 + Up",
        "keys": ["R2", "UP"],
        "mode": "short",
        "category": "motion",
        "note": "Switch to High Speed inside Running Mode.",
    },
    "regular_mode": {
        "label": "⑦ Regular Mode (1-DoF Waist)",
        "combo": "R1 + X (2s)",
        "keys": ["R1", "X"],
        "mode": "long_2s",
        "category": "motion",
        "loco_rpc": "start",
        "note": "Long-press R1+X (2s) for Regular Mode 1-DoF Waist (FSM 500, required for XR Teleop).",
    },
    "waist_3dof": {
        "label": "⑦ Regular Mode (3-DoF Waist)",
        "combo": "R1 + Y (2s)",
        "keys": ["R1", "Y"],
        "mode": "long_2s",
        "category": "motion",
        "loco_rpc": "start_3dof",
        "note": "Long-press R1+Y (2s) for Regular Mode 3-DoF Waist (FSM 501).",
    },
    "regular_low_speed": {
        "label": "Regular Low Speed",
        "combo": "2× L2",
        "keys": ["L2"],
        "mode": "double_click",
        "category": "motion",
        "note": "Double-click L2 for Low Speed in Regular Mode.",
    },
    "regular_high_speed": {
        "label": "Regular High Speed",
        "combo": "2× L1",
        "keys": ["L1"],
        "mode": "double_click",
        "category": "motion",
        "note": "Double-click L1 for High Speed in Regular Mode.",
    },
    "climb_mode": {
        "label": "⑧ Climb Mode",
        "combo": "R2 + B (2s)",
        "keys": ["R2", "B"],
        "mode": "long_2s",
        "category": "motion",
        "loco_rpc": "climb_mode",
        "confirm": True,
        "note": "Long-press R2+B (2s) to enter Climb Mode (FSM 812).",
    },
    "walk_stand_toggle": {
        "label": "Stepping / Standing",
        "combo": "2× START",
        "keys": ["START"],
        "mode": "double_click",
        "category": "motion",
        "loco_rpc": "balance_toggle",
        "note": "Double-click START to toggle Stepping / Standing (also emergency-stops dance).",
    },
    "voice_mode_switch": {
        "label": "Voice Mode (Normal / Welcome)",
        "combo": "R1 + R2 + Y",
        "keys": ["R1", "R2", "Y"],
        "mode": "short",
        "category": "motion",
        "note": "Toggle built-in robot voice mode between Normal and Welcome.",
    },
    "high_stand": {
        "label": "High Stand",
        "combo": "SDK Height Max",
        "keys": [],
        "mode": "short",
        "category": "motion",
        "loco_rpc": "high_stand",
        "note": "Raise standing height to maximum (SDK).",
    },
    "low_stand": {
        "label": "Low Stand",
        "combo": "SDK Height Min",
        "keys": [],
        "mode": "short",
        "category": "motion",
        "loco_rpc": "low_stand",
        "note": "Lower standing height (SDK).",
    },
    "stop_move": {
        "label": "Stop Move",
        "combo": "Zero Vel",
        "keys": [],
        "mode": "short",
        "category": "motion",
        "loco_rpc": "stop_move",
        "note": "Zero walking velocity immediately.",
    },
    # --- ⑨ Dance Mode (G1 > 8.6.0.0) ---
    "dance_mode": {
        "label": "⑨ Enter Dance Mode",
        "combo": "R1 + B (2s)",
        "keys": ["R1", "B"],
        "mode": "long_2s",
        "category": "dance",
        "confirm": True,
        "note": "Long-press R1+B (2s) to enter Dance Mode. Ensure required dance space is clear!",
    },
    "dance_stop": {
        "label": "Emergency Stop Dance",
        "combo": "2× START",
        "keys": ["START"],
        "mode": "double_click",
        "category": "dance",
        "priority": "estop",
        "note": "Double-click START to emergency-stop dance during upper-body motions.",
    },
    "dance_charleston_1": {
        "label": "Charleston dance 1 (→1m)",
        "combo": "R1 + Up",
        "keys": ["R1", "UP"],
        "mode": "short",
        "category": "dance",
    },
    "dance_charleston_2": {
        "label": "Charleston dance 2 (↑1m, ←1m)",
        "combo": "R1 + Left",
        "keys": ["R1", "LEFT"],
        "mode": "short",
        "category": "dance",
    },
    "dance_charleston_3": {
        "label": "Charleston dance 3 (↗3m)",
        "combo": "R1 + Right",
        "keys": ["R1", "RIGHT"],
        "mode": "short",
        "category": "dance",
    },
    "dance_popping_3": {
        "label": "Popping3 (↑6m, ←3m)",
        "combo": "R1 + Down",
        "keys": ["R1", "DOWN"],
        "mode": "short",
        "category": "dance",
    },
    "dance_jeet_kune_do": {
        "label": "Jeet Kune Do (3m×3m)",
        "combo": "R2 + Up",
        "keys": ["R2", "UP"],
        "mode": "short",
        "category": "dance",
    },
    "dance_twist": {
        "label": "Twist (3m×3m)",
        "combo": "R2 + Left",
        "keys": ["R2", "LEFT"],
        "mode": "short",
        "category": "dance",
    },
    "dance_popping_4": {
        "label": "Popping4 (↑4m, ←2m)",
        "combo": "L1 + Y",
        "keys": ["L1", "Y"],
        "mode": "short",
        "category": "dance",
    },
    "dance_ballet": {
        "label": "Ballet (↖6m, →3m)",
        "combo": "L1 + A",
        "keys": ["L1", "A"],
        "mode": "short",
        "category": "dance",
    },
    "dance_folk": {
        "label": "Folk Dance (↖2m, →4m)",
        "combo": "L1 + B",
        "keys": ["L1", "B"],
        "mode": "short",
        "category": "dance",
    },
    "dance_groove": {
        "label": "Groove (3m×3m)",
        "combo": "L1 + Up",
        "keys": ["L1", "UP"],
        "mode": "short",
        "category": "dance",
    },
    "dance_popping_5": {
        "label": "Popping5 (3m×3m)",
        "combo": "L1 + Left",
        "keys": ["L1", "LEFT"],
        "mode": "short",
        "category": "dance",
    },
    "dance_warmup": {
        "label": "WarmUp (3m×3m)",
        "combo": "L1 + Right",
        "keys": ["L1", "RIGHT"],
        "mode": "short",
        "category": "dance",
    },
    "dance_hiphop": {
        "label": "Hiphop (3m×3m)",
        "combo": "L1 + Down",
        "keys": ["L1", "DOWN"],
        "mode": "short",
        "category": "dance",
    },
    # --- G1 Arm Actions / Gestures (Regular Mode) ---
    "release_arm": {
        "label": "Release Arm / Stop",
        "combo": "Arm #99",
        "keys": ["DOWN"],
        "mode": "double_click",
        "category": "arm",
        "arm_action_id": 99,
        "priority": "estop",
    },
    "wave_above_head": {
        "label": "High Wave",
        "combo": "SEL + Y · #26",
        "keys": ["SELECT", "Y"],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 26,
    },
    "face_wave": {
        "label": "Face Wave",
        "combo": "2× Y · #25",
        "keys": ["Y"],
        "mode": "double_click",
        "category": "arm",
        "arm_action_id": 25,
    },
    "turn_back_wave": {
        "label": "Turn & Wave",
        "combo": "Arm #1",
        "keys": ["SELECT", "Y"],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 1,
    },
    "shake_hand": {
        "label": "Shake Hand",
        "combo": "SEL + A · #27",
        "keys": ["SELECT", "A"],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 27,
    },
    "high_five": {
        "label": "High Five",
        "combo": "Arm #18",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 18,
    },
    "hug": {
        "label": "Hug",
        "combo": "Arm #19",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 19,
    },
    "clap": {
        "label": "Clap",
        "combo": "2× A · #17",
        "keys": ["A"],
        "mode": "double_click",
        "category": "arm",
        "arm_action_id": 17,
    },
    "heart": {
        "label": "Two-Hand Heart",
        "combo": "Arm #20",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 20,
    },
    "right_heart": {
        "label": "Right Heart",
        "combo": "Arm #21",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 21,
    },
    "hands_up": {
        "label": "Both Hands Up",
        "combo": "Arm #15",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 15,
    },
    "right_hand_up": {
        "label": "Right Hand Up",
        "combo": "2× B · #23",
        "keys": ["B"],
        "mode": "double_click",
        "category": "arm",
        "arm_action_id": 23,
    },
    "reject": {
        "label": "Reject",
        "combo": "SEL + X · #22",
        "keys": ["SELECT", "X"],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 22,
    },
    "two_hand_kiss": {
        "label": "Two-Hand Kiss",
        "combo": "Arm #11",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 11,
    },
    "left_kiss": {
        "label": "Left Kiss",
        "combo": "Arm #12",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 12,
    },
    "right_kiss": {
        "label": "Right Kiss",
        "combo": "2× X · #13",
        "keys": ["X"],
        "mode": "double_click",
        "category": "arm",
        "arm_action_id": 13,
    },
    "x_ray": {
        "label": "Ultraman Ray",
        "combo": "Arm #24",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 24,
    },
    "right_hand_on_heart": {
        "label": "Hand on Heart",
        "combo": "Arm #33",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 33,
    },
    "forward_push": {
        "label": "Forward Push",
        "combo": "Arm #36",
        "keys": [],
        "mode": "short",
        "category": "arm",
        "arm_action_id": 36,
    },
}


def _keys_to_mask(key_names: List[str]) -> int:
    mask = 0
    for k in key_names:
        mask |= RC_KEY_BITS.get(str(k).upper(), 0)
    return mask & 0xFFFF


class G1RemoteController:
    """Unitree G1 Remote Control backend (Virtual RC DDS + Direct G1 SDK RPC)."""

    def __init__(
        self,
        on_status_change: Optional[Callable[[Dict], None]] = None,
        estop_hook: Optional[Callable[[], None]] = None,
    ):
        self._lock = Lock()
        self._on_status_change = on_status_change
        self._estop_hook = estop_hook

        self._pub = None
        self._wc_ctor = None
        self._subscribers = []

        self._loco_client = None
        self._arm_client = None
        self._msc_client = None
        self._balance_toggle = 0

        self._sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
        self._sticks_updated_at = 0.0
        self._stick_transport = "rc"  # "rc" | "sdk"
        self._sdk_vel_active = False

        self._raw_keys = 0
        self._raw_key_names: List[str] = []
        self._raw_keys_updated_at = 0.0

        self._seq_keys = 0
        self._seq_id = 0
        self._seq_cancel = Event()
        self._active_command: Optional[Dict] = None
        self._last_command: Optional[Dict] = None

        self._arm_action_state = None
        self._motion_mode: Dict = {
            "name": None,
            "form": None,
            "is_dev_mode": False,
            "fsm_id": None,
            "fsm_name": None,
            "updated_at": 0.0,
        }
        self._started = False

    def init_dds(self):
        """Initialize rt/wirelesscontroller publisher and rt/arm/action/state subscriber."""
        try:
            from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
            from unitree_sdk2py.idl.default import unitree_go_msg_dds__WirelessController_
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_

            pub = ChannelPublisher("rt/wirelesscontroller", WirelessController_)
            pub.Init()
            self._pub = pub
            self._wc_ctor = unitree_go_msg_dds__WirelessController_
            print("  Remote Publisher : rt/wirelesscontroller")

            def _on_arm_state(msg):
                try:
                    parsed = json.loads(msg.data) if msg.data else None
                except Exception:
                    parsed = {"raw": str(msg.data)}
                with self._lock:
                    self._arm_action_state = parsed

            arm_sub = ChannelSubscriber("rt/arm/action/state", String_)
            arm_sub.Init(_on_arm_state, 10)
            self._subscribers.append(arm_sub)
            print("  Remote Subscribed: rt/arm/action/state")
        except Exception as exc:
            print(f"[G1RemoteControl] DDS init warning: {exc}")

    def start(self):
        with self._lock:
            if self._started:
                return
            self._started = True
        Thread(target=self._tx_loop, daemon=True, name="g1-rc-tx").start()
        Thread(target=self._mode_poll_loop, daemon=True, name="g1-mode-poll").start()

    def _ensure_loco_client(self):
        if self._loco_client is not None:
            return self._loco_client
        try:
            from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

            c = LocoClient()
            c.SetTimeout(2.5)
            c.Init()
            self._loco_client = c
            return c
        except Exception as exc:
            print(f"[G1RemoteControl] LocoClient init warning: {exc}")
            return None

    def _ensure_arm_client(self):
        if self._arm_client is not None:
            return self._arm_client
        try:
            from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient

            c = G1ArmActionClient()
            c.SetTimeout(2.5)
            c.Init()
            self._arm_client = c
            return c
        except Exception as exc:
            print(f"[G1RemoteControl] G1ArmActionClient init warning: {exc}")
            return None

    def _ensure_msc_client(self):
        if self._msc_client is not None:
            return self._msc_client
        try:
            from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
                MotionSwitcherClient,
            )

            c = MotionSwitcherClient()
            c.SetTimeout(2.5)
            c.Init()
            self._msc_client = c
            return c
        except Exception as exc:
            print(f"[G1RemoteControl] MotionSwitcherClient init warning: {exc}")
            return None

    def _emit_status(self):
        if self._on_status_change is not None:
            try:
                self._on_status_change(self.get_status())
            except Exception:
                pass

    def _mode_poll_loop(self):
        """Poll G1 FSM ID and MotionSwitcher mode every 2.5s."""
        while True:
            try:
                fsm_id = None
                mode_name = None
                mode_form = None
                is_dev = False

                msc = self._ensure_msc_client()
                if msc is not None:
                    code, data = msc.CheckMode()
                    if code == 0 and isinstance(data, dict):
                        mode_name = data.get("name") or ""
                        mode_form = data.get("form")
                        is_dev = mode_name == ""

                loco = self._ensure_loco_client()
                if loco is not None:
                    code, fid = loco.GetFsmId()
                    if code == 0 and fid is not None:
                        fsm_id = int(fid)

                fsm_name = G1_FSM_NAMES.get(fsm_id, f"FSM {fsm_id}") if fsm_id is not None else None
                display_mode = "Developer Mode" if is_dev else (
                    "Sports (AI)" if mode_name == "ai" else (mode_name or "Unknown")
                )

                changed = False
                with self._lock:
                    prev = self._motion_mode
                    if (
                        prev.get("fsm_id") != fsm_id
                        or prev.get("name") != display_mode
                        or prev.get("is_dev_mode") != is_dev
                    ):
                        changed = True
                    self._motion_mode = {
                        "name": display_mode,
                        "raw_name": mode_name,
                        "form": mode_form,
                        "is_dev_mode": is_dev,
                        "fsm_id": fsm_id,
                        "fsm_name": fsm_name,
                        "updated_at": time.time(),
                    }
                if changed:
                    self._emit_status()
            except Exception:
                pass
            time.sleep(2.5)

    def _write_frame(self, lx: float, ly: float, rx: float, ry: float, keys: int):
        if self._pub is None or self._wc_ctor is None:
            return
        try:
            msg = self._wc_ctor()
            msg.lx = float(lx)
            msg.ly = float(ly)
            msg.rx = float(rx)
            msg.ry = float(ry)
            msg.keys = int(keys) & 0xFFFF
            self._pub.Write(msg)
        except Exception as exc:
            print(f"[G1RemoteControl] publish error: {exc}")

    def _tx_loop(self):
        """50 Hz transmitter active only while sticks or keys are non-zero."""
        period = 0.02
        tail_zero_frames = 0
        last_sdk_vel_ts = 0.0

        while True:
            mono = time.monotonic()
            with self._lock:
                if self._sticks_updated_at > 0 and (mono - self._sticks_updated_at) > 0.6:
                    self._sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
                    self._sticks_updated_at = 0.0

                if (
                    self._raw_keys != 0
                    and self._raw_keys_updated_at > 0
                    and (mono - self._raw_keys_updated_at) > 6.0
                ):
                    self._raw_keys = 0
                    self._raw_key_names = []
                    self._raw_keys_updated_at = 0.0

                lx = self._sticks["lx"]
                ly = self._sticks["ly"]
                rx = self._sticks["rx"]
                ry = self._sticks["ry"]
                stick_transport = self._stick_transport
                keys = (self._seq_keys | self._raw_keys) & 0xFFFF

            sticks_active = (
                abs(lx) > 1e-3 or abs(ly) > 1e-3 or abs(rx) > 1e-3 or abs(ry) > 1e-3
            )
            # Always publish rt/wirelesscontroller when virtual sticks or RC keys are active:
            # G1 firmware > 8.6.0.0 drives via rt/wirelesscontroller across Regular (500/501),
            # Running (801/802), and Climb (812) modes (whereas LocoClient.SetVelocity is ignored in 802/812).
            rc_active = (keys != 0) or sticks_active

            if rc_active:
                self._write_frame(
                    lx if sticks_active else 0.0,
                    ly if sticks_active else 0.0,
                    rx if sticks_active else 0.0,
                    ry if sticks_active else 0.0,
                    keys,
                )
                tail_zero_frames = 8
            elif tail_zero_frames > 0:
                self._write_frame(0.0, 0.0, 0.0, 0.0, 0)
                tail_zero_frames -= 1

            # Also stop SDK velocity cleanly if previously active
            if not sticks_active and self._sdk_vel_active:
                self._sdk_vel_active = False
                loco = self._ensure_loco_client()
                if loco is not None:
                    try:
                        loco.StopMove()
                    except Exception:
                        pass

            time.sleep(period)

    def set_sticks(self, lx: float, ly: float, rx: float, ry: float, transport: str = "rc"):
        def _clamp(v):
            try:
                f = float(v)
            except (TypeError, ValueError):
                return 0.0
            if math.isnan(f) or math.isinf(f):
                return 0.0
            return max(-1.0, min(1.0, f))

        clx, cly, crx, cry = _clamp(lx), _clamp(ly), _clamp(rx), _clamp(ry)
        with self._lock:
            self._stick_transport = "sdk" if transport == "sdk" else "rc"
            self._sticks = {"lx": clx, "ly": cly, "rx": crx, "ry": cry}
            if any(abs(v) > 1e-3 for v in (clx, cly, crx, cry)):
                self._sticks_updated_at = time.monotonic()
            else:
                self._sticks_updated_at = 0.0

    def zero_sticks(self):
        with self._lock:
            self._sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
            self._sticks_updated_at = 0.0

    def set_raw_keys(self, key_names: List[str]):
        cleaned = [str(k).upper() for k in (key_names or []) if str(k).upper() in RC_KEY_BITS]
        mask = _keys_to_mask(cleaned)
        with self._lock:
            self._raw_keys = mask
            self._raw_key_names = cleaned
            self._raw_keys_updated_at = time.monotonic() if mask != 0 else 0.0
        return cleaned, mask

    def cancel_active(self):
        with self._lock:
            self._seq_id += 1
            self._seq_cancel.set()
            self._seq_keys = 0
            self._active_command = None
        self._emit_status()
        return True

    def trigger_estop(self):
        """Immediately stop XR teleop (if running), zero sticks, send L2+B on RC, and call LocoClient.Damp()."""
        if self._estop_hook is not None:
            try:
                self._estop_hook()
            except Exception:
                pass

        self.zero_sticks()
        self.set_raw_keys([])
        result = self.trigger_command("damping", transport="rc")

        def _rpc_damp():
            loco = self._ensure_loco_client()
            if loco is not None:
                try:
                    loco.Damp()
                except Exception as exc:
                    print(f"[G1RemoteControl] RPC Damp warning: {exc}")

        Thread(target=_rpc_damp, daemon=True).start()
        return result

    def enter_dev_mode(self) -> Dict:
        """Call MotionSwitcherClient.ReleaseMode() to enter Development / Low-Level SDK Mode."""
        msc = self._ensure_msc_client()
        if msc is None:
            return {"ok": False, "error": "MotionSwitcherClient unavailable"}
        try:
            code, _ = msc.ReleaseMode()
        except Exception as exc:
            return {"ok": False, "error": f"ReleaseMode RPC error: {exc}"}

        if code != 0:
            return {"ok": False, "error": f"ReleaseMode returned code {code}"}

        with self._lock:
            self._motion_mode["is_dev_mode"] = True
            self._motion_mode["name"] = "Developer Mode"
            self._last_command = {
                "id": "dev_mode",
                "label": "Enter Development Mode",
                "combo": "MotionSwitcher.ReleaseMode()",
                "transport": "sdk",
                "status": "ok",
                "timestamp": time.time(),
            }
        self._emit_status()
        return {
            "ok": True,
            "message": "Entered Development Mode (motion control released).",
            "motion_mode": self.get_status()["motion_mode"],
        }

    def trigger_command(self, cmd_id: str, transport: str = "sdk") -> Dict:
        spec = G1_RC_COMMANDS.get(cmd_id)
        if spec is None:
            return {"ok": False, "error": f"Unknown G1 RC command: {cmd_id}"}

        # Use Direct G1 SDK RPC when requested OR when command has no RC key combo
        use_sdk = (transport == "sdk") or (not spec.get("keys"))

        if use_sdk and "arm_action_id" in spec:
            action_id = spec["arm_action_id"]
            arm = self._ensure_arm_client()
            if arm is None:
                return {"ok": False, "error": "G1ArmActionClient unavailable"}
            try:
                code = arm.ExecuteAction(action_id)
            except Exception as exc:
                return {"ok": False, "error": f"G1ArmActionClient error: {exc}"}
            with self._lock:
                self._last_command = {
                    "id": cmd_id,
                    "label": spec["label"],
                    "combo": f"G1 ArmAction #{action_id}",
                    "transport": "sdk",
                    "status": "ok" if code == 0 else f"code {code}",
                    "timestamp": time.time(),
                }
            self._emit_status()
            return {
                "ok": code == 0,
                "command": cmd_id,
                "label": spec["label"],
                "combo": f"G1 ArmAction #{action_id}",
                "transport": "sdk",
                "code": code,
                "error": None if code == 0 else f"G1ArmActionClient returned code {code}",
            }

        if use_sdk and "loco_rpc" in spec:
            rpc_name = spec["loco_rpc"]
            loco = self._ensure_loco_client()
            if loco is None:
                return {"ok": False, "error": "LocoClient unavailable"}
            try:
                if rpc_name == "damp":
                    code = loco.SetFsmId(1)
                elif rpc_name == "zero_torque":
                    code = loco.SetFsmId(0)
                elif rpc_name == "lock_stand":
                    code = loco.SetFsmId(4)
                elif rpc_name == "squat_stand":
                    code = loco.SetFsmId(706)
                elif rpc_name == "lie_stand":
                    code = loco.SetFsmId(702)
                elif rpc_name == "sit":
                    code = loco.SetFsmId(3)
                elif rpc_name == "start":
                    code = loco.SetFsmId(500)
                elif rpc_name == "start_3dof":
                    code = loco.SetFsmId(501)
                elif rpc_name == "run_mode":
                    code = loco.SetFsmId(801)
                elif rpc_name == "climb_mode":
                    code = loco.SetFsmId(812)
                elif rpc_name == "high_stand":
                    code = loco.SetStandHeight((1 << 32) - 1)
                elif rpc_name == "low_stand":
                    code = loco.SetStandHeight(0)
                elif rpc_name == "stop_move":
                    self.zero_sticks()
                    code = loco.SetVelocity(0.0, 0.0, 0.0, 1.0)
                elif rpc_name == "balance_toggle":
                    self._balance_toggle = 1 - self._balance_toggle
                    code = loco.SetBalanceMode(self._balance_toggle)
                else:
                    code = -1
            except Exception as exc:
                return {"ok": False, "error": f"LocoClient RPC error: {exc}"}

            with self._lock:
                self._last_command = {
                    "id": cmd_id,
                    "label": spec["label"],
                    "combo": f"G1 Loco.{rpc_name}()",
                    "transport": "sdk",
                    "status": "ok" if code == 0 else f"code {code}",
                    "timestamp": time.time(),
                }
            self._emit_status()
            return {
                "ok": code == 0,
                "command": cmd_id,
                "label": spec["label"],
                "combo": f"G1 Loco.{rpc_name}()",
                "transport": "sdk",
                "code": code,
                "error": None if code == 0 else f"LocoClient returned code {code}",
            }

        # Virtual RC sequence over rt/wirelesscontroller
        keys = spec.get("keys") or []
        if not keys:
            return {"ok": False, "error": f"Command '{cmd_id}' requires SDK RPC transport."}

        mode = spec.get("mode", "short")
        if mode == "double_click":
            m = _keys_to_mask(keys)
            stages = [(m, 0.10), (0, 0.10), (m, 0.10), (0, 0.14)]
        else:
            hold_sec = 0.26
            if mode == "long_2s":
                hold_sec = 2.30
            elif mode == "long_5s":
                hold_sec = 5.30
            if len(keys) >= 2:
                mod_mask = _keys_to_mask(keys[:-1])
                full_mask = _keys_to_mask(keys)
                stages = [(mod_mask, 0.08), (full_mask, hold_sec), (0, 0.14)]
            else:
                full_mask = _keys_to_mask(keys)
                stages = [(full_mask, hold_sec), (0, 0.14)]

        total_dur = sum(d for _, d in stages)

        with self._lock:
            self._seq_id += 1
            my_seq_id = self._seq_id
            self._seq_cancel.set()
            cancel_ev = Event()
            self._seq_cancel = cancel_ev
            self._active_command = {
                "id": cmd_id,
                "label": spec["label"],
                "combo": spec["combo"],
                "mode": mode,
                "duration": round(total_dur, 2),
                "elapsed": 0.0,
                "progress": 0.0,
                "started_at": time.time(),
            }
        self._emit_status()

        def _runner():
            t_start = time.monotonic()
            cancelled = False
            last_emit = 0.0
            try:
                for mask, dur in stages:
                    stage_end = time.monotonic() + dur
                    with self._lock:
                        if self._seq_id != my_seq_id:
                            cancelled = True
                            break
                        self._seq_keys = mask
                    while time.monotonic() < stage_end:
                        if cancel_ev.is_set():
                            cancelled = True
                            break
                        elapsed = time.monotonic() - t_start
                        with self._lock:
                            if self._seq_id == my_seq_id and self._active_command is not None:
                                self._active_command["elapsed"] = round(elapsed, 2)
                                self._active_command["progress"] = round(
                                    min(1.0, elapsed / total_dur), 3
                                )
                        if (elapsed - last_emit) >= 0.15:
                            last_emit = elapsed
                            self._emit_status()
                        time.sleep(0.02)
                    if cancelled:
                        break
            finally:
                with self._lock:
                    if self._seq_id == my_seq_id:
                        self._seq_keys = 0
                        self._active_command = None
                        self._last_command = {
                            "id": cmd_id,
                            "label": spec["label"],
                            "combo": spec["combo"],
                            "transport": "rc",
                            "status": "cancelled" if cancelled else "sent",
                            "timestamp": time.time(),
                        }
                self._emit_status()

        Thread(target=_runner, daemon=True, name=f"g1-rc-{cmd_id}").start()
        return {
            "ok": True,
            "command": cmd_id,
            "label": spec["label"],
            "combo": spec["combo"],
            "mode": mode,
            "duration": round(total_dur, 2),
            "transport": "rc",
        }

    def get_status(self) -> Dict:
        with self._lock:
            return {
                "available": True,
                "dds_publisher_ready": self._pub is not None,
                "motion_mode": dict(self._motion_mode),
                "active_command": dict(self._active_command) if self._active_command else None,
                "last_command": dict(self._last_command) if self._last_command else None,
                "sticks": dict(self._sticks),
                "stick_transport": self._stick_transport,
                "raw_keys": list(self._raw_key_names),
                "arm_action": (
                    dict(self._arm_action_state)
                    if isinstance(self._arm_action_state, dict)
                    else self._arm_action_state
                ),
            }
