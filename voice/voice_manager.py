"""
On-Robot Voice Control Manager (PC2).

Coordinates:
  - OnboardAudioInput (G1 UDP multicast 239.168.123.161:5555 or ALSA USB mic)
  - OfflineASREngine (Silero VAD + sherpa-onnx + fast "stop" detection)
  - CommandParser (all 13 commands + fuzzy/number handling)
  - MotionPrimitives (closed-loop step & turn control)
  - MissionRunner (start/pause/continue mission, place waypoint, go to waypoint x)
  - BaseRobotController (stop, wave, get up, lie down)
  - OnboardVoiceFeedback (G1 AudioClient TTS + LED / local TTS fallback)
"""

import collections
import threading
import time
from typing import Callable, Dict, Optional, Tuple

from robots.base import BaseRobotController
from voice.asr_engine import OfflineASREngine
from voice.audio_input import OnboardAudioInput
from voice.command_parser import VoiceIntent, parse_voice_command
from voice.feedback import (
    LED_EXECUTING,
    LED_IDLE,
    LED_LISTENING,
    LED_PAUSED,
    LED_STOPPED,
    OnboardVoiceFeedback,
)
from voice.motion_primitives import MotionPrimitives


class OnboardVoiceManager:
    """Runs 100% on the robot PC2; Web UI only observes status and toggles settings."""

    def __init__(
        self,
        robot: BaseRobotController,
        mission_runner=None,
        obstacle_check: Optional[Callable[[str], Tuple[bool, float]]] = None,
        interface: str = "eth0",
        enabled: bool = True,
        wake_word_enabled: bool = True,
        confirm_lie_down: bool = True,
        auto_enter_walk: bool = False,
        on_status_change: Optional[Callable[[Dict], None]] = None,
        on_voice_event: Optional[Callable[[Dict], None]] = None,
    ):
        self.robot = robot
        self.mission_runner = mission_runner
        self.interface = interface
        self.enabled = enabled
        self.confirm_lie_down = confirm_lie_down
        self.auto_enter_walk = auto_enter_walk
        self.step_length_m = robot.profile.nav_limits.step_length_m
        self.default_turn_deg = 90.0
        self.muted = False

        self.on_status_change = on_status_change
        self.on_voice_event = on_voice_event

        self._lock = threading.RLock()
        self._pending_confirm_action: Optional[str] = None
        self._pending_confirm_until = 0.0
        self._history = collections.deque(maxlen=40)
        self._last_intent: Optional[Dict] = None
        self._last_result: Optional[str] = None

        self.feedback = OnboardVoiceFeedback(
            use_g1_audio_client=robot.profile.supports_g1_audio_multicast,
            on_tts_start=self._on_tts_start,
        )
        self.asr = OfflineASREngine(
            wake_word_enabled=wake_word_enabled,
            on_transcript=self._on_asr_transcript,
            on_fast_stop=self._on_fast_stop,
            on_wake=self._on_wake,
        )
        self.audio_in = OnboardAudioInput(
            source="auto",
            interface=interface,
            prefer_g1_multicast=robot.profile.supports_g1_audio_multicast,
            on_audio_chunk=self._on_audio_chunk,
            on_dds_transcript=self._on_dds_transcript,
        )
        self.motion = MotionPrimitives(
            robot=robot,
            obstacle_check=obstacle_check,
            on_event=self._on_motion_event,
        )

    def start(self):
        """Initialize offline ASR, audio feedback, and start listening on the robot."""
        self.feedback.init()
        asr_ok = self.asr.init_models()
        if asr_ok:
            print("  [Voice] Offline sherpa-onnx ASR + VAD ready on robot PC2")
        else:
            print(f"  [Voice] ASR init warning: {self.asr.get_status().get('error')}")
        if self.enabled:
            self.audio_in.start()
            self.feedback.set_led(LED_IDLE)
        self._emit_status()

    def stop(self):
        self.motion.cancel()
        self.audio_in.stop()
        self.feedback.stop()

    def _on_tts_start(self, duration_sec: float):
        self.asr.mute_for_tts(duration_sec)

    def _on_audio_chunk(self, samples):
        if self.muted or not self.enabled:
            return
        self.asr.feed_audio(samples)

    def _on_wake(self, wake_word: str):
        self.feedback.set_led(LED_LISTENING)
        self._record_event("wake", wake_word, True, f"Wake word heard: '{wake_word}'")
        self._emit_status()

    def _on_fast_stop(self, raw_text: str):
        # Immediate Priority 0 emergency stop before utterance even ends
        intent = VoiceIntent(action="stop", raw_text=raw_text, normalized_text="stop", priority=0)
        self.execute_intent(intent)

    def _on_dds_transcript(self, text: str):
        if self.muted or not self.enabled:
            return
        self._on_asr_transcript(text, active=True)

    def _on_asr_transcript(self, raw_text: str, active: bool):
        if self.muted or not self.enabled:
            return
        if not active:
            self._record_event("heard_idle", raw_text, False, "Ignored (waiting for wake word)")
            return
        self.handle_text(raw_text)

    def _on_motion_event(self, kind: str, msg: str):
        if kind == "obstacle_stop":
            self.feedback.set_led(LED_PAUSED)
            self.feedback.speak("Obstacle ahead, stopping")
        self._record_event(kind, "", True, msg)
        self._emit_status()

    def handle_text(self, raw_text: str) -> Dict:
        """Parse and execute a spoken (or test-injected) command string."""
        intent = parse_voice_command(raw_text)
        if intent is None:
            self._record_event("unmatched", raw_text, False, f"Unrecognized: '{raw_text}'")
            self._emit_status()
            return {"ok": False, "raw_text": raw_text, "error": "Unrecognized voice command"}
        return self.execute_intent(intent)

    def execute_intent(self, intent: VoiceIntent) -> Dict:
        """Execute a parsed VoiceIntent safely on the robot."""
        action = intent.action
        params = intent.params
        ok = False
        msg = ""
        spoken = ""

        # --- Priority 0: STOP ---
        if action == "stop":
            self._pending_confirm_action = None
            self.motion.cancel()
            if self.mission_runner is not None:
                self.mission_runner.pause_mission(reason="voice_stop")
            self.robot.stop_move()
            self.feedback.set_led(LED_STOPPED)
            ok, msg, spoken = True, "Stopped all motion and paused mission", "Stopping"

        # --- Safety Confirmation ---
        elif action == "confirm":
            with self._lock:
                pending = self._pending_confirm_action if time.monotonic() < self._pending_confirm_until else None
                self._pending_confirm_action = None
            if pending == "lie_down":
                ok, msg = self._do_lie_down()
                spoken = "Lying down" if ok else msg
            else:
                ok, msg, spoken = False, "Nothing pending confirmation", ""

        # --- Move Forward X Steps ---
        elif action == "move_forward":
            steps = int(params.get("steps", 1))
            if self.mission_runner is not None and self.mission_runner.is_running():
                self.mission_runner.pause_mission(reason="voice_override")
            ok, msg = self.motion.move_steps(
                steps=steps,
                forward=True,
                step_length_m=self.step_length_m,
                auto_enter_walk=self.auto_enter_walk,
            )
            spoken = f"Moving forward {steps} {'step' if steps == 1 else 'steps'}" if ok else msg

        # --- Move Back [X Steps] ---
        elif action == "move_back":
            steps = int(params.get("steps", 1))
            if self.mission_runner is not None and self.mission_runner.is_running():
                self.mission_runner.pause_mission(reason="voice_override")
            ok, msg = self.motion.move_steps(
                steps=steps,
                forward=False,
                step_length_m=self.step_length_m,
                auto_enter_walk=self.auto_enter_walk,
            )
            spoken = f"Moving back {steps} {'step' if steps == 1 else 'steps'}" if ok else msg

        # --- Turn Right / Turn Left ---
        elif action in ("turn_right", "turn_left"):
            left = action == "turn_left"
            angle = float(params.get("angle_deg", self.default_turn_deg))
            if self.mission_runner is not None and self.mission_runner.is_running():
                self.mission_runner.pause_mission(reason="voice_override")
            ok, msg = self.motion.turn_degrees(
                angle_deg=angle,
                left=left,
                auto_enter_walk=self.auto_enter_walk,
            )
            spoken = f"Turning {'left' if left else 'right'}" if ok else msg

        # --- Mission Commands ---
        elif action == "start_mission":
            if self.mission_runner is None:
                ok, msg = False, "Navigation mission runner not available"
            else:
                self.motion.cancel()
                ok, msg = self.mission_runner.run_mission(params.get("mission_ref"))
            spoken = "Starting mission" if ok else msg

        elif action == "pause_mission":
            if self.mission_runner is None:
                ok, msg = False, "Navigation mission runner not available"
            else:
                ok, msg = self.mission_runner.pause_mission(reason="voice")
            self.feedback.set_led(LED_PAUSED)
            spoken = "Mission paused" if ok else msg

        elif action == "continue_mission":
            if self.mission_runner is None:
                ok, msg = False, "Navigation mission runner not available"
            else:
                self.motion.cancel()
                ok, msg = self.mission_runner.continue_mission()
            spoken = "Continuing mission" if ok else msg

        elif action == "place_waypoint":
            if self.mission_runner is None:
                ok, msg = False, "Navigation map store not available"
            else:
                ok, msg, wp = self.mission_runner.drop_waypoint_here(name=params.get("name"))
                if ok and wp is not None:
                    spoken = f"Waypoint {wp.get('index', '')} saved"
            if not spoken:
                spoken = msg

        elif action == "goto_waypoint":
            if self.mission_runner is None:
                ok, msg = False, "Navigation mission runner not available"
            else:
                self.motion.cancel()
                wp_ref = params.get("wp_ref", "")
                ok, msg = self.mission_runner.goto_waypoint(wp_ref)
                spoken = f"Going to waypoint {wp_ref}" if ok else msg

        # --- Gestures & Posture ---
        elif action == "say_hello":
            self.motion.cancel()
            ok, msg = self.robot.wave_hello()
            spoken = "Hello! Nice to meet you." if ok else msg

        elif action == "get_up":
            self.motion.cancel()
            if self.mission_runner is not None and self.mission_runner.is_running():
                self.mission_runner.pause_mission(reason="voice_posture")
            ok, msg = self.robot.stand_up()
            spoken = "Standing up" if ok else msg

        elif action == "lie_down":
            if self.confirm_lie_down:
                with self._lock:
                    self._pending_confirm_action = "lie_down"
                    self._pending_confirm_until = time.monotonic() + 7.0
                self.asr.extend_wake_window()
                ok, msg = True, "Awaiting confirmation: say 'confirm lie down' within 7s"
                spoken = "Say confirm lie down to proceed"
            else:
                ok, msg = self._do_lie_down()
                spoken = "Lying down" if ok else msg

        if ok and action not in ("stop", "pause_mission"):
            self.feedback.set_led(LED_EXECUTING)
        if spoken:
            self.feedback.speak(spoken)

        with self._lock:
            self._last_intent = intent.to_dict()
            self._last_result = msg

        self._record_event(action, intent.raw_text, ok, msg, params=params)
        self._emit_status()
        return {"ok": ok, "intent": intent.to_dict(), "message": msg}

    def _do_lie_down(self) -> Tuple[bool, str]:
        self.motion.cancel()
        if self.mission_runner is not None and self.mission_runner.is_running():
            self.mission_runner.pause_mission(reason="voice_lie_down")
        self.robot.stop_move()
        return self.robot.lie_down()

    def update_config(self, cfg: Dict) -> Dict:
        with self._lock:
            if "muted" in cfg:
                self.muted = bool(cfg["muted"])
            if "wake_word_enabled" in cfg:
                self.asr.wake_word_enabled = bool(cfg["wake_word_enabled"])
            if "confirm_lie_down" in cfg:
                self.confirm_lie_down = bool(cfg["confirm_lie_down"])
            if "auto_enter_walk" in cfg:
                self.auto_enter_walk = bool(cfg["auto_enter_walk"])
            if "step_length_m" in cfg:
                self.step_length_m = max(0.15, min(0.80, float(cfg["step_length_m"])))
            if "default_turn_deg" in cfg:
                self.default_turn_deg = max(15.0, min(180.0, float(cfg["default_turn_deg"])))
            if "mic_source" in cfg and cfg["mic_source"] in ("auto", "g1_multicast", "alsa"):
                if cfg["mic_source"] != self.audio_in.requested_source:
                    self.audio_in.stop()
                    self.audio_in.requested_source = cfg["mic_source"]
                    if self.enabled:
                        self.audio_in.start()
        self._emit_status()
        return self.get_status()

    def get_status(self) -> Dict:
        with self._lock:
            return {
                "enabled": self.enabled,
                "muted": self.muted,
                "confirm_lie_down": self.confirm_lie_down,
                "auto_enter_walk": self.auto_enter_walk,
                "step_length_m": round(self.step_length_m, 2),
                "default_turn_deg": round(self.default_turn_deg, 1),
                "active_motion": self.motion.active_motion(),
                "pending_confirm": (
                    self._pending_confirm_action
                    if time.monotonic() < self._pending_confirm_until
                    else None
                ),
                "last_intent": self._last_intent,
                "last_result": self._last_result,
                "asr": self.asr.get_status(),
                "audio": self.audio_in.get_status(),
                "feedback": self.feedback.get_status(),
                "history": list(self._history),
            }

    def _record_event(self, event_type: str, text: str, ok: bool, message: str, params: Optional[Dict] = None):
        entry = {
            "ts": time.time(),
            "type": event_type,
            "text": text,
            "ok": ok,
            "message": message,
            "params": params or {},
        }
        with self._lock:
            self._history.appendleft(entry)
        if self.on_voice_event is not None:
            try:
                self.on_voice_event(entry)
            except Exception:
                pass

    def _emit_status(self):
        if self.on_status_change is not None:
            try:
                self.on_status_change(self.get_status())
            except Exception:
                pass
