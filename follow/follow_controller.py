"""
20 Hz On-Robot "Follow Me" Controller for Unitree humanoids (G1, H2, H2-X, R1).

Behavior:
  - Targets the closest human in the head camera FoV (via PersonDetector + ClosestTargetTracker)
  - Holds a smooth standoff distance of ~1.20 m (configurable 0.80 - 2.50 m)
  - Uses LiDAR bearing fusion (Livox MID-360) -> D435i depth -> monocular pinhole fallback
  - Masks the tracked person's own LiDAR cluster out of obstacle checks while enforcing
    strict critical stop / caution slowdown on all other obstacles
  - Instantly halted by Priority 0 voice "stop", manual RC Drive Pad input, E-Stop/Damping,
    mission start, or Web UI Stop
"""

import math
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np

from follow.distance_estimator import DistanceEstimate, DistanceEstimator
from follow.person_detector import PersonDetection, PersonDetector
from follow.target_tracker import ClosestTargetTracker, TrackedTarget
from robots.base import BaseRobotController


class FollowMeController:
    """Thread-safe 20 Hz Follow Me controller with background vision thread."""

    def __init__(
        self,
        robot: BaseRobotController,
        camera=None,
        lidar=None,
        avoider=None,
        mission_runner=None,
        detector: Optional[PersonDetector] = None,
        estimator: Optional[DistanceEstimator] = None,
        target_distance_m: float = 1.20,
        deadband_m: float = 0.15,
        max_speed_mps: float = 0.45,
        max_omega_rps: float = 0.55,
        allow_backup: bool = False,
        auto_enter_walk: bool = False,
        on_status_change: Optional[Callable[[Dict], None]] = None,
        on_event: Optional[Callable[[str, str], None]] = None,
    ):
        self.robot = robot
        self.camera = camera
        self.lidar = lidar
        self.avoider = avoider
        self.mission_runner = mission_runner
        self.detector = detector or PersonDetector()
        self.estimator = estimator or DistanceEstimator()
        self.tracker = ClosestTargetTracker(estimator=self.estimator)

        lim = robot.profile.nav_limits
        self.target_distance_m = float(target_distance_m)
        self.deadband_m = float(deadband_m)
        self.max_speed_mps = min(float(max_speed_mps), float(lim.max_vx))
        self.max_omega_rps = min(float(max_omega_rps), float(lim.max_omega))
        self.allow_backup = bool(allow_backup)
        self.auto_enter_walk = bool(auto_enter_walk)

        self.on_status_change = on_status_change
        self.on_event = on_event

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._det_thread: Optional[threading.Thread] = None
        self._ctrl_thread: Optional[threading.Thread] = None

        self._active = False
        self._state = "idle"  # idle | acquiring | following | holding | searching | lost_paused | blocked
        self._target: Optional[TrackedTarget] = None
        self._candidates: List[Tuple[PersonDetection, DistanceEstimate]] = []
        self._last_cmd = (0.0, 0.0, 0.0)
        self._last_det_fps = 0.0
        self._last_det_ts = 0.0
        self._last_error: Optional[str] = None
        self._obstacle_zone = "clear"
        self._min_non_target_obs_m = 99.0
        self._search_started_ts = 0.0
        self._search_accum_yaw = 0.0
        self._announced_lost = False
        self._last_emit_ts = 0.0

    def is_running(self) -> bool:
        with self._lock:
            return self._active

    def start(self, target_distance_m: Optional[float] = None, auto_enter_walk: Optional[bool] = None) -> Tuple[bool, str]:
        """Start Follow Me mode safely."""
        if target_distance_m is not None:
            self.update_config({"target_distance_m": target_distance_m})

        use_auto_walk = self.auto_enter_walk if auto_enter_walk is None else bool(auto_enter_walk)
        ok, msg = self.robot.ensure_walk_ready(auto_enter_walk=use_auto_walk)
        if not ok:
            with self._lock:
                self._last_error = msg
            return False, msg

        if self.camera is None:
            err = "Camera manager is not available"
            with self._lock:
                self._last_error = err
            return False, err

        # Pause any active waypoint mission so Follow Me has exclusive locomotion ownership
        if self.mission_runner is not None and self.mission_runner.is_running():
            self.mission_runner.pause_mission(reason="follow_me")

        # Initialize detector eagerly (fast if already loaded)
        if not self.detector.init():
            err = self.detector.error or "Person detector unavailable"
            with self._lock:
                self._last_error = err
            return False, err

        with self._lock:
            if self._active:
                return True, f"Already following (target {self.target_distance_m:.2f} m)"
            self._stop_event.clear()
            self.tracker.reset()
            self._active = True
            self._state = "acquiring"
            self._target = None
            self._candidates = []
            self._last_cmd = (0.0, 0.0, 0.0)
            self._last_error = None
            self._obstacle_zone = "clear"
            self._min_non_target_obs_m = 99.0
            self._search_started_ts = 0.0
            self._search_accum_yaw = 0.0
            self._announced_lost = False

            self._det_thread = threading.Thread(
                target=self._detection_loop, name="follow-detect", daemon=True
            )
            self._ctrl_thread = threading.Thread(
                target=self._control_loop, name="follow-ctrl", daemon=True
            )
            self._det_thread.start()
            self._ctrl_thread.start()

        self._emit_status()
        return True, f"Follow Me active (target {self.target_distance_m:.2f} m)"

    def stop(self, reason: str = "stopped") -> Tuple[bool, str]:
        """Immediately halt Follow Me mode and send zero velocity to the robot."""
        with self._lock:
            was_active = self._active
            self._active = False
            self._state = "idle"
            self._last_cmd = (0.0, 0.0, 0.0)
            self._target = None
            self._candidates = []
            det_t = self._det_thread
            ctrl_t = self._ctrl_thread
            self._det_thread = None
            self._ctrl_thread = None
            self._stop_event.set()

        if was_active:
            self.robot.stop_move()

        cur = threading.current_thread()
        for t in (ctrl_t, det_t):
            if t is not None and t.is_alive() and t is not cur:
                t.join(timeout=1.5)

        if was_active:
            self.robot.stop_move()
            self._emit_status()
            return True, f"Follow Me stopped ({reason})"
        return True, "Follow Me was already idle"

    def update_config(self, cfg: Dict) -> Dict:
        lim = self.robot.profile.nav_limits
        with self._lock:
            if "target_distance_m" in cfg:
                self.target_distance_m = max(0.80, min(2.50, float(cfg["target_distance_m"])))
            if "deadband_m" in cfg:
                self.deadband_m = max(0.05, min(0.40, float(cfg["deadband_m"])))
            if "max_speed_mps" in cfg:
                self.max_speed_mps = max(0.0, min(float(lim.max_vx), float(cfg["max_speed_mps"])))
            if "max_omega_rps" in cfg:
                self.max_omega_rps = max(0.10, min(float(lim.max_omega), float(cfg["max_omega_rps"])))
            if "allow_backup" in cfg:
                self.allow_backup = bool(cfg["allow_backup"])
            if "auto_enter_walk" in cfg:
                self.auto_enter_walk = bool(cfg["auto_enter_walk"])
        self._emit_status()
        return self.get_status()

    def get_status(self) -> Dict:
        with self._lock:
            return {
                "active": self._active,
                "state": self._state,
                "target": self._target.to_dict() if self._target is not None else None,
                "humans_in_view": len(self._candidates),
                "cmd_vel": {
                    "vx": round(self._last_cmd[0], 3),
                    "vy": round(self._last_cmd[1], 3),
                    "omega": round(self._last_cmd[2], 3),
                },
                "detector_backend": self.detector.backend,
                "detector_fps": round(self._last_det_fps, 1),
                "obstacle_zone": self._obstacle_zone,
                "min_obstacle_m": round(self._min_non_target_obs_m, 2) if self._min_non_target_obs_m < 50 else None,
                "config": {
                    "target_distance_m": round(self.target_distance_m, 2),
                    "deadband_m": round(self.deadband_m, 2),
                    "max_speed_mps": round(self.max_speed_mps, 2),
                    "max_omega_rps": round(self.max_omega_rps, 2),
                    "allow_backup": self.allow_backup,
                    "auto_enter_walk": self.auto_enter_walk,
                },
                "error": self._last_error,
            }

    # ---------------- Pure Control Law (Unit-Testable) ----------------
    def filter_non_target_obstacles(
        self,
        obs_xy: np.ndarray,
        target: Optional[TrackedTarget],
    ) -> np.ndarray:
        """Mask out LiDAR points belonging to the locked human's own body cluster."""
        if obs_xy is None or len(obs_xy) == 0 or target is None:
            return obs_xy if obs_xy is not None else np.zeros((0, 2), dtype=np.float32)

        angles = np.arctan2(obs_xy[:, 1], obs_xy[:, 0])
        dists = np.hypot(obs_xy[:, 0], obs_xy[:, 1])
        ang_diff = np.abs(np.arctan2(np.sin(angles - target.bearing_rad), np.cos(angles - target.bearing_rad)))
        is_target = (ang_diff < math.radians(13.0)) & (np.abs(dists - target.distance_m) < 0.45)
        return obs_xy[~is_target]

    def compute_follow_command(
        self,
        tracker_state: str,
        target: Optional[TrackedTarget],
        obs_xy: np.ndarray,
        rear_clear: bool = True,
        dt: float = 0.05,
        now: Optional[float] = None,
    ) -> Tuple[str, float, float, float, str, float]:
        """
        Compute safe (follow_state, vx, vy, omega, obs_zone, min_obs_m).
        Applies target standoff (~1.2 m), turn-in-place stability, slew-rate limits,
        and target-masked obstacle safety checks.
        """
        ts = time.monotonic() if now is None else float(now)
        dt = max(0.01, min(0.25, float(dt)))
        lim = self.robot.profile.nav_limits

        # Evaluate non-target front obstacles
        non_target_obs = self.filter_non_target_obstacles(obs_xy, target)
        min_front = 99.0
        if len(non_target_obs) > 0:
            ang = np.arctan2(non_target_obs[:, 1], non_target_obs[:, 0])
            front = np.abs(ang) < math.radians(48.0)
            if np.any(front):
                min_front = float(np.min(np.hypot(non_target_obs[front, 0], non_target_obs[front, 1])))

        if min_front <= lim.critical_stop_dist:
            obs_zone = "blocked"
        elif min_front <= lim.caution_dist:
            obs_zone = "caution"
        else:
            obs_zone = "clear"

        raw_vx = 0.0
        raw_vy = 0.0
        raw_omega = 0.0
        out_state = tracker_state

        if tracker_state == "tracking" and target is not None:
            self._search_started_ts = 0.0
            self._search_accum_yaw = 0.0
            self._announced_lost = False

            d = target.distance_m
            theta = target.bearing_rad
            d_star = self.target_distance_m
            db = self.deadband_m

            # Heading control (with 6 deg deadband)
            if abs(theta) >= math.radians(6.0):
                raw_omega = max(-self.max_omega_rps, min(self.max_omega_rps, 0.90 * theta))

            # Distance control around target_distance_m (default 1.20 m)
            if d > d_star + db:
                err = d - d_star
                raw_vx = max(0.0, min(self.max_speed_mps, 0.45 * err))
                out_state = "following"
            elif d < d_star - db:
                if self.allow_backup and d < max(0.65, d_star - 0.35) and rear_clear:
                    raw_vx = -min(0.12, float(lim.max_vx_back))
                    out_state = "following"
                else:
                    raw_vx = 0.0
                    out_state = "holding"
            else:
                raw_vx = 0.0
                out_state = "holding"

            # Biped stability: turn in place first if human is > 35 deg off-center
            if abs(theta) > math.radians(35.0):
                raw_vx = 0.0
                if abs(raw_omega) > 0.01:
                    out_state = "following"

            # Non-target obstacle gating
            if obs_zone == "blocked" and raw_vx > 0.0:
                raw_vx = 0.0
                out_state = "blocked"
            elif obs_zone == "caution" and raw_vx > 0.0:
                scale = max(
                    0.25,
                    (min_front - lim.critical_stop_dist) / max(0.1, lim.caution_dist - lim.critical_stop_dist),
                )
                raw_vx *= scale

        elif tracker_state == "searching" and target is not None:
            if self._search_started_ts <= 0.0:
                self._search_started_ts = ts
            elapsed = ts - self._search_started_ts
            raw_vx = 0.0
            # Coast 0.6s, then gently rotate up to 45 deg toward last seen direction
            if 0.6 <= elapsed < 4.0 and abs(self._search_accum_yaw) < math.radians(45.0):
                direction = 1.0 if target.bearing_rad >= 0.0 else -1.0
                raw_omega = direction * min(0.25, self.max_omega_rps)
                self._search_accum_yaw += raw_omega * dt
            else:
                raw_omega = 0.0
            out_state = "searching"

        elif tracker_state == "lost_paused":
            raw_vx, raw_vy, raw_omega = 0.0, 0.0, 0.0
            out_state = "lost_paused"
        else:
            raw_vx, raw_vy, raw_omega = 0.0, 0.0, 0.0
            out_state = "acquiring"

        # Acceleration slew-rate limiting for smooth humanoid gait
        prev_vx, _, prev_omega = self._last_cmd
        max_dv = 0.40 * dt
        max_dw = 0.80 * dt
        # Allow instant deceleration to zero on stop/blocked for safety
        if raw_vx == 0.0 and obs_zone == "blocked":
            vx = 0.0
        else:
            vx = prev_vx + max(-max_dv, min(max_dv, raw_vx - prev_vx))
        omega = prev_omega + max(-max_dw, min(max_dw, raw_omega - prev_omega))
        if abs(vx) < 0.01:
            vx = 0.0
        if abs(omega) < 0.01:
            omega = 0.0

        return out_state, vx, raw_vy, omega, obs_zone, min_front

    # ---------------- Background Loops ----------------
    def _detection_loop(self):
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            try:
                jpeg = self.camera.fetch_frame(max_age=0.08) if self.camera is not None else None
                if jpeg is None:
                    time.sleep(0.15)
                    continue

                _, dets = self.detector.detect_jpeg(jpeg)
                lidar_pts = None
                if self.lidar is not None:
                    lidar_pts = self.lidar.get_latest_scan_body(z_min=0.35, z_max=1.65)

                now = time.monotonic()
                dt = max(0.01, now - t0)
                inst_fps = 1.0 / dt

                with self._lock:
                    if not self._active:
                        break
                    t_state, t_target = self.tracker.update(
                        dets, lidar_points_body=lidar_pts, now=now
                    )
                    self._target = t_target
                    self._candidates = list(self.tracker.all_candidates)
                    self._last_det_ts = now
                    self._last_det_fps = (
                        0.7 * self._last_det_fps + 0.3 * inst_fps
                        if self._last_det_fps > 0
                        else inst_fps
                    )
                    if t_state == "lost_paused" and not self._announced_lost:
                        self._announced_lost = True
                        notify_lost = True
                    else:
                        notify_lost = False

                if notify_lost and self.on_event is not None:
                    try:
                        self.on_event("follow_lost", "I lost sight of you, pausing follow mode")
                    except Exception:
                        pass
            except Exception as exc:
                with self._lock:
                    self._last_error = f"Detection error: {exc}"
                time.sleep(0.25)

            # Cap detection loop to ~12 Hz so Jetson CPU stays cool for voice + LiDAR
            elapsed = time.monotonic() - t0
            if elapsed < 0.08:
                time.sleep(0.08 - elapsed)

    def _control_loop(self):
        dt = 0.05  # 20 Hz
        was_moving = False
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            emit_now = False
            try:
                obs_xy = (
                    self.avoider.get_obstacle_points_body()
                    if self.avoider is not None
                    else np.zeros((0, 2), dtype=np.float32)
                )
                rear_clear = True
                if self.allow_backup and self.avoider is not None:
                    rear_clear, _ = self.avoider.sector_clear("rear")

                with self._lock:
                    if not self._active:
                        break
                    # If camera stalled > 2.0s, treat as lost for safety
                    now = time.monotonic()
                    if self._last_det_ts > 0 and (now - self._last_det_ts) > 2.0:
                        t_state = "lost_paused"
                        t_target = None
                    else:
                        t_state = self.tracker.state
                        t_target = self._target

                    out_state, vx, vy, omega, obs_zone, min_obs = self.compute_follow_command(
                        t_state, t_target, obs_xy, rear_clear=rear_clear, dt=dt, now=now
                    )
                    prev_state = self._state
                    self._state = out_state
                    self._last_cmd = (vx, vy, omega)
                    self._obstacle_zone = obs_zone
                    self._min_non_target_obs_m = min_obs
                    if out_state != prev_state or (now - self._last_emit_ts) >= 0.4:
                        self._last_emit_ts = now
                        emit_now = True

                moving = (vx != 0.0 or vy != 0.0 or omega != 0.0)
                if moving:
                    ok, vel_msg = self.robot.set_velocity(vx, vy, omega, duration=0.25)
                    was_moving = True
                    with self._lock:
                        self._last_error = None if ok else vel_msg
                elif was_moving:
                    self.robot.stop_move()
                    was_moving = False

                if emit_now:
                    self._emit_status()
            except Exception as exc:
                with self._lock:
                    self._last_error = f"Control loop error: {exc}"
                self.robot.stop_move()
                was_moving = False

            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)

    # ---------------- Camera Overlay Helper ----------------
    def annotate_jpeg(self, jpeg_bytes: bytes) -> bytes:
        """Draw detected human boxes & locked target distance/bearing onto a JPEG frame."""
        with self._lock:
            if not self._active and not self._candidates:
                return jpeg_bytes
            target = self._target
            candidates = list(self._candidates)
            state = self._state
            target_dist = self.target_distance_m

        arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is None:
            return jpeg_bytes

        locked_bbox = target.bbox if target is not None else None
        for det, est in candidates:
            is_locked = locked_bbox is not None and det.bbox == locked_bbox
            color = (0, 230, 120) if is_locked else (160, 160, 160)
            thick = 3 if is_locked else 1
            cv2.rectangle(bgr, (det.x1, det.y1), (det.x2, det.y2), color, thick)
            label = f"{'TARGET ' if is_locked else ''}{est.distance_m:.2f}m {math.degrees(est.bearing_rad):+.0f}deg"
            cv2.putText(
                bgr,
                label,
                (det.x1, max(18, det.y1 - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55 if is_locked else 0.45,
                color,
                2 if is_locked else 1,
                cv2.LINE_AA,
            )

        hud = f"FOLLOW ME: {state.upper()} (goal {target_dist:.2f}m)"
        if target is not None:
            hud += f" | dist={target.distance_m:.2f}m ({target.distance_source})"
        cv2.rectangle(bgr, (0, 0), (bgr.shape[1], 28), (15, 23, 42), -1)
        cv2.putText(bgr, hud, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 230, 200), 1, cv2.LINE_AA)

        ok, enc = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        return enc.tobytes() if ok else jpeg_bytes

    def _emit_status(self):
        if self.on_status_change is not None:
            try:
                self.on_status_change(self.get_status())
            except Exception:
                pass
