"""
Waypoint Following Mission State Machine for Unitree Humanoids.

Supports:
  - Place waypoint (UI click-drag or "drop here" at current robot pose / voice)
  - Create / edit / delete missions (ordered sequence of waypoints)
  - Run mission (with automatic global planning + 20 Hz local obstacle avoidance)
  - Pause mission (immediate StopMove, preserves current waypoint index & lap)
  - Continue mission (replans from current pose to active waypoint and resumes)
  - Repeat mission (infinite loop or N laps, optional ping-pong reversal)
  - Go to single waypoint X (by ID, 1-based index, or name)
  - Automatic pause on RC stick override, UI E-STOP, or Voice "stop"
"""

import math
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from nav.global_planner import plan_global_path
from nav.map_store import MapStore
from nav.obstacle_avoidance import LocalObstacleAvoider
from nav.slam_backend import SlamBackend
from robots.base import BaseRobotController, Pose2D


class MissionRunner:
    """Thread-safe autonomous waypoint mission runner."""

    def __init__(
        self,
        robot: BaseRobotController,
        map_store: MapStore,
        slam: SlamBackend,
        avoider: LocalObstacleAvoider,
        auto_enter_walk: bool = False,
        obstacle_timeout_sec: float = 15.0,
        on_state_change: Optional[Callable[[Dict], None]] = None,
        on_alert: Optional[Callable[[str], None]] = None,
    ):
        self.robot = robot
        self.map_store = map_store
        self.slam = slam
        self.avoider = avoider
        self.auto_enter_walk = auto_enter_walk
        self.obstacle_timeout_sec = float(obstacle_timeout_sec)
        self.on_state_change = on_state_change
        self.on_alert = on_alert

        self._lock = threading.RLock()
        self._stop_thread = threading.Event()
        self._thread: Optional[threading.Thread] = None

        # State: IDLE | RUNNING | PAUSED | WAITING_OBSTACLE | COMPLETED | ESTOP
        self._state = "IDLE"
        self._active_mission: Optional[Dict] = None
        self._mission_waypoints: List[Dict] = []
        self._current_wp_idx = 0
        self._lap = 1
        self._direction = 1  # +1 forward, -1 reverse (ping-pong)
        self._current_path: List[Tuple[float, float]] = []
        self._obstacle_zone = "clear"
        self._min_obstacle_dist = 99.0
        self._blocked_since: Optional[float] = None
        self._last_replan_ts = 0.0
        self._dwell_until = 0.0
        self._last_message = "Idle"
        self._last_emit_ts = 0.0

        # Hook manual override / E-STOP from robot controller
        self.robot.set_manual_override_callback(self._on_manual_override)

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_thread.clear()
        self._thread = threading.Thread(target=self._control_loop, name="mission-runner", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_thread.set()
        self.stop_mission()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _on_manual_override(self):
        with self._lock:
            if self._state in ("RUNNING", "WAITING_OBSTACLE"):
                self._state = "PAUSED"
                self._last_message = "Paused by manual RC / E-STOP override"
        self.robot.stop_move()
        self._emit_state(force=True)

    def is_running(self) -> bool:
        with self._lock:
            return self._state in ("RUNNING", "WAITING_OBSTACLE")

    # ---------------- Waypoint Drop Helper (UI + Voice) ----------------
    def drop_waypoint_here(self, name: Optional[str] = None) -> Tuple[bool, str, Optional[Dict]]:
        map_id = self.slam.get_active_map_id()
        if not map_id:
            return False, "No active map loaded. Map or load a map first.", None
        pose = self.slam.get_robot_pose()
        wp = self.map_store.add_waypoint(map_id, pose.x, pose.y, pose.yaw, name=name)
        self._emit_state(force=True)
        return True, f"Saved {wp['name']} (#{wp['index']}) at ({wp['x']:.2f}, {wp['y']:.2f})", wp

    # ---------------- Mission Controls ----------------
    def run_mission(self, mission_ref=None, repeat_override: Optional[bool] = None) -> Tuple[bool, str]:
        map_id = self.slam.get_active_map_id()
        if not map_id:
            return False, "Load a map before running a mission"
        if not self.slam.is_localized():
            return False, "Localize robot on the map before running a mission"

        mission = self.map_store.find_mission(map_id, mission_ref)
        if mission is None:
            return False, f"Mission '{mission_ref}' not found"

        wps = self._resolve_mission_waypoints(map_id, mission.get("waypoint_ids", []))
        if not wps:
            return False, f"Mission '{mission['name']}' has no valid waypoints"

        ok_walk, walk_msg = self.robot.ensure_walk_ready(auto_enter_walk=self.auto_enter_walk)
        if not ok_walk:
            return False, walk_msg

        mission_copy = dict(mission)
        if repeat_override is not None:
            mission_copy["repeat"] = bool(repeat_override)

        with self._lock:
            self._active_mission = mission_copy
            self._mission_waypoints = wps
            self._current_wp_idx = 0
            self._lap = 1
            self._direction = 1
            self._blocked_since = None
            self._dwell_until = 0.0
            self._state = "RUNNING"
            self._last_message = f"Running mission '{mission_copy['name']}' -> {wps[0]['name']}"
            self._plan_current_leg()

        self._emit_state(force=True)
        return True, self._last_message

    def goto_waypoint(self, wp_ref) -> Tuple[bool, str]:
        map_id = self.slam.get_active_map_id()
        if not map_id:
            return False, "Load a map before navigating to a waypoint"
        if not self.slam.is_localized():
            return False, "Localize robot on the map first"

        wp = self.map_store.find_waypoint(map_id, wp_ref)
        if wp is None:
            return False, f"Waypoint '{wp_ref}' not found"

        ok_walk, walk_msg = self.robot.ensure_walk_ready(auto_enter_walk=self.auto_enter_walk)
        if not ok_walk:
            return False, walk_msg

        transient = {
            "id": f"goto_{wp['id']}",
            "name": f"Go To {wp['name']}",
            "waypoint_ids": [wp["id"]],
            "repeat": False,
            "repeat_count": 1,
            "ping_pong": False,
            "dwell_sec": 0.0,
            "max_linear_speed": min(0.45, self.robot.profile.nav_limits.max_vx),
            "obstacle_avoidance": True,
        }
        with self._lock:
            self._active_mission = transient
            self._mission_waypoints = [wp]
            self._current_wp_idx = 0
            self._lap = 1
            self._direction = 1
            self._blocked_since = None
            self._dwell_until = 0.0
            self._state = "RUNNING"
            self._last_message = f"Navigating to {wp['name']} (#{wp['index']})"
            self._plan_current_leg()

        self._emit_state(force=True)
        return True, self._last_message

    def pause_mission(self, reason: str = "user") -> Tuple[bool, str]:
        self.robot.stop_move()
        with self._lock:
            if self._state not in ("RUNNING", "WAITING_OBSTACLE"):
                return False, f"No active mission to pause (state: {self._state})"
            self._state = "PAUSED"
            self._blocked_since = None
            self._last_message = f"Mission paused ({reason}) at WP #{self._current_wp_idx + 1}"
        self._emit_state(force=True)
        return True, self._last_message

    def continue_mission(self) -> Tuple[bool, str]:
        with self._lock:
            if self._state != "PAUSED" or self._active_mission is None or not self._mission_waypoints:
                return False, f"Cannot continue mission from state {self._state}"

        ok_walk, walk_msg = self.robot.ensure_walk_ready(auto_enter_walk=self.auto_enter_walk)
        if not ok_walk:
            return False, walk_msg

        with self._lock:
            self._blocked_since = None
            self._state = "RUNNING"
            wp = self._mission_waypoints[self._current_wp_idx]
            self._last_message = f"Continuing mission -> {wp['name']} (lap {self._lap})"
            self._plan_current_leg()
        self._emit_state(force=True)
        return True, self._last_message

    def stop_mission(self) -> Tuple[bool, str]:
        self.robot.stop_move()
        with self._lock:
            self._state = "IDLE"
            self._active_mission = None
            self._mission_waypoints = []
            self._current_wp_idx = 0
            self._lap = 1
            self._current_path = []
            self._blocked_since = None
            self._dwell_until = 0.0
            self._last_message = "Mission stopped"
        self._emit_state(force=True)
        return True, "Mission stopped"

    # ---------------- Status & Telemetry ----------------
    def get_status(self) -> Dict:
        with self._lock:
            target_wp = (
                self._mission_waypoints[self._current_wp_idx]
                if self._mission_waypoints and 0 <= self._current_wp_idx < len(self._mission_waypoints)
                else None
            )
            return {
                "state": self._state,
                "mission": self._active_mission,
                "current_wp_index": self._current_wp_idx,
                "total_waypoints": len(self._mission_waypoints),
                "target_waypoint": target_wp,
                "lap": self._lap,
                "repeat": bool((self._active_mission or {}).get("repeat", False)),
                "obstacle_zone": self._obstacle_zone,
                "min_obstacle_dist": round(self._min_obstacle_dist, 2) if self._min_obstacle_dist < 50 else None,
                "path": [[round(p[0], 3), round(p[1], 3)] for p in self._current_path],
                "message": self._last_message,
            }

    # ---------------- Internal Planning & 20 Hz Control Loop ----------------
    def _resolve_mission_waypoints(self, map_id: str, wp_ids: List[str]) -> List[Dict]:
        by_id = {w["id"]: w for w in self.map_store.list_waypoints(map_id)}
        return [by_id[wid] for wid in wp_ids if wid in by_id]

    def _plan_current_leg(self, extra_obstacles_world: Optional[np.ndarray] = None) -> bool:
        if not self._mission_waypoints or self._current_wp_idx >= len(self._mission_waypoints):
            self._current_path = []
            return False
        pose = self.slam.get_robot_pose()
        wp = self._mission_waypoints[self._current_wp_idx]
        grid, meta = self.slam.get_active_map_grid()
        lim = self.robot.profile.nav_limits
        path = plan_global_path(
            grid,
            meta,
            (pose.x, pose.y),
            (wp["x"], wp["y"]),
            inflation_radius_m=lim.footprint_radius + lim.safety_margin,
            extra_obstacles_world=extra_obstacles_world,
        )
        if path is None:
            self._current_path = []
            return False
        self._current_path = path
        self._last_replan_ts = time.monotonic()
        return True

    def _advance_waypoint(self):
        mission = self._active_mission
        if mission is None:
            self._state = "IDLE"
            return

        n = len(self._mission_waypoints)
        next_idx = self._current_wp_idx + self._direction

        if 0 <= next_idx < n:
            self._current_wp_idx = next_idx
            wp = self._mission_waypoints[self._current_wp_idx]
            self._last_message = f"Heading to {wp['name']} (WP {self._current_wp_idx + 1}/{n}, lap {self._lap})"
            self._plan_current_leg()
            return

        # Reached end of waypoint list
        repeat = bool(mission.get("repeat", False))
        repeat_count = int(mission.get("repeat_count", -1))
        can_loop = repeat and (repeat_count < 0 or self._lap < repeat_count)

        if can_loop:
            self._lap += 1
            if mission.get("ping_pong", False) and n > 1:
                self._direction *= -1
                self._current_wp_idx = max(0, min(n - 1, self._current_wp_idx + self._direction))
            else:
                self._current_wp_idx = 0
                self._direction = 1
            wp = self._mission_waypoints[self._current_wp_idx]
            self._last_message = f"Repeating mission (lap {self._lap}) -> {wp['name']}"
            self._plan_current_leg()
        else:
            self.robot.stop_move()
            self._state = "COMPLETED"
            self._current_path = []
            self._last_message = f"Mission '{mission['name']}' completed ({self._lap} lap{'s' if self._lap != 1 else ''})"
            if self.on_alert:
                self.on_alert(self._last_message)

    def step_once(self):
        """Execute a single control tick (also directly callable by unit tests)."""
        now = time.monotonic()
        with self._lock:
            if self._state not in ("RUNNING", "WAITING_OBSTACLE"):
                return
            mission = self._active_mission
            if mission is None or not self._mission_waypoints:
                self._state = "IDLE"
                return
            if now < self._dwell_until:
                self.robot.stop_move()
                return
            wp = self._mission_waypoints[self._current_wp_idx]
            path = list(self._current_path)

        pose = self.slam.get_robot_pose()
        cmd, reached = self.avoider.compute_velocity(
            pose=pose,
            path_xy=path if path else [(pose.x, pose.y), (wp["x"], wp["y"])],
            goal_yaw=float(wp.get("yaw", 0.0)),
            max_linear_speed=float(mission.get("max_linear_speed", 0.45)),
            obstacle_avoidance=bool(mission.get("obstacle_avoidance", True)),
            xy_tolerance=float(wp.get("xy_tolerance", 0.20)),
            yaw_tolerance=float(wp.get("yaw_tolerance", 0.22)),
        )

        with self._lock:
            self._obstacle_zone = cmd.zone
            self._min_obstacle_dist = cmd.min_front_dist

            if reached:
                self.robot.stop_move()
                dwell = max(float(wp.get("dwell_sec", 0.0)), float(mission.get("dwell_sec", 0.0)))
                if wp.get("arrival_action") == "wave":
                    self.robot.wave_hello()
                if dwell > 0:
                    self._dwell_until = now + dwell
                self._advance_waypoint()
                self._emit_state(force=True)
                return

            if cmd.zone == "blocked":
                self.robot.stop_move()
                if self._blocked_since is None:
                    self._blocked_since = now
                    self._state = "WAITING_OBSTACLE"
                    self._last_message = f"Obstacle detected ({cmd.min_front_dist:.2f} m) - waiting to detour"
                    self._emit_state(force=True)
                else:
                    blocked_dur = now - self._blocked_since
                    # After 1.5s, try global replanning around the dynamic obstacle
                    if blocked_dur >= 1.5 and (now - self._last_replan_ts) >= 2.0 and len(cmd.obstacle_points_body) > 0:
                        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
                        ox = pose.x + c * cmd.obstacle_points_body[:, 0] - s * cmd.obstacle_points_body[:, 1]
                        oy = pose.y + s * cmd.obstacle_points_body[:, 0] + c * cmd.obstacle_points_body[:, 1]
                        extra_world = np.column_stack([ox, oy]).astype(np.float32)
                        if self._plan_current_leg(extra_obstacles_world=extra_world):
                            self._last_message = "Replanned detour around obstacle"
                    if blocked_dur >= self.obstacle_timeout_sec:
                        self._state = "PAUSED"
                        self._blocked_since = None
                        self._last_message = "Path blocked too long; mission paused"
                        if self.on_alert:
                            self.on_alert("Path blocked, pausing mission")
                        self._emit_state(force=True)
                return

            # Clear or caution -> drive robot
            if self._state == "WAITING_OBSTACLE":
                self._state = "RUNNING"
                self._blocked_since = None
                self._last_message = f"Obstacle cleared; resuming -> {wp['name']}"
            self.robot.set_velocity(cmd.vx, cmd.vy, cmd.omega, duration=0.45)

        self._emit_state(force=False)

    def _control_loop(self):
        while not self._stop_thread.is_set():
            try:
                self.step_once()
            except Exception as exc:
                self.robot.stop_move()
                with self._lock:
                    self._last_message = f"Nav loop error: {exc}"
            time.sleep(0.05)  # 20 Hz

    def _emit_state(self, force: bool = False):
        now = time.monotonic()
        if not force and (now - self._last_emit_ts) < 0.2:
            return
        self._last_emit_ts = now
        if self.on_state_change is not None:
            try:
                self.on_state_change(self.get_status())
            except Exception:
                pass
