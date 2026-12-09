"""
Closed-loop step and turn motion primitives for voice commands:
  - move forward x steps
  - move back [x steps]
  - turn left [angle_deg]
  - turn right [angle_deg]

Uses live robot odometry (rt/state_estimator/fusion_odom or rt/odommodestate)
with an automatic open-loop fallback, real-time obstacle safety guard, and
immediate cancellation on "stop" or manual RC override.
"""

import math
import threading
import time
from typing import Callable, Optional, Tuple

from robots.base import BaseRobotController, wrap_angle


class MotionPrimitives:
    """Interruptible step/turn motion controller shared with VoiceManager."""

    def __init__(
        self,
        robot: BaseRobotController,
        obstacle_check: Optional[Callable[[str], Tuple[bool, float]]] = None,
        on_event: Optional[Callable[[str, str], None]] = None,
    ):
        self.robot = robot
        self.obstacle_check = obstacle_check  # direction ("front"|"rear") -> (clear, min_dist)
        self.on_event = on_event

        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._active_desc: Optional[str] = None

    def is_running(self) -> bool:
        with self._lock:
            return self._thread is not None and self._thread.is_alive()

    def active_motion(self) -> Optional[str]:
        with self._lock:
            return self._active_desc if (self._thread and self._thread.is_alive()) else None

    def cancel(self):
        self._cancel_event.set()
        self.robot.stop_move()
        with self._lock:
            t = self._thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=1.5)
        with self._lock:
            self._active_desc = None

    def _launch(self, desc: str, target_fn: Callable[[], None]) -> Tuple[bool, str]:
        self.cancel()
        self._cancel_event.clear()
        with self._lock:
            self._active_desc = desc
            self._thread = threading.Thread(target=self._wrapped, args=(desc, target_fn), daemon=True)
            self._thread.start()
        return True, desc

    def _wrapped(self, desc: str, target_fn: Callable[[], None]):
        try:
            target_fn()
        finally:
            self.robot.stop_move()
            with self._lock:
                if self._active_desc == desc:
                    self._active_desc = None

    def move_steps(
        self,
        steps: int,
        forward: bool = True,
        step_length_m: Optional[float] = None,
        auto_enter_walk: bool = False,
    ) -> Tuple[bool, str]:
        ok, msg = self.robot.ensure_walk_ready(auto_enter_walk=auto_enter_walk)
        if not ok:
            return False, msg

        lim = self.robot.profile.nav_limits
        step_len = float(step_length_m if step_length_m is not None else lim.step_length_m)
        target_dist = max(0.15, float(steps) * step_len)
        direction = "front" if forward else "rear"
        speed = min(0.35, lim.max_vx) if forward else min(0.22, lim.max_vx_back)
        sign = 1.0 if forward else -1.0
        desc = f"Moving {'forward' if forward else 'back'} {steps} step{'s' if steps != 1 else ''} ({target_dist:.2f} m)"

        def _worker():
            odom0 = self.robot.get_odom()
            use_odom = odom0 is not None and (time.time() - odom0.timestamp) < 1.0
            t_start = time.monotonic()
            max_dur = (target_dist / max(0.12, speed)) + 2.5
            open_loop_dur = target_dist / max(0.12, speed)

            while not self._cancel_event.is_set():
                elapsed = time.monotonic() - t_start
                if elapsed >= max_dur:
                    break

                # Real-time obstacle check
                if self.obstacle_check is not None:
                    clear, min_d = self.obstacle_check(direction)
                    if not clear:
                        self.robot.stop_move()
                        if self.on_event:
                            self.on_event("obstacle_stop", f"Obstacle detected at {min_d:.2f} m")
                        return

                if use_odom:
                    cur = self.robot.get_odom()
                    if cur is None:
                        break
                    dx = cur.x - odom0.x
                    dy = cur.y - odom0.y
                    traveled = math.hypot(dx, dy)
                    remaining = target_dist - traveled
                    if remaining <= 0.05:
                        break
                    v_mag = max(0.15, min(speed, 0.9 * remaining))
                else:
                    if elapsed >= open_loop_dur:
                        break
                    v_mag = speed

                self.robot.set_velocity(sign * v_mag, 0.0, 0.0, duration=0.4)
                time.sleep(0.05)

            if not self._cancel_event.is_set() and self.on_event:
                self.on_event("motion_done", f"Completed {desc}")

        return self._launch(desc, _worker)

    def turn_degrees(
        self,
        angle_deg: float,
        left: bool = True,
        auto_enter_walk: bool = False,
    ) -> Tuple[bool, str]:
        ok, msg = self.robot.ensure_walk_ready(auto_enter_walk=auto_enter_walk)
        if not ok:
            return False, msg

        lim = self.robot.profile.nav_limits
        target_rad = math.radians(max(10.0, min(180.0, float(angle_deg))))
        sign = 1.0 if left else -1.0  # CCW positive = left
        omega_max = min(0.50, lim.max_omega)
        desc = f"Turning {'left' if left else 'right'} {int(round(angle_deg))}°"

        def _worker():
            odom0 = self.robot.get_odom()
            use_odom = odom0 is not None and (time.time() - odom0.timestamp) < 1.0
            t_start = time.monotonic()
            max_dur = (target_rad / max(0.20, omega_max)) + 2.5
            open_loop_dur = target_rad / max(0.20, omega_max)
            turned = 0.0
            prev_yaw = odom0.yaw if use_odom else 0.0

            while not self._cancel_event.is_set():
                elapsed = time.monotonic() - t_start
                if elapsed >= max_dur:
                    break

                if use_odom:
                    cur = self.robot.get_odom()
                    if cur is None:
                        break
                    delta = wrap_angle(cur.yaw - prev_yaw)
                    prev_yaw = cur.yaw
                    turned += sign * delta
                    remaining = target_rad - turned
                    if remaining <= 0.08:  # ~4.5 deg tolerance
                        break
                    w_mag = max(0.22, min(omega_max, 1.1 * remaining))
                else:
                    if elapsed >= open_loop_dur:
                        break
                    w_mag = omega_max

                self.robot.set_velocity(0.0, 0.0, sign * w_mag, duration=0.4)
                time.sleep(0.05)

            if not self._cancel_event.is_set() and self.on_event:
                self.on_event("motion_done", f"Completed {desc}")

        return self._launch(desc, _worker)
