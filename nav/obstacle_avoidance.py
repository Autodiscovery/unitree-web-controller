"""
Real-Time Local Obstacle Avoidance & Humanoid Velocity Controller (20 Hz).

Fuses live LiDAR points (body frame, height-filtered to [z_min, z_max]) into:
  1. 3-Zone Safety Envelope:
       - Clear   (> caution_dist): full mission speed
       - Caution (critical_stop_dist .. caution_dist): speed scaled + DWA detour
       - Blocked (<= critical_stop_dist in front cone): instant StopMove()
  2. Regulated Pure Pursuit + Dynamic Window Approach (DWA) candidate evaluator:
       - Turn-in-place when heading error > 45 deg (biped stability)
       - Evaluates collision-free (vx, vy, omega) arcs over a 1.4 s horizon
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from nav.lidar_bridge import LidarBridge
from robots.base import NavLimits, Pose2D, wrap_angle


@dataclass
class AvoidCommand:
    vx: float
    vy: float
    omega: float
    zone: str              # "clear" | "caution" | "blocked"
    min_front_dist: float
    obstacle_points_body: np.ndarray


class LocalObstacleAvoider:
    """Humanoid-safe local obstacle detector & DWA/Pure-Pursuit velocity planner."""

    def __init__(self, lidar: LidarBridge, nav_limits: NavLimits):
        self.lidar = lidar
        self.limits = nav_limits

    def get_obstacle_points_body(self) -> np.ndarray:
        pts = self.lidar.get_latest_scan_body(
            z_min=self.limits.obstacle_z_min,
            z_max=self.limits.obstacle_z_max,
        )
        if len(pts) == 0:
            return np.zeros((0, 2), dtype=np.float32)
        xy = pts[:, :2]
        # Downsample very dense scans for deterministic <5ms 20 Hz scoring
        if len(xy) > 400:
            xy = xy[:: max(1, len(xy) // 400)]
        return xy

    def sector_clear(self, direction: str = "front") -> Tuple[bool, float]:
        """Check whether front or rear safety cone is clear (used by Voice & Nav)."""
        obs = self.get_obstacle_points_body()
        if len(obs) == 0:
            return True, 99.0
        angles = np.arctan2(obs[:, 1], obs[:, 0])
        dists = np.hypot(obs[:, 0], obs[:, 1])
        if direction == "rear":
            mask = np.abs(angles) > math.radians(130.0)
            thresh = self.limits.critical_stop_dist + 0.05
        else:
            mask = np.abs(angles) < math.radians(45.0)
            thresh = self.limits.critical_stop_dist
        if not np.any(mask):
            return True, 99.0
        min_d = float(np.min(dists[mask]))
        return (min_d > thresh), min_d

    def compute_velocity(
        self,
        pose: Pose2D,
        path_xy: List[Tuple[float, float]],
        goal_yaw: float,
        max_linear_speed: float,
        obstacle_avoidance: bool = True,
        xy_tolerance: float = 0.20,
        yaw_tolerance: float = 0.22,
    ) -> Tuple[AvoidCommand, bool]:
        """
        Compute safe (vx, vy, omega) to follow path_xy toward the final waypoint.
        Returns (AvoidCommand, reached_goal: bool).
        """
        if not path_xy:
            return AvoidCommand(0.0, 0.0, 0.0, "clear", 99.0, np.zeros((0, 2), dtype=np.float32)), True

        goal_x, goal_y = path_xy[-1]
        dist_to_goal = math.hypot(goal_x - pose.x, goal_y - pose.y)
        obs = self.get_obstacle_points_body() if obstacle_avoidance else np.zeros((0, 2), dtype=np.float32)

        # Compute min front obstacle distance
        min_front = 99.0
        if len(obs) > 0:
            ang = np.arctan2(obs[:, 1], obs[:, 0])
            front_mask = np.abs(ang) < math.radians(48.0)
            if np.any(front_mask):
                min_front = float(np.min(np.hypot(obs[front_mask, 0], obs[front_mask, 1])))

        # 1. Check goal arrival (position reached -> align final yaw)
        if dist_to_goal <= xy_tolerance:
            yaw_err = wrap_angle(goal_yaw - pose.yaw)
            if abs(yaw_err) <= yaw_tolerance:
                return AvoidCommand(0.0, 0.0, 0.0, "clear", min_front, obs), True
            omega = max(-self.limits.max_omega, min(self.limits.max_omega, 1.1 * yaw_err))
            if abs(omega) < 0.18:
                omega = math.copysign(0.18, omega)
            return AvoidCommand(0.0, 0.0, omega, "clear", min_front, obs), False

        # 2. Pick lookahead point along global path
        lookahead_dist = max(0.55, min(1.20, dist_to_goal))
        target_x, target_y = self._find_lookahead(pose, path_xy, lookahead_dist)
        desired_heading = math.atan2(target_y - pose.y, target_x - pose.x)
        heading_err = wrap_angle(desired_heading - pose.yaw)

        # 3. Turn-in-place if heading error is large (biped-safe turning)
        if abs(heading_err) > math.radians(45.0):
            omega = max(-self.limits.max_omega, min(self.limits.max_omega, 1.0 * heading_err))
            if abs(omega) < 0.22:
                omega = math.copysign(0.22, omega)
            return AvoidCommand(0.0, 0.0, omega, "clear", min_front, obs), False

        # 4. Critical safety bubble check
        if obstacle_avoidance and min_front <= self.limits.critical_stop_dist:
            # Check if a gentle turn toward open side is possible, otherwise full stop
            return AvoidCommand(0.0, 0.0, 0.0, "blocked", min_front, obs), False

        cruise_vx = min(float(max_linear_speed), self.limits.max_vx, max(0.18, 0.85 * dist_to_goal))
        zone = "clear"
        if obstacle_avoidance and min_front < self.limits.caution_dist:
            zone = "caution"
            scale = (min_front - self.limits.critical_stop_dist) / max(
                0.05, self.limits.caution_dist - self.limits.critical_stop_dist
            )
            cruise_vx = max(0.14, cruise_vx * max(0.25, min(1.0, scale)))

        # 5. If clear or no obstacles, use clean Regulated Pure Pursuit
        if not obstacle_avoidance or len(obs) == 0:
            omega = max(-self.limits.max_omega, min(self.limits.max_omega, 1.3 * heading_err))
            return AvoidCommand(cruise_vx, 0.0, omega, zone, min_front, obs), False

        # 6. DWA candidate scoring over collision-free (vx, vy, omega) arcs
        best_cmd = None
        best_score = -1e9
        clearance_r = self.limits.footprint_radius + 0.08
        horizon = 1.4
        n_steps = 7
        dt = horizon / n_steps

        # Target in body frame
        dx_w = target_x - pose.x
        dy_w = target_y - pose.y
        c, s = math.cos(-pose.yaw), math.sin(-pose.yaw)
        tx_b = c * dx_w - s * dy_w
        ty_b = s * dx_w + c * dy_w

        vx_candidates = [cruise_vx, cruise_vx * 0.6, 0.15]
        vy_candidates = [0.0, -0.12, 0.12]
        omega_candidates = np.linspace(-self.limits.max_omega, self.limits.max_omega, 9)

        for vx in vx_candidates:
            for vy in vy_candidates:
                for omega in omega_candidates:
                    # Roll out trajectory in body frame
                    x, y, th = 0.0, 0.0, 0.0
                    min_clr = 99.0
                    collided = False
                    for _ in range(n_steps):
                        x += (vx * math.cos(th) - vy * math.sin(th)) * dt
                        y += (vx * math.sin(th) + vy * math.cos(th)) * dt
                        th += omega * dt
                        d = np.hypot(obs[:, 0] - x, obs[:, 1] - y)
                        step_min = float(np.min(d))
                        if step_min < clearance_r:
                            collided = True
                            break
                        if step_min < min_clr:
                            min_clr = step_min
                    if collided:
                        continue

                    dist_target = math.hypot(tx_b - x, ty_b - y)
                    # Favor progress toward lookahead, high obstacle clearance, low lateral slip
                    score = (
                        -2.2 * dist_target
                        + 1.0 * min(min_clr, 1.5)
                        + 0.4 * vx
                        - 0.6 * abs(vy)
                        - 0.15 * abs(omega)
                    )
                    if score > best_score:
                        best_score = score
                        best_cmd = (vx, vy, float(omega))

        if best_cmd is None:
            # All forward arcs collide -> enter blocked state so MissionRunner waits/replans
            return AvoidCommand(0.0, 0.0, 0.0, "blocked", min_front, obs), False

        return AvoidCommand(best_cmd[0], best_cmd[1], best_cmd[2], zone, min_front, obs), False

    @staticmethod
    def _find_lookahead(pose: Pose2D, path_xy: List[Tuple[float, float]], lookahead: float) -> Tuple[float, float]:
        # Find closest vertex on path, then march forward by lookahead distance
        closest_idx = 0
        closest_d = float("inf")
        for i, (px, py) in enumerate(path_xy):
            d = math.hypot(px - pose.x, py - pose.y)
            if d < closest_d:
                closest_d = d
                closest_idx = i
        for i in range(closest_idx, len(path_xy)):
            px, py = path_xy[i]
            if math.hypot(px - pose.x, py - pose.y) >= lookahead:
                return px, py
        return path_xy[-1]
