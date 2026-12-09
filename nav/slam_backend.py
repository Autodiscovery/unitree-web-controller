"""
SLAM Mapping & Localization Backend for Unitree Humanoids.

Implements the 3-step workflow (informed by unitree_ui):
  Step 1: Mapping      - accumulate 3D voxel point cloud from LiDAR + odometry, save .pcd + .pgm
  Step 2: Localization - load saved map, set initial pose (x, y, yaw), fuse 20 Hz odom + scan-to-map ICP
  Step 3: Navigation   - expose map-frame robot Pose2D & occupancy grid to planner & MissionRunner
"""

import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np

from nav.lidar_bridge import LidarBridge
from nav.map_store import MapStore
from robots.base import BaseRobotController, Pose2D, wrap_angle


class SlamBackend:
    """Onboard mapping and localization engine running on PC2."""

    def __init__(
        self,
        robot: BaseRobotController,
        map_store: MapStore,
        lidar: LidarBridge,
        voxel_size: float = 0.10,
    ):
        self.robot = robot
        self.map_store = map_store
        self.lidar = lidar
        self.voxel_size = float(voxel_size)

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

        # Mode: "idle" | "mapping" | "localized"
        self._mode = "idle"
        self._active_map_id: Optional[str] = None
        self._active_map_meta: Optional[Dict] = None
        self._active_map_cloud: np.ndarray = np.zeros((0, 3), dtype=np.float32)
        self._active_map_grid: Optional[np.ndarray] = None

        # Mapping accumulator
        self._voxels: Dict[Tuple[int, int, int], Tuple[float, float, float]] = {}
        self._trajectory_xy: List[Tuple[float, float]] = []

        # Map <-> Odom rigid 2D transform: map_pose = T_map_odom * odom_pose
        self._localized = False
        self._tf_x = 0.0
        self._tf_y = 0.0
        self._tf_yaw = 0.0
        self._loc_fitness = 0.0
        self._last_pose = Pose2D(0.0, 0.0, 0.0, source="unlocalized")
        self._last_icp_ts = 0.0

    def start(self):
        self.lidar.start()
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._loop, name="slam-backend", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self.lidar.stop()

    # ---------------- Mapping ----------------
    def start_mapping(self) -> Dict:
        with self._lock:
            self._voxels.clear()
            self._trajectory_xy.clear()
            self._mode = "mapping"
            self._localized = False
            # Anchor mapping origin at current robot odometry
            odom = self._current_odom()
            self._tf_x = -odom.x
            self._tf_y = -odom.y
            self._tf_yaw = 0.0
            self._last_pose = Pose2D(0.0, 0.0, odom.yaw, time.time(), source="mapping")
        return {"ok": True, "mode": "mapping"}

    def stop_mapping(self, save_name: Optional[str] = None) -> Dict:
        with self._lock:
            if self._mode != "mapping":
                return {"ok": False, "error": "Mapping is not currently running"}
            pts = self._voxels_to_array()
            traj = list(self._trajectory_xy)
            self._mode = "idle"

        if save_name is not None:
            lim = self.robot.profile.nav_limits
            meta = self.map_store.save_map(
                name=save_name,
                points_xyz=pts,
                trajectory_xy=traj,
                robot_type=self.robot.profile.robot_type,
                z_min=lim.obstacle_z_min,
                z_max=lim.obstacle_z_max,
            )
            self.load_map(meta["id"])
            return {"ok": True, "saved": True, "map": meta}
        return {"ok": True, "saved": False, "point_count": int(len(pts))}

    # ---------------- Map Loading & Localization ----------------
    def load_map(self, map_id: str) -> Dict:
        meta, pts, grid = self.map_store.load_map(map_id)
        with self._lock:
            self._active_map_id = map_id
            self._active_map_meta = meta
            self._active_map_cloud = pts
            self._active_map_grid = grid
            if self._mode == "mapping":
                self._mode = "idle"
            self._localized = False
        return {"ok": True, "map": meta}

    def set_initial_pose(self, x: float, y: float, yaw: float) -> Dict:
        with self._lock:
            if self._active_map_id is None:
                return {"ok": False, "error": "Load a map before localizing"}
            odom = self._current_odom()
            # Compute rigid 2D transform such that map_pose == (x, y, yaw) at current odom
            dyaw = wrap_angle(float(yaw) - odom.yaw)
            c, s = math.cos(dyaw), math.sin(dyaw)
            self._tf_yaw = dyaw
            self._tf_x = float(x) - (c * odom.x - s * odom.y)
            self._tf_y = float(y) - (s * odom.x + c * odom.y)

            # Optional immediate scan-to-grid refinement if live LiDAR is present
            fitness = self._refine_pose_with_scan()
            self._loc_fitness = fitness
            self._localized = True
            self._mode = "localized"
            self._last_pose = self._compute_map_pose(odom)
        return {
            "ok": True,
            "localized": True,
            "pose": self._last_pose.to_dict(),
            "fitness": round(self._loc_fitness, 3),
        }

    def stop_localization(self) -> Dict:
        with self._lock:
            self._localized = False
            if self._mode == "localized":
                self._mode = "idle"
        return {"ok": True, "localized": False}

    # ---------------- Queries ----------------
    def is_localized(self) -> bool:
        with self._lock:
            return self._localized and self._active_map_id is not None

    def get_active_map_id(self) -> Optional[str]:
        with self._lock:
            return self._active_map_id

    def get_active_map_grid(self) -> Tuple[Optional[np.ndarray], Optional[Dict]]:
        with self._lock:
            return self._active_map_grid, self._active_map_meta

    def get_robot_pose(self) -> Pose2D:
        odom = self._current_odom()
        with self._lock:
            if self._localized or self._mode == "mapping":
                self._last_pose = self._compute_map_pose(odom)
                return self._last_pose
            return odom

    def get_display_cloud(self, max_points: int = 12000) -> List[float]:
        """Return flat [x0, y0, z0, ...] list downsampled for Web UI Three.js rendering."""
        with self._lock:
            pts = self._voxels_to_array() if self._mode == "mapping" else self._active_map_cloud
        if len(pts) == 0:
            return []
        if len(pts) > max_points:
            step = max(1, len(pts) // max_points)
            pts = pts[::step][:max_points]
        return np.round(pts, 3).reshape(-1).tolist()

    def get_live_scan_world(self, max_points: int = 1500) -> List[float]:
        """Return live LiDAR scan transformed to map/world frame as flat [x, y, z, ...]."""
        scan = self.lidar.get_latest_scan_body()
        if len(scan) == 0:
            return []
        if len(scan) > max_points:
            step = max(1, len(scan) // max_points)
            scan = scan[::step][:max_points]
        pose = self.get_robot_pose()
        world = self._transform_body_to_world(scan, pose)
        return np.round(world, 3).reshape(-1).tolist()

    def get_status(self) -> Dict:
        pose = self.get_robot_pose()
        with self._lock:
            return {
                "mode": self._mode,
                "localized": self._localized,
                "active_map_id": self._active_map_id,
                "active_map_name": (self._active_map_meta or {}).get("name"),
                "map_meta": self._active_map_meta,
                "mapping_point_count": len(self._voxels),
                "pose": pose.to_dict(),
                "localization_fitness": round(self._loc_fitness, 3),
                "lidar": self.lidar.get_status(),
            }

    # ---------------- Internal Helpers ----------------
    def _current_odom(self) -> Pose2D:
        odom = self.robot.get_odom()
        if odom is not None:
            return odom
        return Pose2D(0.0, 0.0, 0.0, time.time(), source="fallback_zero")

    def _compute_map_pose(self, odom: Pose2D) -> Pose2D:
        c, s = math.cos(self._tf_yaw), math.sin(self._tf_yaw)
        mx = self._tf_x + c * odom.x - s * odom.y
        my = self._tf_y + s * odom.x + c * odom.y
        myaw = wrap_angle(self._tf_yaw + odom.yaw)
        src = "slam_localized" if self._localized else "mapping"
        return Pose2D(mx, my, myaw, odom.timestamp, source=src)

    @staticmethod
    def _transform_body_to_world(pts_body: np.ndarray, pose: Pose2D) -> np.ndarray:
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        wx = pose.x + c * pts_body[:, 0] - s * pts_body[:, 1]
        wy = pose.y + s * pts_body[:, 0] + c * pts_body[:, 1]
        wz = pts_body[:, 2]
        return np.column_stack([wx, wy, wz]).astype(np.float32)

    def _voxels_to_array(self) -> np.ndarray:
        if not self._voxels:
            return np.zeros((0, 3), dtype=np.float32)
        return np.asarray(list(self._voxels.values()), dtype=np.float32).reshape(-1, 3)

    def _refine_pose_with_scan(self) -> float:
        """
        CRUSH-inspired two-stage coarse-to-fine 2D scan-to-occupancy-grid matcher
        for drift-free localization against saved walls & obstacles.
        """
        if self._active_map_grid is None or self._active_map_meta is None:
            return 1.0
        lim = self.robot.profile.nav_limits
        scan = self.lidar.get_latest_scan_body(z_min=lim.obstacle_z_min, z_max=lim.obstacle_z_max)
        if len(scan) < 25:
            return 1.0  # No live LiDAR yet; trust user initial pose

        if len(scan) > 450:
            scan = scan[:: max(1, len(scan) // 450)]

        grid = self._active_map_grid
        res = float(self._active_map_meta.get("resolution", 0.05))
        ox, oy = float(self._active_map_meta["origin"][0]), float(self._active_map_meta["origin"][1])
        h, w = grid.shape
        # Dilate occupied cells by 1 pixel so smooth wall correlation converges cleanly
        import cv2
        occ = cv2.dilate((grid < 127).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0

        odom = self._current_odom()
        base_pose = self._compute_map_pose(odom)

        def _search(cx, cy, cyaw, dx_list, dy_list, dyaw_list):
            b_score = -1.0
            b_pose = (cx, cy, cyaw)
            for dyaw in dyaw_list:
                yaw = cyaw + dyaw
                c, s = math.cos(yaw), math.sin(yaw)
                rx = c * scan[:, 0] - s * scan[:, 1]
                ry = s * scan[:, 0] + c * scan[:, 1]
                for dx in dx_list:
                    for dy in dy_list:
                        cols = np.floor((cx + dx + rx - ox) / res).astype(np.int32)
                        rows = (h - 1) - np.floor((cy + dy + ry - oy) / res).astype(np.int32)
                        valid = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
                        if not np.any(valid):
                            continue
                        hits = np.count_nonzero(occ[rows[valid], cols[valid]])
                        score = hits / float(len(scan))
                        if score > b_score:
                            b_score = score
                            b_pose = (cx + dx, cy + dy, wrap_angle(yaw))
            return b_score, b_pose

        # Stage 1: Coarse search (±0.30m, ±14°)
        _, (cx, cy, cyaw) = _search(
            base_pose.x, base_pose.y, base_pose.yaw,
            (-0.30, -0.15, 0.0, 0.15, 0.30),
            (-0.30, -0.15, 0.0, 0.15, 0.30),
            (-0.24, -0.12, 0.0, 0.12, 0.24),
        )
        # Stage 2: Fine search (±0.08m, ±4°)
        best_score, (new_x, new_y, new_yaw) = _search(
            cx, cy, cyaw,
            (-0.08, -0.04, 0.0, 0.04, 0.08),
            (-0.08, -0.04, 0.0, 0.04, 0.08),
            (-0.06, -0.03, 0.0, 0.03, 0.06),
        )

        if best_score > 0.22:
            t_yaw = wrap_angle(new_yaw - odom.yaw)
            c, s = math.cos(t_yaw), math.sin(t_yaw)
            self._tf_yaw = t_yaw
            self._tf_x = new_x - (c * odom.x - s * odom.y)
            self._tf_y = new_y - (s * odom.x + c * odom.y)
            return best_score
        return max(0.0, best_score)

    def _loop(self):
        while not self._stop_event.is_set():
            try:
                with self._lock:
                    mode = self._mode
                if mode == "mapping":
                    pose = self.get_robot_pose()
                    scan = self.lidar.get_latest_scan_body()
                    with self._lock:
                        if not self._trajectory_xy or math.hypot(
                            pose.x - self._trajectory_xy[-1][0], pose.y - self._trajectory_xy[-1][1]
                        ) > 0.15:
                            self._trajectory_xy.append((pose.x, pose.y))
                        if len(scan) > 0:
                            world = self._transform_body_to_world(scan, pose)
                            inv = 1.0 / self.voxel_size
                            for p in world:
                                key = (int(math.floor(p[0] * inv)), int(math.floor(p[1] * inv)), int(math.floor(p[2] * inv)))
                                if key not in self._voxels and len(self._voxels) < 250000:
                                    self._voxels[key] = (float(p[0]), float(p[1]), float(p[2]))
                elif mode == "localized":
                    now = time.monotonic()
                    if (now - self._last_icp_ts) > 1.0:
                        self._last_icp_ts = now
                        with self._lock:
                            self._loc_fitness = self._refine_pose_with_scan()
            except Exception:
                pass
            time.sleep(0.1)
