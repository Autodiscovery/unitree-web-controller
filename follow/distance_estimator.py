"""
3-Tier Metric Distance & Bearing Estimator for Follow Me mode.

Estimates (distance_m, bearing_rad) for each detected human bounding box:
  Tier 1 (Preferred on G1 with Livox MID-360):
    Maps horizontal camera bbox center -> azimuth angle theta, then queries live
    gravity-leveled LiDAR points in [z_min=0.40m, z_max=1.60m] inside [theta ± delta]
    and takes the 20th-percentile range (resistant to background walls).
  Tier 2 (Optional RealSense D435i aligned depth map):
    Takes median valid depth over the upper-torso ROI.
  Tier 3 (Monocular pinhole fallback for H2 / H2-X / R1 without LiDAR/depth):
    d = f_y * H_ref / bbox_height_px (assuming H_ref = 1.70 m standing adult).
"""

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from follow.person_detector import PersonDetection


@dataclass
class DistanceEstimate:
    distance_m: float
    bearing_rad: float   # +left, -right in robot body frame
    source: str          # "lidar_fusion" | "depth_roi" | "monocular_est"
    valid: bool = True

    @property
    def x_body(self) -> float:
        return self.distance_m * math.cos(self.bearing_rad)

    @property
    def y_body(self) -> float:
        return self.distance_m * math.sin(self.bearing_rad)


class DistanceEstimator:
    """Computes metric (distance_m, bearing_rad) for detected humans."""

    def __init__(
        self,
        hfov_deg: float = 69.0,           # Intel RealSense D435i color HFoV ~69 deg
        vfov_deg: float = 42.0,           # RealSense D435i color VFoV ~42 deg
        camera_yaw_offset_deg: float = 0.0,
        ref_person_height_m: float = 1.70,
        min_range_m: float = 0.45,
        max_range_m: float = 6.0,
    ):
        self.hfov_rad = math.radians(float(hfov_deg))
        self.vfov_rad = math.radians(float(vfov_deg))
        self.camera_yaw_offset_rad = math.radians(float(camera_yaw_offset_deg))
        self.ref_person_height_m = float(ref_person_height_m)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)

    def pixel_to_bearing(self, u_px: float, img_width: int) -> float:
        """Convert horizontal pixel coordinate to robot-body azimuth (+left, -right)."""
        half_w = max(1.0, 0.5 * float(img_width))
        tan_half = math.tan(0.5 * self.hfov_rad)
        norm_x = (half_w - float(u_px)) / half_w  # +1 at left edge, -1 at right edge
        return math.atan(norm_x * tan_half) + self.camera_yaw_offset_rad

    def estimate(
        self,
        det: PersonDetection,
        lidar_points_body: Optional[np.ndarray] = None,
        depth_map_m: Optional[np.ndarray] = None,
    ) -> DistanceEstimate:
        """Estimate metric distance and bearing for a single PersonDetection."""
        bearing = self.pixel_to_bearing(det.cx, det.img_width)

        # Angular half-width of the inner 50% of the person's torso
        b_left = self.pixel_to_bearing(det.x1 + 0.25 * det.width, det.img_width)
        b_right = self.pixel_to_bearing(det.x2 - 0.25 * det.width, det.img_width)
        half_ang = max(math.radians(4.0), min(math.radians(10.0), 0.5 * abs(b_left - b_right)))

        # --- Tier 1: LiDAR bearing fusion ---
        if lidar_points_body is not None and len(lidar_points_body) > 0:
            d_lidar = self._estimate_from_lidar(lidar_points_body, bearing, half_ang)
            if d_lidar is not None:
                return DistanceEstimate(distance_m=d_lidar, bearing_rad=bearing, source="lidar_fusion", valid=True)

        # --- Tier 2: Aligned depth image ROI ---
        if depth_map_m is not None and depth_map_m.ndim == 2:
            d_depth = self._estimate_from_depth(depth_map_m, det)
            if d_depth is not None:
                return DistanceEstimate(distance_m=d_depth, bearing_rad=bearing, source="depth_roi", valid=True)

        # --- Tier 3: Monocular pinhole fallback ---
        d_mono = self._estimate_monocular(det)
        return DistanceEstimate(
            distance_m=d_mono,
            bearing_rad=bearing,
            source="monocular_est",
            valid=(self.min_range_m <= d_mono <= self.max_range_m),
        )

    def _estimate_from_lidar(
        self, pts: np.ndarray, bearing: float, half_ang: float
    ) -> Optional[float]:
        # Accept Nx2 (already z-filtered) or Nx3 body-frame points
        if pts.ndim != 2 or pts.shape[1] < 2:
            return None
        if pts.shape[1] >= 3:
            z_mask = (pts[:, 2] >= 0.35) & (pts[:, 2] <= 1.65)
            xy = pts[z_mask, :2]
        else:
            xy = pts[:, :2]
        if len(xy) == 0:
            return None

        # Only points in front of the robot
        front = xy[:, 0] > 0.25
        xy = xy[front]
        if len(xy) == 0:
            return None

        angles = np.arctan2(xy[:, 1], xy[:, 0])
        dists = np.hypot(xy[:, 0], xy[:, 1])
        mask = (
            (np.abs(angles - bearing) <= half_ang)
            & (dists >= self.min_range_m)
            & (dists <= self.max_range_m)
        )
        sector_d = dists[mask]
        if len(sector_d) < 3:
            return None

        # 20th percentile rejects background wall points leaking past the person's shoulders
        est = float(np.percentile(sector_d, 20))
        if self.min_range_m <= est <= self.max_range_m:
            return round(est, 3)
        return None

    def _estimate_from_depth(self, depth_m: np.ndarray, det: PersonDetection) -> Optional[float]:
        dh, dw = depth_m.shape[:2]
        sx = dw / float(max(1, det.img_width))
        sy = dh / float(max(1, det.img_height))
        rx1 = max(0, int((det.x1 + 0.35 * det.width) * sx))
        rx2 = min(dw, int((det.x1 + 0.65 * det.width) * sx))
        ry1 = max(0, int((det.y1 + 0.22 * det.height) * sy))
        ry2 = min(dh, int((det.y1 + 0.57 * det.height) * sy))
        if rx2 <= rx1 + 2 or ry2 <= ry1 + 2:
            return None
        patch = depth_m[ry1:ry2, rx1:rx2]
        valid = patch[np.isfinite(patch) & (patch >= self.min_range_m) & (patch <= self.max_range_m)]
        if len(valid) < 8:
            return None
        return round(float(np.median(valid)), 3)

    def _estimate_monocular(self, det: PersonDetection) -> float:
        fy = (0.5 * float(max(1, det.img_height))) / math.tan(0.5 * self.vfov_rad)
        # If person is cropped at top or bottom of frame, bbox height underestimates full height -> closer
        cropped = (det.y1 <= 4) or (det.y2 >= det.img_height - 4)
        eff_h = det.height * (1.25 if cropped else 1.0)
        d = (fy * self.ref_person_height_m) / max(24.0, float(eff_h))
        return round(float(max(self.min_range_m, min(self.max_range_m, d))), 3)
