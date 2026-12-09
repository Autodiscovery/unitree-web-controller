"""
Closest-Human Acquisition & Persistent Target Tracker for Follow Me mode.

State Machine:
  - acquiring:    waiting for 2 consecutive detections of the closest human in FoV
  - following:    locked onto target human and actively tracking distance/bearing
  - searching:    target temporarily occluded (< 4.0 s); holds last bearing for gentle scan
  - lost_paused:  target lost > 4.0 s; robot halts and awaits re-appearance
"""

import math
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from follow.distance_estimator import DistanceEstimate, DistanceEstimator
from follow.person_detector import PersonDetection


def bbox_iou(a: Tuple[int, int, int, int], b: Tuple[int, int, int, int]) -> float:
    ix1 = max(a[0], b[0])
    iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2])
    iy2 = min(a[3], b[3])
    iw = max(0, ix2 - ix1)
    ih = max(0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(1, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(1, (b[2] - b[0]) * (b[3] - b[1]))
    return float(inter) / float(area_a + area_b - inter)


@dataclass
class TrackedTarget:
    bbox: Tuple[int, int, int, int]
    img_width: int
    img_height: int
    confidence: float
    distance_m: float
    bearing_rad: float
    distance_source: str
    last_seen_ts: float
    torso_hist: Optional[np.ndarray] = None

    @property
    def x_body(self) -> float:
        return self.distance_m * math.cos(self.bearing_rad)

    @property
    def y_body(self) -> float:
        return self.distance_m * math.sin(self.bearing_rad)

    def to_dict(self) -> dict:
        return {
            "bbox": list(self.bbox),
            "img_width": int(self.img_width),
            "img_height": int(self.img_height),
            "confidence": round(float(self.confidence), 3),
            "distance_m": round(float(self.distance_m), 2),
            "bearing_deg": round(math.degrees(self.bearing_rad), 1),
            "distance_source": self.distance_source,
        }


class ClosestTargetTracker:
    """Locks onto the closest human in camera FoV and maintains smooth tracking."""

    def __init__(
        self,
        estimator: Optional[DistanceEstimator] = None,
        min_acquire_frames: int = 2,
        min_range_m: float = 0.50,
        max_range_m: float = 5.00,
        search_timeout_sec: float = 4.0,
        ema_alpha: float = 0.35,
    ):
        self.estimator = estimator or DistanceEstimator()
        self.min_acquire_frames = int(min_acquire_frames)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)
        self.search_timeout_sec = float(search_timeout_sec)
        self.ema_alpha = float(ema_alpha)

        self.state: str = "acquiring"  # acquiring | tracking | searching | lost_paused
        self.target: Optional[TrackedTarget] = None
        self.all_candidates: List[Tuple[PersonDetection, DistanceEstimate]] = []
        self._acquire_streak = 0
        self._pending_bbox: Optional[Tuple[int, int, int, int]] = None
        self._lost_since: float = 0.0

    def reset(self):
        self.state = "acquiring"
        self.target = None
        self.all_candidates = []
        self._acquire_streak = 0
        self._pending_bbox = None
        self._lost_since = 0.0

    def update(
        self,
        detections: List[PersonDetection],
        lidar_points_body: Optional[np.ndarray] = None,
        depth_map_m: Optional[np.ndarray] = None,
        now: Optional[float] = None,
    ) -> Tuple[str, Optional[TrackedTarget]]:
        """Update tracker with detections from a new camera frame."""
        ts = time.monotonic() if now is None else float(now)

        candidates: List[Tuple[PersonDetection, DistanceEstimate]] = []
        for det in detections:
            est = self.estimator.estimate(det, lidar_points_body=lidar_points_body, depth_map_m=depth_map_m)
            if self.min_range_m <= est.distance_m <= self.max_range_m:
                candidates.append((det, est))
        self.all_candidates = candidates

        # --- Case 1: Already locked (tracking or searching) ---
        if self.target is not None:
            matched = self._match_locked_target(candidates)
            if matched is not None:
                det, est = matched
                a = self.ema_alpha
                sm_d = (1.0 - a) * self.target.distance_m + a * est.distance_m
                sm_b = (1.0 - a) * self.target.bearing_rad + a * est.bearing_rad
                hist = self.target.torso_hist
                if det.torso_hist is not None:
                    if hist is not None and len(hist) == len(det.torso_hist):
                        blended = 0.85 * hist + 0.15 * det.torso_hist
                        nrm = float(np.linalg.norm(blended))
                        hist = (blended / nrm).astype(np.float32) if nrm > 1e-6 else det.torso_hist
                    else:
                        hist = det.torso_hist
                self.target = TrackedTarget(
                    bbox=det.bbox,
                    img_width=det.img_width,
                    img_height=det.img_height,
                    confidence=det.confidence,
                    distance_m=sm_d,
                    bearing_rad=sm_b,
                    distance_source=est.source,
                    last_seen_ts=ts,
                    torso_hist=hist,
                )
                self.state = "tracking"
                self._lost_since = 0.0
                return self.state, self.target

            # No match to locked target in this frame
            if self._lost_since <= 0.0:
                self._lost_since = ts
            lost_dt = ts - self._lost_since
            if lost_dt < self.search_timeout_sec:
                self.state = "searching"
                return self.state, self.target

            # Lost past timeout -> transition to lost_paused (and allow re-acquiring closest if someone appears)
            self.state = "lost_paused"
            self.target = None
            self._acquire_streak = 0
            self._pending_bbox = None
            if candidates:
                # Immediately start re-acquiring closest human now in view
                return self._acquire_closest(candidates, ts)
            return self.state, None

        # --- Case 2: Acquiring / Re-acquiring closest human ---
        return self._acquire_closest(candidates, ts)

    def _acquire_closest(
        self, candidates: List[Tuple[PersonDetection, DistanceEstimate]], ts: float
    ) -> Tuple[str, Optional[TrackedTarget]]:
        if not candidates:
            self._acquire_streak = 0
            self._pending_bbox = None
            if self.state != "lost_paused":
                self.state = "acquiring"
            return self.state, None

        # Pick the CLOSEST human in camera FoV (tie-break by proximity to center)
        candidates_sorted = sorted(
            candidates,
            key=lambda item: (round(item[1].distance_m, 2), abs(item[1].bearing_rad)),
        )
        det, est = candidates_sorted[0]

        if self._pending_bbox is not None and bbox_iou(self._pending_bbox, det.bbox) >= 0.25:
            self._acquire_streak += 1
        else:
            self._acquire_streak = 1
        self._pending_bbox = det.bbox

        if self._acquire_streak >= self.min_acquire_frames:
            self.target = TrackedTarget(
                bbox=det.bbox,
                img_width=det.img_width,
                img_height=det.img_height,
                confidence=det.confidence,
                distance_m=est.distance_m,
                bearing_rad=est.bearing_rad,
                distance_source=est.source,
                last_seen_ts=ts,
                torso_hist=det.torso_hist,
            )
            self.state = "tracking"
            self._lost_since = 0.0
            return self.state, self.target

        if self.state != "lost_paused":
            self.state = "acquiring"
        return self.state, None

    def _match_locked_target(
        self, candidates: List[Tuple[PersonDetection, DistanceEstimate]]
    ) -> Optional[Tuple[PersonDetection, DistanceEstimate]]:
        if not candidates or self.target is None:
            return None

        best_score = -1.0
        best_item = None
        tx, ty = self.target.x_body, self.target.y_body

        for det, est in candidates:
            iou = bbox_iou(self.target.bbox, det.bbox)
            spatial_dist = math.hypot(est.x_body - tx, est.y_body - ty)
            spatial_score = max(0.0, 1.0 - spatial_dist / 1.10)

            hist_score = 0.0
            if (
                self.target.torso_hist is not None
                and det.torso_hist is not None
                and len(self.target.torso_hist) == len(det.torso_hist)
            ):
                hist_score = float(max(0.0, np.dot(self.target.torso_hist, det.torso_hist)))

            # Require reasonable geometric continuity so we don't jump to a distant passerby
            if iou < 0.08 and spatial_dist > 0.85:
                continue

            score = 0.45 * iou + 0.40 * spatial_score + 0.15 * hist_score
            if score > best_score:
                best_score = score
                best_item = (det, est)

        if best_score < 0.18:
            return None
        return best_item
