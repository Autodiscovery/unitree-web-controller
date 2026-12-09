"""
On-robot persistent storage for 3D maps (.pcd), 2D occupancy grids (.pgm/.yaml),
waypoints (waypoints.json), and missions (missions.json), plus unitree_ui-compatible
.zip import/export.

Stored locally on PC2 (/home/unitree/unitree_maps/) so the Web UI and On-Robot
Voice Controller share a single source of truth.
"""

import io
import json
import math
import os
import secrets
import shutil
import time
import zipfile
from pathlib import Path
from threading import RLock
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from robots.base import wrap_angle


DEFAULT_MAPS_DIR = Path(os.getenv("UNITREE_MAPS_DIR", str(Path.home() / "unitree_maps")))


def write_pcd_xyz(path: Path, points: np.ndarray):
    """Write Nx3 float32 points to an ASCII PCD file (portable across PCL/Open3D/Three.js)."""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    n = len(pts)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA ascii\n"
    )
    with open(path, "w", encoding="utf-8") as f:
        f.write(header)
        for p in pts:
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")


def read_pcd_xyz(path: Path) -> np.ndarray:
    """Read ASCII or binary XYZ PCD into an Nx3 float32 numpy array."""
    if not path.exists():
        return np.zeros((0, 3), dtype=np.float32)

    with open(path, "rb") as f:
        raw = f.read()

    # Parse header lines until DATA
    header_end = 0
    data_mode = "ascii"
    fields = ["x", "y", "z"]
    sizes = [4, 4, 4]
    types = ["F", "F", "F"]
    n_points = 0

    lines = raw.splitlines(keepends=True)
    for line_bytes in lines:
        header_end += len(line_bytes)
        line = line_bytes.decode("ascii", errors="ignore").strip()
        if line.startswith("FIELDS"):
            fields = line.split()[1:]
        elif line.startswith("SIZE"):
            sizes = [int(x) for x in line.split()[1:]]
        elif line.startswith("TYPE"):
            types = line.split()[1:]
        elif line.startswith("POINTS"):
            n_points = int(line.split()[1])
        elif line.startswith("DATA"):
            data_mode = line.split()[1].lower()
            break

    body = raw[header_end:]
    if data_mode == "ascii":
        pts = []
        ix = fields.index("x") if "x" in fields else 0
        iy = fields.index("y") if "y" in fields else 1
        iz = fields.index("z") if "z" in fields else 2
        for line in body.decode("ascii", errors="ignore").splitlines():
            parts = line.split()
            if len(parts) > max(ix, iy, iz):
                try:
                    pts.append((float(parts[ix]), float(parts[iy]), float(parts[iz])))
                except ValueError:
                    pass
        return np.asarray(pts, dtype=np.float32).reshape(-1, 3)

    if data_mode == "binary" and n_points > 0:
        # Build structured numpy dtype for binary PCD
        type_map = {("F", 4): "f4", ("F", 8): "f8", ("I", 4): "i4", ("U", 4): "u4", ("U", 1): "u1", ("U", 2): "u2"}
        dt_fields = []
        for idx, (fn, sz, tp) in enumerate(zip(fields, sizes, types)):
            dt_fields.append((fn if fn not in [d[0] for d in dt_fields] else f"f{idx}", type_map.get((tp, sz), f"V{sz}")))
        dt = np.dtype(dt_fields)
        count = min(n_points, len(body) // dt.itemsize)
        arr = np.frombuffer(body[: count * dt.itemsize], dtype=dt)
        return np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32)

    return np.zeros((0, 3), dtype=np.float32)


def build_occupancy_grid_from_cloud(
    points_xyz: np.ndarray,
    trajectory_xy: Optional[List[Tuple[float, float]]] = None,
    resolution: float = 0.05,
    z_min: float = 0.15,
    z_max: float = 1.85,
    padding_m: float = 1.5,
) -> Tuple[np.ndarray, Dict]:
    """
    Project a 3D point cloud into a 2D occupancy grid (uint8 PGM convention:
    0 = occupied, 205 = unknown, 254 = free) + origin/resolution metadata.
    """
    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    traj = np.asarray(trajectory_xy, dtype=np.float32).reshape(-1, 2) if trajectory_xy else np.zeros((0, 2), dtype=np.float32)

    if len(pts) == 0 and len(traj) == 0:
        grid = np.full((100, 100), 254, dtype=np.uint8)
        meta = {"resolution": resolution, "origin": [-2.5, -2.5, 0.0], "width": 100, "height": 100}
        return grid, meta

    all_xy = pts[:, :2] if len(traj) == 0 else (traj if len(pts) == 0 else np.vstack([pts[:, :2], traj]))
    min_x = float(np.min(all_xy[:, 0])) - padding_m
    max_x = float(np.max(all_xy[:, 0])) + padding_m
    min_y = float(np.min(all_xy[:, 1])) - padding_m
    max_y = float(np.max(all_xy[:, 1])) + padding_m

    width = max(40, min(4000, int(math.ceil((max_x - min_x) / resolution))))
    height = max(40, min(4000, int(math.ceil((max_y - min_y) / resolution))))

    # Initialize unknown (205); carve floor/ground as free (254) and walls/obstacles as occupied (0)
    # Inspired by CRUSH ground_filter: separate ground returns from vertical wall/obstacle returns.
    grid = np.full((height, width), 254, dtype=np.uint8)

    if len(pts) > 0:
        # Adaptive ground elevation estimate (5th percentile of low points)
        low_pts = pts[pts[:, 2] < (z_min + 0.45)]
        z_ground = float(np.percentile(low_pts[:, 2], 10)) if len(low_pts) >= 20 else 0.0
        eff_z_min = max(z_min, z_ground + 0.16)
        eff_z_max = z_ground + z_max

        # Ground hits mark known navigable floor (254)
        ground_mask = (pts[:, 2] >= z_ground - 0.15) & (pts[:, 2] < eff_z_min)
        g_pts = pts[ground_mask]
        if len(g_pts) > 0:
            gc = np.floor((g_pts[:, 0] - min_x) / resolution).astype(np.int32)
            gr = (height - 1) - np.floor((g_pts[:, 1] - min_y) / resolution).astype(np.int32)
            gv = (gc >= 0) & (gc < width) & (gr >= 0) & (gr < height)
            grid[gr[gv], gc[gv]] = 254

        # Wall / obstacle hits within humanoid height band mark occupied (0)
        obs_mask = (pts[:, 2] >= eff_z_min) & (pts[:, 2] <= eff_z_max)
        obs = pts[obs_mask]
        if len(obs) > 0:
            cols = np.floor((obs[:, 0] - min_x) / resolution).astype(np.int32)
            rows = (height - 1) - np.floor((obs[:, 1] - min_y) / resolution).astype(np.int32)
            valid = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
            grid[rows[valid], cols[valid]] = 0

    # Carve known-free robot trajectory corridor so walked paths stay navigable
    if len(traj) > 0:
        radius_px = max(2, int(round(0.30 / resolution)))
        for xy in traj:
            c = int(math.floor((xy[0] - min_x) / resolution))
            r = (height - 1) - int(math.floor((xy[1] - min_y) / resolution))
            if 0 <= c < width and 0 <= r < height:
                cv2.circle(grid, (c, r), radius_px, 254, -1)

    meta = {
        "resolution": float(resolution),
        "origin": [round(min_x, 4), round(min_y, 4), 0.0],
        "width": int(width),
        "height": int(height),
    }
    return grid, meta


class MapStore:
    """Thread-safe persistent CRUD for maps, waypoints, and missions on PC2."""

    def __init__(self, base_dir: Optional[Path] = None):
        self.base_dir = Path(base_dir or DEFAULT_MAPS_DIR)
        self.base_dir.mkdir(parents=True, exist_ok=True)
        self._lock = RLock()

    def _index_path(self) -> Path:
        return self.base_dir / "index.json"

    def _map_dir(self, map_id: str) -> Path:
        safe_id = "".join(c for c in str(map_id) if c.isalnum() or c in ("-", "_"))
        if not safe_id:
            raise ValueError("Invalid map_id")
        return self.base_dir / safe_id

    def _read_json(self, path: Path, default):
        if not path.exists():
            return default
        try:
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return default

    def _write_json(self, path: Path, data):
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(path.suffix + ".tmp")
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
        os.replace(tmp, path)

    # ---------------- Maps ----------------
    def list_maps(self) -> List[Dict]:
        with self._lock:
            entries = self._read_json(self._index_path(), [])
            valid = []
            for e in entries:
                mdir = self._map_dir(e["id"])
                if mdir.exists():
                    wps = self._read_json(mdir / "waypoints.json", [])
                    missions = self._read_json(mdir / "missions.json", [])
                    item = dict(e)
                    item["waypoint_count"] = len(wps)
                    item["mission_count"] = len(missions)
                    valid.append(item)
            return valid

    def save_map(
        self,
        name: str,
        points_xyz: np.ndarray,
        trajectory_xy: Optional[List[Tuple[float, float]]] = None,
        robot_type: str = "G1",
        resolution: float = 0.05,
        z_min: float = 0.15,
        z_max: float = 1.85,
        map_id: Optional[str] = None,
    ) -> Dict:
        with self._lock:
            mid = map_id or f"map_{int(time.time())}_{secrets.token_hex(3)}"
            mdir = self._map_dir(mid)
            mdir.mkdir(parents=True, exist_ok=True)

            pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
            write_pcd_xyz(mdir / "map.pcd", pts)

            grid, grid_meta = build_occupancy_grid_from_cloud(
                pts,
                trajectory_xy=trajectory_xy,
                resolution=resolution,
                z_min=z_min,
                z_max=z_max,
            )
            cv2.imwrite(str(mdir / "map.pgm"), grid)

            yaml_text = (
                "image: map.pgm\n"
                f"resolution: {grid_meta['resolution']}\n"
                f"origin: [{grid_meta['origin'][0]}, {grid_meta['origin'][1]}, {grid_meta['origin'][2]}]\n"
                "negate: 0\n"
                "occupied_thresh: 0.65\n"
                "free_thresh: 0.196\n"
            )
            (mdir / "map.yaml").write_text(yaml_text, encoding="utf-8")
            (mdir / "map.txt").write_text(
                f"{grid_meta['resolution']} {grid_meta['origin'][0]} {grid_meta['origin'][1]}\n",
                encoding="utf-8",
            )

            meta = {
                "id": mid,
                "name": name.strip() or mid,
                "robot_type": robot_type,
                "created_at": time.time(),
                "point_count": int(len(pts)),
                **grid_meta,
            }
            self._write_json(mdir / "metadata.json", meta)
            if not (mdir / "waypoints.json").exists():
                self._write_json(mdir / "waypoints.json", [])
            if not (mdir / "missions.json").exists():
                self._write_json(mdir / "missions.json", [])

            index = [e for e in self._read_json(self._index_path(), []) if e.get("id") != mid]
            index.insert(0, meta)
            self._write_json(self._index_path(), index)
            return meta

    def load_map(self, map_id: str) -> Tuple[Dict, np.ndarray, np.ndarray]:
        """Return (metadata, points_xyz, grid_pgm)."""
        with self._lock:
            mdir = self._map_dir(map_id)
            if not mdir.exists():
                raise FileNotFoundError(f"Map '{map_id}' not found")
            meta = self._read_json(mdir / "metadata.json", {"id": map_id, "name": map_id, "resolution": 0.05, "origin": [0.0, 0.0, 0.0]})
            pts = read_pcd_xyz(mdir / "map.pcd")
            pgm_path = mdir / "map.pgm"
            if pgm_path.exists():
                grid = cv2.imread(str(pgm_path), cv2.IMREAD_GRAYSCALE)
            else:
                grid, grid_meta = build_occupancy_grid_from_cloud(pts)
                meta.update(grid_meta)
                cv2.imwrite(str(pgm_path), grid)
            return meta, pts, grid

    def delete_map(self, map_id: str) -> bool:
        with self._lock:
            mdir = self._map_dir(map_id)
            if mdir.exists():
                shutil.rmtree(mdir)
            index = [e for e in self._read_json(self._index_path(), []) if e.get("id") != map_id]
            self._write_json(self._index_path(), index)
            return True

    def export_map_zip(self, map_id: str) -> bytes:
        with self._lock:
            mdir = self._map_dir(map_id)
            if not mdir.exists():
                raise FileNotFoundError(f"Map '{map_id}' not found")
            buf = io.BytesIO()
            with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as zf:
                for fname in ("metadata.json", "map.pcd", "map.pgm", "map.yaml", "map.txt", "waypoints.json", "missions.json"):
                    fpath = mdir / fname
                    if fpath.exists():
                        zf.write(fpath, arcname=fname)
            return buf.getvalue()

    def import_map_zip(self, zip_bytes: bytes, override_name: Optional[str] = None) -> Dict:
        with self._lock:
            buf = io.BytesIO(zip_bytes)
            with zipfile.ZipFile(buf, "r") as zf:
                names = set(zf.namelist())
                if "map.pcd" not in names:
                    raise ValueError("Invalid map bundle: missing map.pcd")
                meta = {}
                if "metadata.json" in names:
                    meta = json.loads(zf.read("metadata.json").decode("utf-8"))
                mid = f"map_{int(time.time())}_{secrets.token_hex(3)}"
                mdir = self._map_dir(mid)
                mdir.mkdir(parents=True, exist_ok=True)
                for fname in ("map.pcd", "map.pgm", "map.yaml", "map.txt", "waypoints.json", "missions.json"):
                    if fname in names:
                        (mdir / fname).write_bytes(zf.read(fname))

                pts = read_pcd_xyz(mdir / "map.pcd")
                if not (mdir / "map.pgm").exists():
                    grid, grid_meta = build_occupancy_grid_from_cloud(pts)
                    cv2.imwrite(str(mdir / "map.pgm"), grid)
                    meta.update(grid_meta)
                else:
                    grid = cv2.imread(str(mdir / "map.pgm"), cv2.IMREAD_GRAYSCALE)
                    meta.setdefault("height", int(grid.shape[0]))
                    meta.setdefault("width", int(grid.shape[1]))
                    meta.setdefault("resolution", 0.05)
                    meta.setdefault("origin", [-grid.shape[1] * 0.025, -grid.shape[0] * 0.025, 0.0])

                meta["id"] = mid
                meta["name"] = (override_name or meta.get("name") or mid).strip()
                meta["point_count"] = int(len(pts))
                meta.setdefault("created_at", time.time())
                self._write_json(mdir / "metadata.json", meta)
                if not (mdir / "waypoints.json").exists():
                    self._write_json(mdir / "waypoints.json", [])
                if not (mdir / "missions.json").exists():
                    self._write_json(mdir / "missions.json", [])

                index = self._read_json(self._index_path(), [])
                index.insert(0, meta)
                self._write_json(self._index_path(), index)
                return meta

    # ---------------- Waypoints ----------------
    def list_waypoints(self, map_id: str) -> List[Dict]:
        with self._lock:
            return self._read_json(self._map_dir(map_id) / "waypoints.json", [])

    def add_waypoint(
        self,
        map_id: str,
        x: float,
        y: float,
        yaw: float = 0.0,
        name: Optional[str] = None,
        xy_tolerance: float = 0.20,
        yaw_tolerance: float = 0.22,
        dwell_sec: float = 0.0,
        arrival_action: Optional[str] = None,
    ) -> Dict:
        with self._lock:
            mdir = self._map_dir(map_id)
            if not mdir.exists():
                raise FileNotFoundError(f"Map '{map_id}' not found")
            wps = self.list_waypoints(map_id)
            next_idx = max([int(w.get("index", 0)) for w in wps] + [0]) + 1
            wp = {
                "id": f"wp_{next_idx}_{secrets.token_hex(2)}",
                "index": next_idx,
                "name": (name.strip() if name else f"Waypoint {next_idx}"),
                "x": round(float(x), 4),
                "y": round(float(y), 4),
                "yaw": round(wrap_angle(float(yaw)), 4),
                "xy_tolerance": float(xy_tolerance),
                "yaw_tolerance": float(yaw_tolerance),
                "dwell_sec": float(dwell_sec),
                "arrival_action": arrival_action,
            }
            wps.append(wp)
            self._write_json(mdir / "waypoints.json", wps)
            return wp

    def update_waypoint(self, map_id: str, wp_id: str, patch: Dict) -> Optional[Dict]:
        with self._lock:
            wps = self.list_waypoints(map_id)
            updated = None
            for w in wps:
                if w["id"] == wp_id:
                    for key in ("name", "x", "y", "yaw", "xy_tolerance", "yaw_tolerance", "dwell_sec", "arrival_action"):
                        if key in patch:
                            val = patch[key]
                            if key == "yaw":
                                val = round(wrap_angle(float(val)), 4)
                            elif key in ("x", "y", "xy_tolerance", "yaw_tolerance", "dwell_sec"):
                                val = round(float(val), 4)
                            w[key] = val
                    updated = w
                    break
            if updated is not None:
                self._write_json(self._map_dir(map_id) / "waypoints.json", wps)
            return updated

    def delete_waypoint(self, map_id: str, wp_id: str) -> bool:
        with self._lock:
            wps = [w for w in self.list_waypoints(map_id) if w["id"] != wp_id]
            self._write_json(self._map_dir(map_id) / "waypoints.json", wps)
            # Also prune deleted waypoint from missions
            missions = self.list_missions(map_id)
            for m in missions:
                m["waypoint_ids"] = [wid for wid in m.get("waypoint_ids", []) if wid != wp_id]
            self._write_json(self._map_dir(map_id) / "missions.json", missions)
            return True

    def find_waypoint(self, map_id: str, ref) -> Optional[Dict]:
        """Find waypoint by id, numeric 1-based index, or case-insensitive name."""
        wps = self.list_waypoints(map_id)
        ref_str = str(ref).strip()
        for w in wps:
            if w["id"] == ref_str:
                return w
        if ref_str.isdigit():
            idx = int(ref_str)
            for w in wps:
                if int(w.get("index", -1)) == idx:
                    return w
            if 1 <= idx <= len(wps):
                return wps[idx - 1]
        ref_low = ref_str.lower()
        for w in wps:
            if str(w.get("name", "")).lower() == ref_low:
                return w
        for w in wps:
            if ref_low in str(w.get("name", "")).lower():
                return w
        return None

    # ---------------- Missions ----------------
    def list_missions(self, map_id: str) -> List[Dict]:
        with self._lock:
            return self._read_json(self._map_dir(map_id) / "missions.json", [])

    def save_mission(
        self,
        map_id: str,
        name: str,
        waypoint_ids: List[str],
        repeat: bool = False,
        repeat_count: int = -1,
        ping_pong: bool = False,
        dwell_sec: float = 0.0,
        max_linear_speed: float = 0.45,
        obstacle_avoidance: bool = True,
        mission_id: Optional[str] = None,
    ) -> Dict:
        with self._lock:
            mdir = self._map_dir(map_id)
            if not mdir.exists():
                raise FileNotFoundError(f"Map '{map_id}' not found")
            missions = self.list_missions(map_id)
            mid = mission_id or f"mission_{len(missions) + 1}_{secrets.token_hex(2)}"
            record = {
                "id": mid,
                "name": name.strip() or f"Mission {len(missions) + 1}",
                "waypoint_ids": list(waypoint_ids),
                "repeat": bool(repeat),
                "repeat_count": int(repeat_count),
                "ping_pong": bool(ping_pong),
                "dwell_sec": float(dwell_sec),
                "max_linear_speed": float(max_linear_speed),
                "obstacle_avoidance": bool(obstacle_avoidance),
                "updated_at": time.time(),
            }
            replaced = False
            for i, m in enumerate(missions):
                if m["id"] == mid:
                    missions[i] = record
                    replaced = True
                    break
            if not replaced:
                missions.append(record)
            self._write_json(mdir / "missions.json", missions)
            return record

    def delete_mission(self, map_id: str, mission_id: str) -> bool:
        with self._lock:
            missions = [m for m in self.list_missions(map_id) if m["id"] != mission_id]
            self._write_json(self._map_dir(map_id) / "missions.json", missions)
            return True

    def find_mission(self, map_id: str, ref=None) -> Optional[Dict]:
        missions = self.list_missions(map_id)
        if not missions:
            return None
        if ref is None or str(ref).strip() == "":
            return missions[0]
        ref_str = str(ref).strip()
        for m in missions:
            if m["id"] == ref_str:
                return m
        if ref_str.isdigit():
            idx = int(ref_str)
            if 1 <= idx <= len(missions):
                return missions[idx - 1]
        ref_low = ref_str.lower()
        for m in missions:
            if str(m.get("name", "")).lower() == ref_low:
                return m
        for m in missions:
            if ref_low in str(m.get("name", "")).lower():
                return m
        return None
