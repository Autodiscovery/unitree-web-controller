"""
Live LiDAR point cloud ingestion for Unitree humanoids (Livox MID-360 / Unitree L2).

Listens natively to Livox MID-360 UDP point-cloud frames (SDK2 protocol, port 56300,
data_type=1 32-bit Cartesian mm, 96 points/packet) so live 3D scans and obstacle
avoidance work immediately on PC2 without requiring a custom ROS build.
Also supports injecting simulated scans for unit tests or external ROS2 bridges.
"""

import collections
import socket
import struct
import threading
import time
from typing import Optional

import numpy as np


LIVOX_POINT_DATA_PORT = 56300
LIVOX_HEADER_SIZE = 36
LIVOX_TYPE1_POINT_DTYPE = np.dtype(
    [("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("refl", "u1"), ("tag", "u1")]
)


class LidarBridge:
    """Thread-safe rolling 3D LiDAR scan buffer in robot body frame."""

    def __init__(
        self,
        udp_port: int = LIVOX_POINT_DATA_PORT,
        window_sec: float = 0.25,
        min_range_m: float = 0.25,
        max_range_m: float = 15.0,
    ):
        self.udp_port = int(udp_port)
        self.window_sec = float(window_sec)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._chunks = collections.deque(maxlen=120)
        self._last_packet_ts = 0.0
        self._packets_received = 0
        self._last_error: Optional[str] = None
        self._simulated_points: Optional[np.ndarray] = None
        self._simulated_ts = 0.0

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._udp_loop, name="lidar-udp", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def inject_scan(self, points_xyz: np.ndarray):
        """Inject body-frame Nx3 float32 points (for tests, simulators, or ROS2 bridge)."""
        pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
        with self._lock:
            self._simulated_points = pts
            self._simulated_ts = time.time()

    def clear_injected_scan(self):
        with self._lock:
            self._simulated_points = None
            self._simulated_ts = 0.0

    def get_latest_scan_body(self, z_min: Optional[float] = None, z_max: Optional[float] = None) -> np.ndarray:
        """Return recent body-frame Nx3 float32 points within range & optional height band."""
        now = time.time()
        with self._lock:
            if self._simulated_points is not None and (now - self._simulated_ts) < 2.0:
                pts = self._simulated_points.copy()
            else:
                valid_chunks = [arr for ts, arr in self._chunks if (now - ts) <= self.window_sec]
                if not valid_chunks:
                    return np.zeros((0, 3), dtype=np.float32)
                pts = np.vstack(valid_chunks)

        if len(pts) == 0:
            return pts
        r2 = pts[:, 0] * pts[:, 0] + pts[:, 1] * pts[:, 1]
        mask = (r2 >= self.min_range_m * self.min_range_m) & (r2 <= self.max_range_m * self.max_range_m)
        if z_min is not None:
            mask &= pts[:, 2] >= z_min
        if z_max is not None:
            mask &= pts[:, 2] <= z_max
        return pts[mask]

    def get_status(self) -> dict:
        now = time.time()
        with self._lock:
            age = (now - self._last_packet_ts) if self._last_packet_ts > 0 else None
            sim_live = self._simulated_points is not None and (now - self._simulated_ts) < 2.0
            return {
                "udp_port": self.udp_port,
                "live": (age is not None and age < 1.5) or sim_live,
                "source": "simulated" if sim_live else ("livox_mid360_udp" if (age is not None and age < 1.5) else "waiting"),
                "packets_received": self._packets_received,
                "last_error": self._last_error,
            }

    def _udp_loop(self):
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", self.udp_port))
            sock.settimeout(0.5)
            self._last_error = None
        except Exception as exc:
            self._last_error = f"LiDAR UDP bind port {self.udp_port} failed: {exc}"
            if sock is not None:
                sock.close()
            return

        try:
            while not self._stop_event.is_set():
                try:
                    data, _ = sock.recvfrom(4096)
                except socket.timeout:
                    continue
                except Exception as exc:
                    self._last_error = str(exc)
                    time.sleep(0.2)
                    continue

                if len(data) < LIVOX_HEADER_SIZE + 14:
                    continue
                # Livox SDK2 header: version(1), length(2), time_interval(2), dot_num(2), udp_cnt(2), frame_cnt(1), data_type(1)
                dot_num = struct.unpack_from("<H", data, 5)[0]
                data_type = data[10]
                if data_type != 1:
                    continue
                payload = data[LIVOX_HEADER_SIZE:]
                count = min(dot_num, len(payload) // LIVOX_TYPE1_POINT_DTYPE.itemsize)
                if count <= 0:
                    continue
                arr = np.frombuffer(payload[: count * LIVOX_TYPE1_POINT_DTYPE.itemsize], dtype=LIVOX_TYPE1_POINT_DTYPE)
                pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32) * 0.001
                nonzero = (pts[:, 0] != 0.0) | (pts[:, 1] != 0.0) | (pts[:, 2] != 0.0)
                pts = pts[nonzero]
                if len(pts) > 0:
                    now = time.time()
                    with self._lock:
                        self._chunks.append((now, pts))
                        self._last_packet_ts = now
                        self._packets_received += 1
        finally:
            sock.close()
