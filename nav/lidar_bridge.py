"""
Live 3D LiDAR & IMU ingestion for Unitree humanoids (Livox MID-360 / Unitree L2).

Primary backend:
  - Uses the onboard Livox SDK2 shared library (`/usr/local/lib/liblivox_lidar_sdk_shared.so`)
    configured with the CRUSH MID-360 network layout (host eth0 IP <-> 192.168.123.120).
  - Automatically computes real-time gravity-leveled upright body coordinates (+Z up,
    floor near Z = 0.0 m) from the MID-360's built-in IMU so inverted head mounts
    (like Unitree G1's upside-down tilted MID-360) produce clean upright scans!

Fallbacks:
  - Passive Livox UDP listener if liblivox_lidar_sdk_shared.so is unavailable.
  - Direct `inject_scan()` hook for unit tests and simulators.
"""

import collections
import ctypes
import json
import math
import os
import re
import socket
import struct
import subprocess
import tempfile
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np


LIVOX_SDK_SO = Path(os.getenv("LIVOX_SDK_SO", "/usr/local/lib/liblivox_lidar_sdk_shared.so"))
LIVOX_DEFAULT_LIDAR_IP = os.getenv("LIVOX_LIDAR_IP", "192.168.123.120")
LIVOX_POINT_DATA_PORT = 56300
LIVOX_HEADER_SIZE = 36
LIVOX_TYPE1_POINT_DTYPE = np.dtype(
    [("x", "<i4"), ("y", "<i4"), ("z", "<i4"), ("refl", "u1"), ("tag", "u1")]
)
LIVOX_IMU_DTYPE = np.dtype(
    [("gx", "<f4"), ("gy", "<f4"), ("gz", "<f4"), ("ax", "<f4"), ("ay", "<f4"), ("az", "<f4")]
)


class _LivoxEthPacket(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("version", ctypes.c_uint8),
        ("length", ctypes.c_uint16),
        ("time_interval", ctypes.c_uint16),
        ("dot_num", ctypes.c_uint16),
        ("udp_cnt", ctypes.c_uint16),
        ("frame_cnt", ctypes.c_uint8),
        ("data_type", ctypes.c_uint8),
        ("time_type", ctypes.c_uint8),
        ("rsvd", ctypes.c_uint8 * 12),
        ("crc32", ctypes.c_uint32),
        ("timestamp", ctypes.c_uint8 * 8),
    ]


_LIVOX_CB_TYPE = ctypes.CFUNCTYPE(
    None, ctypes.c_uint32, ctypes.c_uint8, ctypes.POINTER(_LivoxEthPacket), ctypes.c_void_p
)


def _detect_iface_ip(interface: str = "eth0", fallback: str = "192.168.123.164") -> str:
    try:
        out = subprocess.check_output(
            ["ip", "-4", "-o", "addr", "show", "dev", interface],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=2.0,
        )
        m = re.search(r"inet\s+(\d+\.\d+\.\d+\.\d+)/", out)
        if m:
            return m.group(1)
    except Exception:
        pass
    return fallback


def _gravity_level_rotation(acc_xyz: np.ndarray) -> np.ndarray:
    """
    Build a 3x3 right-handed rotation matrix R_level that aligns the measured
    gravity/up vector `acc_xyz` (in sensor frame) to world +Z [0, 0, 1],
    preserving the robot's forward +X heading (and flipping inverted mounts cleanly).
    """
    g = np.asarray(acc_xyz, dtype=np.float64)
    norm = float(np.linalg.norm(g))
    if norm < 0.2:
        return np.eye(3, dtype=np.float32)

    # Livox MID-360 accelerometer reads +1g along sensor +Z when upright, -1g when upside-down
    z_up = g / norm
    # Keep sensor +X as robot forward direction projected onto horizontal plane
    fwd_hint = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    x_fwd = fwd_hint - np.dot(fwd_hint, z_up) * z_up
    if np.linalg.norm(x_fwd) < 1e-3:
        fwd_hint = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        x_fwd = fwd_hint - np.dot(fwd_hint, z_up) * z_up
    x_fwd = x_fwd / np.linalg.norm(x_fwd)
    y_left = np.cross(z_up, x_fwd)
    y_left = y_left / np.linalg.norm(y_left)
    # Rows of R map sensor -> upright body frame
    return np.vstack([x_fwd, y_left, z_up]).astype(np.float32)


class LidarBridge:
    """Thread-safe rolling 3D LiDAR scan buffer in upright gravity-leveled body frame."""

    def __init__(
        self,
        interface: str = "eth0",
        lidar_ip: str = LIVOX_DEFAULT_LIDAR_IP,
        sensor_height_m: float = 1.20,
        udp_port: int = LIVOX_POINT_DATA_PORT,
        window_sec: float = 0.25,
        min_range_m: float = 0.28,
        max_range_m: float = 14.0,
    ):
        self.interface = interface
        self.lidar_ip = lidar_ip
        self.sensor_height_m = float(sensor_height_m)
        self.udp_port = int(udp_port)
        self.window_sec = float(window_sec)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._chunks = collections.deque(maxlen=80)
        self._last_packet_ts = 0.0
        self._packets_received = 0
        self._points_received = 0
        self._source = "waiting"
        self._last_error: Optional[str] = None
        self._simulated_points: Optional[np.ndarray] = None
        self._simulated_ts = 0.0

        # Livox SDK2 handles (must keep callback references alive!)
        self._sdk_lib = None
        self._sdk_started = False
        self._sdk_cfg_path: Optional[str] = None
        self._pc_cb_ref = None
        self._imu_cb_ref = None

        # Smoothed IMU gravity vector for auto-leveling inverted/tilted mounts
        self._acc_smooth: Optional[np.ndarray] = None
        self._R_level = np.eye(3, dtype=np.float32)
        self._imu_packets = 0

    def start(self):
        if self._sdk_started or (self._thread is not None and self._thread.is_alive()):
            return
        self._stop_event.clear()
        if self._try_start_livox_sdk2():
            return
        # Fallback to passive UDP listener if SDK2 library is not present
        self._thread = threading.Thread(target=self._udp_loop, name="lidar-udp", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._sdk_started and self._sdk_lib is not None:
            try:
                self._sdk_lib.LivoxLidarSdkUninit()
            except Exception:
                pass
            self._sdk_started = False
        if self._sdk_cfg_path and os.path.exists(self._sdk_cfg_path):
            try:
                os.unlink(self._sdk_cfg_path)
            except Exception:
                pass
            self._sdk_cfg_path = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _try_start_livox_sdk2(self) -> bool:
        if not LIVOX_SDK_SO.exists():
            return False
        try:
            host_ip = _detect_iface_ip(self.interface)
            cfg = {
                "lidar_summary_info": {"lidar_type": 8},
                "MID360": {
                    "lidar_net_info": {
                        "cmd_data_port": 56100,
                        "push_msg_port": 56200,
                        "point_data_port": 56300,
                        "imu_data_port": 56400,
                        "log_data_port": 56500,
                    },
                    "host_net_info": {
                        "cmd_data_ip": host_ip,
                        "cmd_data_port": 56101,
                        "push_msg_ip": host_ip,
                        "push_msg_port": 56201,
                        "point_data_ip": host_ip,
                        "point_data_port": 56301,
                        "imu_data_ip": host_ip,
                        "imu_data_port": 56401,
                        "log_data_ip": "",
                        "log_data_port": 56501,
                    },
                },
                "lidar_configs": [
                    {
                        "ip": self.lidar_ip,
                        "pcl_data_type": 1,
                        "pattern_mode": 0,
                        "extrinsic_parameter": {
                            "roll": 0.0,
                            "pitch": 0.0,
                            "yaw": 0.0,
                            "x": 0,
                            "y": 0,
                            "z": 0,
                        },
                    }
                ],
            }
            fd, cfg_path = tempfile.mkstemp(prefix="livox_mid360_", suffix=".json")
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                json.dump(cfg, f)
            self._sdk_cfg_path = cfg_path

            lib = ctypes.CDLL(str(LIVOX_SDK_SO))
            try:
                lib.DisableLivoxSdkConsoleLogger()
            except Exception:
                pass
            lib.LivoxLidarSdkInit.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_void_p]
            lib.LivoxLidarSdkInit.restype = ctypes.c_bool
            lib.LivoxLidarSdkStart.restype = ctypes.c_bool

            self._pc_cb_ref = _LIVOX_CB_TYPE(self._on_sdk_pointcloud)
            self._imu_cb_ref = _LIVOX_CB_TYPE(self._on_sdk_imu)

            if not lib.LivoxLidarSdkInit(cfg_path.encode("utf-8"), host_ip.encode("utf-8"), None):
                self._last_error = "LivoxLidarSdkInit returned False"
                return False
            lib.SetLivoxLidarPointCloudCallBack(self._pc_cb_ref, None)
            lib.SetLivoxLidarImuDataCallback(self._imu_cb_ref, None)
            if not lib.LivoxLidarSdkStart():
                lib.LivoxLidarSdkUninit()
                self._last_error = "LivoxLidarSdkStart returned False"
                return False

            self._sdk_lib = lib
            self._sdk_started = True
            self._source = f"livox_sdk2 ({self.lidar_ip})"
            self._last_error = None
            print(f"  [LidarBridge] Livox SDK2 active: {host_ip} <-> MID-360 {self.lidar_ip}")
            return True
        except Exception as exc:
            self._last_error = f"Livox SDK2 init failed: {exc}"
            print(f"  [LidarBridge] {self._last_error}")
            return False

    def _on_sdk_imu(self, handle, dev_type, pkt_ptr, client_data):
        try:
            pkt = pkt_ptr.contents
            if pkt.dot_num <= 0:
                return
            addr = ctypes.addressof(pkt) + ctypes.sizeof(_LivoxEthPacket)
            buf = (ctypes.c_ubyte * (pkt.dot_num * LIVOX_IMU_DTYPE.itemsize)).from_address(addr)
            arr = np.frombuffer(buf, dtype=LIVOX_IMU_DTYPE)
            acc = np.array([float(arr["ax"][0]), float(arr["ay"][0]), float(arr["az"][0])], dtype=np.float64)
            if not np.all(np.isfinite(acc)) or np.linalg.norm(acc) < 0.3:
                return
            with self._lock:
                self._imu_packets += 1
                if self._acc_smooth is None:
                    self._acc_smooth = acc
                else:
                    self._acc_smooth = 0.96 * self._acc_smooth + 0.04 * acc
                if self._imu_packets <= 5 or (self._imu_packets % 25) == 0:
                    self._R_level = _gravity_level_rotation(self._acc_smooth)
        except Exception:
            pass

    def _on_sdk_pointcloud(self, handle, dev_type, pkt_ptr, client_data):
        try:
            pkt = pkt_ptr.contents
            if pkt.data_type != 1 or pkt.dot_num <= 0:
                return
            addr = ctypes.addressof(pkt) + ctypes.sizeof(_LivoxEthPacket)
            buf = (ctypes.c_ubyte * (pkt.dot_num * LIVOX_TYPE1_POINT_DTYPE.itemsize)).from_address(addr)
            arr = np.frombuffer(buf, dtype=LIVOX_TYPE1_POINT_DTYPE)
            # Subsample 1/2 at ingest (~100k pts/s -> ~50k pts/s) to keep Python CPU very low
            arr = arr[::2]
            pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32) * 0.001
            nonzero = (pts[:, 0] != 0.0) | (pts[:, 1] != 0.0) | (pts[:, 2] != 0.0)
            pts = pts[nonzero]
            if len(pts) == 0:
                return
            now = time.time()
            with self._lock:
                # Transform sensor -> gravity-leveled upright robot frame (+Z up, floor at ~0.0 m)
                pts_leveled = pts @ self._R_level.T
                pts_leveled[:, 2] += self.sensor_height_m
                self._chunks.append((now, pts_leveled))
                self._last_packet_ts = now
                self._packets_received += 1
                self._points_received += len(pts_leveled)
        except Exception:
            pass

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
        """Return recent upright body-frame Nx3 float32 points within range & optional height band."""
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
            live = (age is not None and age < 1.5) or sim_live
            return {
                "udp_port": 56301 if self._sdk_started else self.udp_port,
                "lidar_ip": self.lidar_ip,
                "live": live,
                "source": "simulated" if sim_live else (self._source if live else f"waiting ({self._source})"),
                "packets_received": self._packets_received,
                "points_received": self._points_received,
                "imu_leveled": self._imu_packets > 0,
                "last_error": self._last_error,
            }

    def _udp_loop(self):
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", self.udp_port))
            sock.settimeout(0.5)
            self._source = "livox_udp"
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
                        self._points_received += len(pts)
        finally:
            sock.close()
