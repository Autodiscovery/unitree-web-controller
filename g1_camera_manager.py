"""
On-demand MJPEG & JPEG snapshot camera manager for Unitree G1.

Supports two backends transparently with zero idle CPU/network overhead:
  1. Local g1-platform RealSense D435i HTTP service (https://127.0.0.1:8080/api/camera/snapshot
     and /api/camera/depth/stream), which holds the onboard D435i when running.
  2. Unitree SDK2 VideoClient (videohub) fallback when g1-platform is not active.
"""

import os
import ssl
import struct
import time
import urllib.request
from threading import Lock
from typing import Optional, Tuple


def _parse_jpeg_dims(data: bytes) -> Tuple[Optional[int], Optional[int]]:
    """Extract (width, height) from JPEG SOF0/SOF2 marker without external deps."""
    for marker in (b"\xff\xc0", b"\xff\xc2"):
        pos = data.find(marker)
        if pos != -1 and pos + 9 <= len(data):
            try:
                h, w = struct.unpack(">HH", data[pos + 5 : pos + 9])
                if 0 < w < 10000 and 0 < h < 10000:
                    return w, h
            except struct.error:
                pass
    return None, None


def _clean_jpeg(raw: bytes) -> Optional[bytes]:
    if not raw or not raw.startswith(b"\xff\xd8"):
        return None
    eoi = raw.rfind(b"\xff\xd9")
    if eoi != -1:
        return raw[: eoi + 2]
    return raw


class G1CameraManager:
    """On-demand G1 head camera streamer (RealSense D435i via g1-platform or Unitree VideoClient)."""

    def __init__(self, g1_platform_base: Optional[str] = None):
        self.g1_platform_base = (
            g1_platform_base
            or os.getenv("G1_CAMERA_URL", "https://127.0.0.1:8080")
        ).rstrip("/")
        self._ssl_ctx = ssl._create_unverified_context()

        self._rpc_lock = Lock()
        self._state_lock = Lock()

        self._vc_client = None
        self._vc_failed_at = 0.0
        self._http_failed_at = 0.0

        self._latest_jpeg: Optional[bytes] = None
        self._latest_ts = 0.0
        self._width: Optional[int] = None
        self._height: Optional[int] = None
        self._size_kb = 0.0
        self._fps = 0.0
        self._source: Optional[str] = None
        self._depth_supported = False
        self._last_error: Optional[str] = None
        self._active_viewers = 0

    def _fetch_from_g1_platform(self) -> Optional[bytes]:
        now = time.monotonic()
        if now - self._http_failed_at < 3.0:
            return None
        url = f"{self.g1_platform_base}/api/camera/snapshot"
        try:
            req = urllib.request.Request(url, headers={"Accept": "image/jpeg"})
            with urllib.request.urlopen(req, context=self._ssl_ctx, timeout=1.5) as resp:
                if resp.status != 200:
                    self._http_failed_at = now
                    return None
                raw = resp.read()
            cleaned = _clean_jpeg(raw)
            if cleaned is None:
                self._http_failed_at = now
                return None
            return cleaned
        except Exception:
            self._http_failed_at = now
            return None

    def _ensure_video_client(self):
        if self._vc_client is not None:
            return self._vc_client
        if time.monotonic() - self._vc_failed_at < 5.0:
            return None
        try:
            from unitree_sdk2py.go2.video.video_client import VideoClient

            vc = VideoClient()
            vc.SetTimeout(1.5)
            vc.Init()
            self._vc_client = vc
            return vc
        except Exception:
            self._vc_failed_at = time.monotonic()
            return None

    def _fetch_from_video_client(self) -> Tuple[Optional[bytes], Optional[str]]:
        vc = self._ensure_video_client()
        if vc is None:
            return None, "VideoClient unavailable"
        try:
            code, raw = vc.GetImageSample()
        except Exception as exc:
            return None, f"VideoClient error: {exc}"
        if code != 0 or not raw:
            return None, f"VideoClient returned code {code}"
        cleaned = _clean_jpeg(bytes(raw))
        if cleaned is None:
            return None, "Invalid JPEG header from videohub"
        return cleaned, None

    def fetch_frame(self, max_age: float = 0.04) -> Optional[bytes]:
        """Fetch a fresh color JPEG frame (or recent cached frame if within max_age)."""
        now = time.monotonic()
        with self._state_lock:
            if self._latest_jpeg is not None and (now - self._latest_ts) < max_age:
                return self._latest_jpeg

        with self._rpc_lock:
            now = time.monotonic()
            with self._state_lock:
                if self._latest_jpeg is not None and (now - self._latest_ts) < max_age:
                    return self._latest_jpeg

            buf = self._fetch_from_g1_platform()
            source = "RealSense D435i (g1-platform)" if buf is not None else None
            depth_ok = buf is not None
            err = None

            if buf is None:
                buf, err = self._fetch_from_video_client()
                if buf is not None:
                    source = "Unitree VideoClient (videohub)"
                    depth_ok = False

            if buf is None:
                with self._state_lock:
                    self._last_error = err or "No G1 camera source available (checked g1-platform & videohub)"
                return None

            t_done = time.monotonic()
            with self._state_lock:
                if self._latest_ts > 0:
                    dt = t_done - self._latest_ts
                    if dt > 0:
                        inst_fps = 1.0 / dt
                        self._fps = (
                            round(0.7 * self._fps + 0.3 * inst_fps, 1)
                            if self._fps
                            else round(inst_fps, 1)
                        )
                w, h = _parse_jpeg_dims(buf)
                if w and h:
                    self._width, self._height = w, h
                self._latest_jpeg = buf
                self._latest_ts = t_done
                self._size_kb = round(len(buf) / 1024.0, 1)
                self._source = source
                self._depth_supported = depth_ok
                self._last_error = None
            return buf

    def stream_generator(self, target_fps: float = 15.0, frame_processor=None):
        """Yield MJPEG multipart color frames while viewer stays connected."""
        target_fps = max(1.0, min(25.0, float(target_fps)))
        interval = 1.0 / target_fps

        with self._state_lock:
            self._active_viewers += 1

        try:
            while True:
                t0 = time.monotonic()
                frame = self.fetch_frame(max_age=interval * 0.75)
                if frame is not None:
                    if frame_processor is not None:
                        try:
                            frame = frame_processor(frame)
                        except Exception:
                            pass
                    yield (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        b"Content-Length: " + str(len(frame)).encode("ascii") + b"\r\n\r\n"
                        + frame
                        + b"\r\n"
                    )
                else:
                    time.sleep(0.35)
                    continue

                elapsed = time.monotonic() - t0
                sleep_for = interval - elapsed
                if sleep_for > 0:
                    time.sleep(sleep_for)
        finally:
            with self._state_lock:
                self._active_viewers = max(0, self._active_viewers - 1)
                if self._active_viewers == 0:
                    self._fps = 0.0

    def depth_stream_generator(self):
        """Proxy colorized RealSense D435i depth MJPEG stream from g1-platform."""
        url = f"{self.g1_platform_base}/api/camera/depth/stream"
        with self._state_lock:
            self._active_viewers += 1
        try:
            req = urllib.request.Request(url)
            with urllib.request.urlopen(req, context=self._ssl_ctx, timeout=5.0) as resp:
                while True:
                    chunk = resp.read(16384)
                    if not chunk:
                        break
                    yield chunk
        except Exception as exc:
            with self._state_lock:
                self._last_error = f"Depth stream unavailable: {exc}"
        finally:
            with self._state_lock:
                self._active_viewers = max(0, self._active_viewers - 1)

    def get_info(self):
        with self._state_lock:
            return {
                "available": self._latest_jpeg is not None or self._last_error is None,
                "source": self._source or "Auto (RealSense D435i / VideoClient)",
                "depth_supported": self._depth_supported,
                "width": self._width,
                "height": self._height,
                "fps": self._fps,
                "size_kb": self._size_kb,
                "active_viewers": self._active_viewers,
                "error": self._last_error,
            }
