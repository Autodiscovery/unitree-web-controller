"""
On-robot microphone audio capture for Unitree G1, H2, H2-X, and R1.

Fixes & Features:
  1. Unitree G1 onboard 4-mic array UDP multicast stream:
     239.168.123.161:5555 (16 kHz, 16-bit signed mono PCM) — stays continuously
     joined on eth0 (never drops out for silent dummy ALSA fallback!).
  2. Auto-detects real USB ALSA capture devices (ignores silent Jetson Orin NX APE
     dummy XBAR channels unless explicitly selected) for H2, H2-X, R1, or USB mic on G1.
  3. Thread-safe live recording tap (`record_clip(duration_sec)`) for "Record your own"
     custom wake-word enrollment directly on the robot microphone.
  4. Optional DDS `rt/audio_msg` text subscriber.
"""

import collections
import re
import socket
import struct
import subprocess
import threading
import time
from typing import Callable, List, Optional

import numpy as np


G1_MIC_MULTICAST_GROUP = "239.168.123.161"
G1_MIC_MULTICAST_PORT = 5555
SAMPLE_RATE = 16000
CHUNK_SAMPLES = 512  # 32 ms @ 16 kHz


def _detect_robot_local_ip(interface: str = "eth0") -> str:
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
    return "0.0.0.0"


def detect_usb_alsa_capture_devices() -> List[dict]:
    """List real external/USB ALSA capture cards (filtering out Jetson APE dummy XBAR)."""
    devices = []
    try:
        out = subprocess.check_output(["arecord", "-l"], stderr=subprocess.DEVNULL, text=True, timeout=2.0)
        for line in out.splitlines():
            m = re.match(r"^card\s+(\d+):\s+([^\[]+)\[([^\]]+)\],\s+device\s+(\d+):\s+([^\[]+)", line)
            if not m:
                continue
            card_idx, short_name, long_name, dev_idx, dev_name = m.groups()
            # Skip NVIDIA Jetson internal APE XBAR unless USB/real codec
            if "tegra" in dev_name.lower() or "jetson" in long_name.lower() or short_name.strip().upper() == "APE":
                continue
            devices.append({
                "alsa_id": f"plughw:{card_idx},{dev_idx}",
                "name": f"{long_name.strip()} ({dev_name.strip()})",
            })
    except Exception:
        pass
    return devices


class OnboardAudioInput:
    """
    Streams 16 kHz mono float32 PCM frames from the robot's onboard microphone
    (G1 UDP multicast 239.168.123.161:5555 and/or USB ALSA mic) to a consumer callback.
    """

    def __init__(
        self,
        source: str = "auto",  # "auto" | "g1_multicast" | "alsa"
        interface: str = "eth0",
        alsa_device: str = "auto",
        prefer_g1_multicast: bool = True,
        on_audio_chunk: Optional[Callable[[np.ndarray], None]] = None,
        on_dds_transcript: Optional[Callable[[str], None]] = None,
    ):
        self.requested_source = source
        self.interface = interface
        self.alsa_device = alsa_device
        self.prefer_g1_multicast = prefer_g1_multicast
        self.on_audio_chunk = on_audio_chunk
        self.on_dds_transcript = on_dds_transcript

        self._stop_event = threading.Event()
        self._mcast_thread: Optional[threading.Thread] = None
        self._alsa_thread: Optional[threading.Thread] = None
        self._proc: Optional[subprocess.Popen] = None
        self._dds_sub = None

        self._lock = threading.Lock()
        self._active_source = "idle"
        self._rms_level = 0.0
        self._packets_received = 0
        self._mcast_packets = 0
        self._alsa_packets = 0
        self._dds_asr_messages = 0
        self._last_dds_asr_text = ""
        self._last_audio_ts = 0.0
        self._last_error: Optional[str] = None
        self._usb_devices: List[dict] = []

        # Live recording tap for "Record your own" wake word
        self._rec_lock = threading.Lock()
        self._rec_active = False
        self._rec_chunks: List[np.ndarray] = []
        # Small rolling ring buffer (2.5s) for recent speech context
        self._ring = collections.deque(maxlen=int(2.5 * SAMPLE_RATE / CHUNK_SAMPLES) + 10)

    def get_status(self) -> dict:
        now = time.time()
        with self._lock:
            age = (now - self._last_audio_ts) if self._last_audio_ts > 0 else None
            live = age is not None and age < 2.0
            return {
                "requested_source": self.requested_source,
                "active_source": self._active_source,
                "sample_rate": SAMPLE_RATE,
                "rms_level": round(self._rms_level, 4),
                "packets_received": self._packets_received,
                "mcast_packets": self._mcast_packets,
                "alsa_packets": self._alsa_packets,
                "dds_asr_messages": self._dds_asr_messages,
                "last_dds_asr_text": self._last_dds_asr_text,
                "audio_live": live,
                "usb_mics_detected": list(self._usb_devices),
                "last_error": self._last_error,
            }

    def start(self):
        self._stop_event.clear()
        self._usb_devices = detect_usb_alsa_capture_devices()
        self._init_dds_audio_msg()

        # On G1 ("auto" or "g1_multicast"), keep multicast continuously open!
        if self.requested_source in ("auto", "g1_multicast") and (
            self.prefer_g1_multicast or self.requested_source == "g1_multicast"
        ):
            if self._mcast_thread is None or not self._mcast_thread.is_alive():
                self._mcast_thread = threading.Thread(
                    target=self._multicast_loop, name="voice-g1-mcast", daemon=True
                )
                self._mcast_thread.start()

        # Also start ALSA monitor thread so hot-plugged USB mics work automatically
        # (never opens silent Jetson APE dummy XBAR when prefer_g1_multicast=True).
        if self.requested_source in ("alsa", "auto"):
            if self._alsa_thread is None or not self._alsa_thread.is_alive():
                self._alsa_thread = threading.Thread(
                    target=self._alsa_loop, name="voice-alsa", daemon=True
                )
                self._alsa_thread.start()

    def stop(self):
        self._stop_event.set()
        if self._proc is not None:
            try:
                self._proc.terminate()
            except Exception:
                pass
            self._proc = None
        for t in (self._mcast_thread, self._alsa_thread):
            if t is not None:
                t.join(timeout=2.0)
        self._mcast_thread = None
        self._alsa_thread = None
        with self._lock:
            self._active_source = "stopped"

    def record_clip(self, duration_sec: float = 3.0) -> np.ndarray:
        """Record `duration_sec` of live 16 kHz mono audio directly from the robot mic."""
        dur = max(0.8, min(6.0, float(duration_sec)))
        with self._rec_lock:
            self._rec_chunks = []
            self._rec_active = True
        try:
            time.sleep(dur)
        finally:
            with self._rec_lock:
                self._rec_active = False
                chunks = list(self._rec_chunks)
                self._rec_chunks = []
        if not chunks:
            return np.zeros(0, dtype=np.float32)
        return np.concatenate(chunks).astype(np.float32)

    def _init_dds_audio_msg(self):
        if self.on_dds_transcript is None:
            return
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

            sub = ChannelSubscriber("rt/audio_msg", String_)
            sub.Init(self._on_dds_msg, 5)
            self._dds_sub = sub
        except Exception:
            self._dds_sub = None

    def _on_dds_msg(self, msg):
        try:
            raw = getattr(msg, "data", "")
            if not raw:
                return
            text = str(raw).strip()
            if text.startswith("{"):
                import json
                parsed = json.loads(text)
                text = str(parsed.get("text") or parsed.get("asr") or "").strip()
            if text:
                with self._lock:
                    self._dds_asr_messages += 1
                    self._last_dds_asr_text = text
                if self.on_dds_transcript is not None:
                    self.on_dds_transcript(text)
        except Exception:
            pass

    def _emit_pcm_bytes(self, pcm_bytes: bytes, source_label: str, is_mcast: bool = False):
        if not pcm_bytes:
            return
        n = len(pcm_bytes) - (len(pcm_bytes) % 2)
        if n <= 0:
            return
        samples = np.frombuffer(pcm_bytes[:n], dtype=np.int16).astype(np.float32) / 32768.0
        rms = float(np.sqrt(np.mean(samples * samples))) if len(samples) > 0 else 0.0

        with self._lock:
            # Smooth slight decay so UI audio meter stays responsive across G1 noise-gate frames
            self._rms_level = rms if rms >= self._rms_level else (self._rms_level * 0.65 + rms * 0.35)
            self._packets_received += 1
            if is_mcast:
                self._mcast_packets += 1
            else:
                self._alsa_packets += 1
            self._active_source = source_label
            self._last_audio_ts = time.time()
            self._last_error = None

        self._ring.append(samples)
        with self._rec_lock:
            if self._rec_active:
                self._rec_chunks.append(samples.copy())
                return  # Pause normal ASR feed while recording custom wake word

        if self.on_audio_chunk is not None:
            self.on_audio_chunk(samples)

    def _multicast_loop(self):
        label = f"g1_multicast ({G1_MIC_MULTICAST_GROUP}:{G1_MIC_MULTICAST_PORT})"
        while not self._stop_event.is_set():
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                if hasattr(socket, "SO_REUSEPORT"):
                    try:
                        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                    except Exception:
                        pass
                sock.bind(("", G1_MIC_MULTICAST_PORT))
                local_ip = _detect_robot_local_ip(self.interface)
                mreq = struct.pack(
                    "4s4s",
                    socket.inet_aton(G1_MIC_MULTICAST_GROUP),
                    socket.inet_aton(local_ip),
                )
                sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
                sock.settimeout(0.5)
                with self._lock:
                    if self._packets_received == 0:
                        self._active_source = f"waiting: {label}"
                while not self._stop_event.is_set():
                    try:
                        data, _ = sock.recvfrom(16384)
                        if data:
                            self._emit_pcm_bytes(data, label, is_mcast=True)
                    except socket.timeout:
                        continue
            except Exception as exc:
                with self._lock:
                    self._last_error = f"G1 multicast error: {exc}"
                time.sleep(2.0)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass

    def _alsa_loop(self):
        while not self._stop_event.is_set():
            dev = self.alsa_device
            if dev == "auto":
                usb = detect_usb_alsa_capture_devices()
                with self._lock:
                    self._usb_devices = usb
                if not usb:
                    if self.prefer_g1_multicast:
                        # No real USB mic attached; don't open dummy silent Jetson APE!
                        time.sleep(5.0)
                        continue
                    dev = "default"
                else:
                    dev = usb[0]["alsa_id"]

            cmd = [
                "arecord", "-q", "-D", dev,
                "-f", "S16_LE", "-r", str(SAMPLE_RATE), "-c", "1", "-t", "raw",
            ]
            try:
                self._proc = subprocess.Popen(
                    cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=CHUNK_SAMPLES * 2
                )
                bytes_per_chunk = CHUNK_SAMPLES * 2
                while not self._stop_event.is_set() and self._proc.poll() is None:
                    chunk = self._proc.stdout.read(bytes_per_chunk)
                    if not chunk:
                        break
                    # Skip feeding ALSA if G1 multicast is actively streaming
                    with self._lock:
                        mcast_active = self._mcast_packets > 0 and (time.time() - self._last_audio_ts) < 1.5
                    if not mcast_active:
                        self._emit_pcm_bytes(chunk, f"usb_alsa ({dev})", is_mcast=False)
            except FileNotFoundError:
                with self._lock:
                    self._last_error = "arecord not installed"
                time.sleep(10.0)
            except Exception as exc:
                with self._lock:
                    self._last_error = f"ALSA ({dev}) error: {exc}"
                time.sleep(3.0)
            finally:
                if self._proc is not None:
                    try:
                        self._proc.terminate()
                        self._proc.wait(timeout=1.0)
                    except Exception:
                        pass
                    self._proc = None
