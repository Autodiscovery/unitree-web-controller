"""
On-robot microphone audio capture for Unitree G1, H2, H2-X, and R1.

Supports:
  1. Unitree G1 onboard 4-mic array UDP multicast stream:
     239.168.123.161:5555 (16 kHz, 16-bit signed mono PCM)
  2. ALSA / USB microphone capture via `arecord` (H2, H2-X, R1, or USB mic on G1)
  3. Optional DDS `rt/audio_msg` text subscriber (if built-in Unitree ASR emits strings)
"""

import re
import socket
import struct
import subprocess
import threading
import time
from typing import Callable, Optional

import numpy as np


G1_MIC_MULTICAST_GROUP = "239.168.123.161"
G1_MIC_MULTICAST_PORT = 5555
SAMPLE_RATE = 16000
CHUNK_SAMPLES = 512  # 32 ms @ 16 kHz (matches Silero VAD optimal frame)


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


class OnboardAudioInput:
    """
    Streams 16 kHz mono float32 PCM frames from the robot's onboard microphone
    (never from the browser) to a consumer callback.
    """

    def __init__(
        self,
        source: str = "auto",  # "auto" | "g1_multicast" | "alsa"
        interface: str = "eth0",
        alsa_device: str = "default",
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
        self._thread: Optional[threading.Thread] = None
        self._proc: Optional[subprocess.Popen] = None
        self._dds_sub = None

        self._active_source = "idle"
        self._rms_level = 0.0
        self._packets_received = 0
        self._last_audio_ts = 0.0
        self._last_error: Optional[str] = None

    def get_status(self) -> dict:
        age = (time.time() - self._last_audio_ts) if self._last_audio_ts > 0 else None
        return {
            "requested_source": self.requested_source,
            "active_source": self._active_source,
            "sample_rate": SAMPLE_RATE,
            "rms_level": round(self._rms_level, 4),
            "packets_received": self._packets_received,
            "audio_live": age is not None and age < 2.0,
            "last_error": self._last_error,
        }

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._init_dds_audio_msg()
        self._thread = threading.Thread(target=self._run_loop, name="voice-audio-in", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop_event.set()
        if self._proc is not None:
            try:
                self._proc.terminate()
            except Exception:
                pass
            self._proc = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._active_source = "stopped"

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
            # Unitree rt/audio_msg can be JSON {"text": "..."} or plain string
            if text.startswith("{"):
                import json
                parsed = json.loads(text)
                text = str(parsed.get("text") or parsed.get("asr") or "").strip()
            if text and self.on_dds_transcript is not None:
                self.on_dds_transcript(text)
        except Exception:
            pass

    def _emit_pcm_bytes(self, pcm_bytes: bytes):
        if not pcm_bytes:
            return
        n = len(pcm_bytes) - (len(pcm_bytes) % 2)
        if n <= 0:
            return
        samples = np.frombuffer(pcm_bytes[:n], dtype=np.int16).astype(np.float32) / 32768.0
        self._rms_level = float(np.sqrt(np.mean(samples * samples))) if len(samples) > 0 else 0.0
        self._packets_received += 1
        self._last_audio_ts = time.time()
        if self.on_audio_chunk is not None:
            self.on_audio_chunk(samples)

    def _run_loop(self):
        while not self._stop_event.is_set():
            src = self.requested_source
            if src == "g1_multicast" or (src == "auto" and self.prefer_g1_multicast):
                got_data = self._capture_g1_multicast(probe_timeout=5.0 if src == "auto" else 0.0)
                if self._stop_event.is_set():
                    break
                if not got_data and src == "auto":
                    # Fall back to ALSA if multicast is quiet, then retry multicast periodically
                    self._capture_alsa(max_idle_sec=10.0)
                    continue
            else:
                self._capture_alsa(max_idle_sec=0.0)
            time.sleep(1.0)

    def _capture_g1_multicast(self, probe_timeout: float = 0.0) -> bool:
        sock = None
        got_any = False
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("", G1_MIC_MULTICAST_PORT))
            local_ip = _detect_robot_local_ip(self.interface)
            mreq = struct.pack(
                "4s4s",
                socket.inet_aton(G1_MIC_MULTICAST_GROUP),
                socket.inet_aton(local_ip),
            )
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(0.5)
            self._active_source = f"g1_multicast ({G1_MIC_MULTICAST_GROUP}:{G1_MIC_MULTICAST_PORT})"
            self._last_error = None
            t_start = time.monotonic()

            while not self._stop_event.is_set():
                try:
                    data, _ = sock.recvfrom(16384)
                    if data:
                        got_any = True
                        self._emit_pcm_bytes(data)
                except socket.timeout:
                    if probe_timeout > 0 and not got_any and (time.monotonic() - t_start) >= probe_timeout:
                        return False
                except Exception as exc:
                    self._last_error = f"Multicast recv error: {exc}"
                    break
        except Exception as exc:
            self._last_error = f"G1 multicast init failed: {exc}"
        finally:
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass
        return got_any

    def _capture_alsa(self, max_idle_sec: float = 0.0):
        cmd = [
            "arecord",
            "-q",
            "-D",
            self.alsa_device,
            "-f",
            "S16_LE",
            "-r",
            str(SAMPLE_RATE),
            "-c",
            "1",
            "-t",
            "raw",
        ]
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=CHUNK_SAMPLES * 2,
            )
            self._active_source = f"alsa ({self.alsa_device})"
            self._last_error = None
            t_start = time.monotonic()
            bytes_per_chunk = CHUNK_SAMPLES * 2
            while not self._stop_event.is_set() and self._proc.poll() is None:
                chunk = self._proc.stdout.read(bytes_per_chunk)
                if not chunk:
                    break
                self._emit_pcm_bytes(chunk)
                if max_idle_sec > 0 and (time.monotonic() - t_start) > max_idle_sec and self._rms_level < 1e-4:
                    break
        except FileNotFoundError:
            self._last_error = "arecord not installed"
            self._active_source = "unavailable"
            time.sleep(5.0)
        except Exception as exc:
            self._last_error = f"ALSA capture failed: {exc}"
            self._active_source = "unavailable"
            time.sleep(3.0)
        finally:
            if self._proc is not None:
                try:
                    self._proc.terminate()
                    self._proc.wait(timeout=1.0)
                except Exception:
                    pass
                self._proc = None
