"""
On-robot spoken (TTS) and visual (LED) feedback for voice commands.

Uses Unitree G1 AudioClient (TtsMaker + LedControl) on G1, with automatic
fallback to local offline TTS (`espeak-ng` / `espeak`) on H2, H2-X, and R1.
"""

import queue
import shutil
import subprocess
import threading
import time
from typing import Callable, Optional, Tuple


LED_IDLE = (0, 60, 120)       # Dim cyan-blue
LED_LISTENING = (0, 140, 255) # Bright blue
LED_EXECUTING = (0, 220, 80)  # Green
LED_FOLLOWING = (0, 220, 200) # Teal/cyan (Follow Me active)
LED_PAUSED = (255, 180, 0)    # Yellow/amber
LED_STOPPED = (255, 30, 30)   # Red


class OnboardVoiceFeedback:
    """Non-blocking TTS and LED controller running on robot PC2."""

    def __init__(
        self,
        use_g1_audio_client: bool = True,
        speaker_id: int = 1,  # 1 = English on G1 AudioClient
        on_tts_start: Optional[Callable[[float], None]] = None,
    ):
        self.use_g1_audio_client = use_g1_audio_client
        self.speaker_id = int(speaker_id)
        self.on_tts_start = on_tts_start

        self._audio_client = None
        self._tts_queue: "queue.Queue[str]" = queue.Queue(maxsize=8)
        self._stop = threading.Event()
        self._worker: Optional[threading.Thread] = None
        self._tts_backend = "none"

    def init(self):
        if self.use_g1_audio_client:
            try:
                from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

                ac = AudioClient()
                ac.SetTimeout(3.0)
                ac.Init()
                self._audio_client = ac
                self._tts_backend = "unitree_g1_audio_client"
            except Exception as exc:
                print(f"  [VoiceFeedback] G1 AudioClient unavailable: {exc}")
                self._audio_client = None

        if self._audio_client is None:
            for bin_name in ("espeak-ng", "espeak"):
                if shutil.which(bin_name):
                    self._tts_backend = bin_name
                    break

        if self._worker is None or not self._worker.is_alive():
            self._stop.clear()
            self._worker = threading.Thread(target=self._tts_loop, name="voice-tts", daemon=True)
            self._worker.start()

    def stop(self):
        self._stop.set()

    def get_status(self) -> dict:
        return {
            "tts_backend": self._tts_backend,
            "speaker_id": self.speaker_id,
        }

    def set_led(self, rgb: Tuple[int, int, int]):
        if self._audio_client is None:
            return
        r, g, b = (max(0, min(255, int(c))) for c in rgb)

        def _send_led():
            try:
                self._audio_client.LedControl(r, g, b)
            except Exception:
                pass

        threading.Thread(target=_send_led, name="voice-led", daemon=True).start()

    def speak(self, text: str):
        if not text:
            return
        # Drop stale queued messages if full so latest feedback wins
        while self._tts_queue.full():
            try:
                self._tts_queue.get_nowait()
            except queue.Empty:
                break
        try:
            self._tts_queue.put_nowait(text)
        except queue.Full:
            pass

    def _tts_loop(self):
        while not self._stop.is_set():
            try:
                text = self._tts_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            est_dur = max(1.0, len(text.split()) * 0.42 + 0.5)
            if self.on_tts_start is not None:
                try:
                    self.on_tts_start(est_dur)
                except Exception:
                    pass
            try:
                if self._audio_client is not None:
                    self._audio_client.TtsMaker(text, self.speaker_id)
                elif self._tts_backend in ("espeak-ng", "espeak"):
                    subprocess.run(
                        [self._tts_backend, "-s", "160", text],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=8.0,
                        check=False,
                    )
            except Exception:
                pass
            time.sleep(0.15)
