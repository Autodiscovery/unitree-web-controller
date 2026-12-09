"""
100% Offline On-Robot Speech Recognition Engine using Silero VAD + sherpa-onnx
+ Customizable "Record Your Own" Wake Word (Default: "robot").

Features:
  - Streaming Zipformer English transducer (int8 ONNX, ~42 MB, <15% of 1 CPU core)
  - Dynamic BPE-encoded hotwords including user's custom wake word(s)
  - Instant partial-token detection for BOTH "stop" (<150 ms) AND wake word!
  - Acoustic MFCC + DTW matching on speech bursts against user-recorded wake-word samples
  - Half-duplex TTS echo suppression window
"""

import os
import tempfile
import threading
import time
from pathlib import Path
from typing import Callable, List, Optional

import numpy as np

from voice.command_parser import (
    VOICE_HOTWORDS,
    contains_stop_keyword,
    normalize_transcript,
)
from voice.wake_word import CustomWakeWordStore


DEFAULT_MODEL_ROOT = Path(__file__).resolve().parent.parent / "models" / "voice"
DEFAULT_ASR_DIR = DEFAULT_MODEL_ROOT / "sherpa-onnx-streaming-zipformer-en-20M-2023-02-17"
DEFAULT_VAD_PATH = DEFAULT_MODEL_ROOT / "silero_vad.onnx"


class OfflineASREngine:
    """Offline streaming ASR + custom wake-word engine running on robot PC2."""

    def __init__(
        self,
        asr_dir: Optional[Path] = None,
        vad_path: Optional[Path] = None,
        wake_word_enabled: bool = True,
        wake_store: Optional[CustomWakeWordStore] = None,
        wake_window_sec: float = 8.0,
        num_threads: int = 2,
        on_transcript: Optional[Callable[[str, bool], None]] = None,
        on_fast_stop: Optional[Callable[[str], None]] = None,
        on_wake: Optional[Callable[[str], None]] = None,
    ):
        self.asr_dir = Path(asr_dir or os.getenv("UNITREE_VOICE_ASR_DIR", str(DEFAULT_ASR_DIR)))
        self.vad_path = Path(vad_path or os.getenv("UNITREE_VOICE_VAD_PATH", str(DEFAULT_VAD_PATH)))
        self.wake_word_enabled = wake_word_enabled
        self.wake_store = wake_store or CustomWakeWordStore()
        self.wake_window_sec = float(wake_window_sec)
        self.num_threads = int(num_threads)

        self.on_transcript = on_transcript
        self.on_fast_stop = on_fast_stop
        self.on_wake = on_wake

        self._lock = threading.RLock()
        self._recognizer = None
        self._stream = None
        self._vad = None
        self._hotwords_file: Optional[str] = None
        self._ready = False
        self._init_error: Optional[str] = None

        self._awake_until = 0.0
        self._tts_mute_until = 0.0
        self._last_fast_stop_ts = 0.0
        self._last_partial_wake_ts = 0.0
        self._last_partial = ""
        self._utterance_audio: List[np.ndarray] = []
        self._utterance_samples = 0

    def init_models(self, force_reload: bool = False) -> bool:
        """Load sherpa-onnx streaming transducer & Silero VAD into memory."""
        with self._lock:
            if self._ready and not force_reload:
                return True
            try:
                import sherpa_onnx
            except ImportError as exc:
                self._init_error = f"sherpa-onnx not installed: {exc}"
                return False

            if not self.asr_dir.exists():
                self._init_error = f"ASR model directory not found: {self.asr_dir}"
                return False

            encoder = self._pick_file("encoder-*.int8.onnx", "encoder-*.onnx")
            decoder = self._pick_file("decoder-*.int8.onnx", "decoder-*.onnx")
            joiner = self._pick_file("joiner-*.int8.onnx", "joiner-*.onnx")
            tokens = self.asr_dir / "tokens.txt"
            if not all([encoder, decoder, joiner]) or not tokens.exists():
                self._init_error = f"Incomplete ASR model files in {self.asr_dir}"
                return False

            # Clean up old temp hotwords file if reloading
            if self._hotwords_file and os.path.exists(self._hotwords_file):
                try:
                    os.unlink(self._hotwords_file)
                except Exception:
                    pass
            self._hotwords_file = self._build_bpe_hotwords_file(tokens)

            try:
                kwargs = dict(
                    tokens=str(tokens),
                    encoder=str(encoder),
                    decoder=str(decoder),
                    joiner=str(joiner),
                    num_threads=self.num_threads,
                    sample_rate=16000,
                    feature_dim=80,
                    enable_endpoint_detection=True,
                    rule1_min_trailing_silence=1.4,
                    rule2_min_trailing_silence=0.65,
                    rule3_min_utterance_length=10.0,
                    decoding_method="modified_beam_search" if self._hotwords_file else "greedy_search",
                    provider="cpu",
                )
                if self._hotwords_file:
                    kwargs["hotwords_file"] = self._hotwords_file
                    kwargs["hotwords_score"] = 2.2
                self._recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(**kwargs)
                self._stream = self._recognizer.create_stream()
            except Exception as exc:
                try:
                    self._recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
                        tokens=str(tokens),
                        encoder=str(encoder),
                        decoder=str(decoder),
                        joiner=str(joiner),
                        num_threads=self.num_threads,
                        sample_rate=16000,
                        feature_dim=80,
                        enable_endpoint_detection=True,
                        rule1_min_trailing_silence=1.4,
                        rule2_min_trailing_silence=0.65,
                        rule3_min_utterance_length=10.0,
                        decoding_method="greedy_search",
                        provider="cpu",
                    )
                    self._stream = self._recognizer.create_stream()
                except Exception as exc2:
                    self._init_error = f"sherpa-onnx recognizer init failed: {exc} / {exc2}"
                    return False

            if self._vad is None and self.vad_path.exists():
                try:
                    vad_cfg = sherpa_onnx.VadModelConfig()
                    vad_cfg.silero_vad.model = str(self.vad_path)
                    vad_cfg.silero_vad.threshold = 0.45
                    vad_cfg.silero_vad.min_silence_duration = 0.4
                    vad_cfg.silero_vad.min_speech_duration = 0.15
                    vad_cfg.sample_rate = 16000
                    vad_cfg.num_threads = 1
                    self._vad = sherpa_onnx.VoiceActivityDetector(vad_cfg, buffer_size_in_seconds=10.0)
                except Exception:
                    self._vad = None

            self._ready = True
            self._init_error = None
            return True

    def reload_hotwords(self) -> bool:
        """Rebuild BPE hotwords after user customizes or records a wake word."""
        if not self._ready:
            return False
        return self.init_models(force_reload=True)

    def _build_bpe_hotwords_file(self, tokens_path: Path) -> Optional[str]:
        """Encode VOICE_HOTWORDS + custom wake words using greedy longest-match pieces from tokens.txt."""
        try:
            vocab = set()
            with open(tokens_path, "r", encoding="utf-8") as f:
                for line in f:
                    parts = line.strip().split()
                    if parts:
                        vocab.add(parts[0])

            combined = list(VOICE_HOTWORDS)
            for phrase in self.wake_store.get_all_text_phrases():
                combined.append(f"{phrase} :3.2")

            encoded_lines = []
            seen_phrases = set()
            for entry in combined:
                if ":" in entry:
                    phrase, score = entry.rsplit(":", 1)
                    score_str = f" :{score.strip()}"
                else:
                    phrase, score_str = entry, ""
                p_norm = phrase.strip().upper()
                if not p_norm or p_norm in seen_phrases:
                    continue
                seen_phrases.add(p_norm)
                pieces = []
                valid = True
                for word in p_norm.split():
                    w = "\u2581" + word
                    i = 0
                    while i < len(w):
                        matched = None
                        for j in range(len(w), i, -1):
                            sub = w[i:j]
                            if sub in vocab:
                                matched = sub
                                i = j
                                break
                        if matched is None:
                            if i == 0 and w[0] == "\u2581":
                                i = 1
                                continue
                            valid = False
                            break
                        pieces.append(matched)
                    if not valid:
                        break
                if valid and pieces:
                    encoded_lines.append(" ".join(pieces) + score_str)
            if not encoded_lines:
                return None
            fd, hw_path = tempfile.mkstemp(prefix="unitree_hotwords_", suffix=".txt")
            with os.fdopen(fd, "w", encoding="utf-8") as f:
                f.write("\n".join(encoded_lines) + "\n")
            return hw_path
        except Exception:
            return None

    def _pick_file(self, preferred_glob: str, fallback_glob: str) -> Optional[Path]:
        matches = sorted(self.asr_dir.glob(preferred_glob))
        if matches:
            return matches[0]
        matches = sorted(self.asr_dir.glob(fallback_glob))
        return matches[0] if matches else None

    def mute_for_tts(self, duration_sec: float):
        with self._lock:
            self._tts_mute_until = max(self._tts_mute_until, time.monotonic() + max(0.3, duration_sec))

    def is_awake(self) -> bool:
        if not self.wake_word_enabled:
            return True
        return time.monotonic() < self._awake_until

    def extend_wake_window(self):
        with self._lock:
            self._awake_until = time.monotonic() + self.wake_window_sec

    def get_status(self) -> dict:
        with self._lock:
            now = time.monotonic()
            ww_status = self.wake_store.get_status()
            return {
                "ready": self._ready,
                "error": self._init_error,
                "wake_word_enabled": self.wake_word_enabled,
                "primary_wake_word": ww_status["primary_wake_word"],
                "wake_words": ww_status["active_phrases"],
                "wake_word_store": ww_status,
                "awake": (not self.wake_word_enabled) or (now < self._awake_until),
                "awake_remaining_sec": round(max(0.0, self._awake_until - now), 1) if self.wake_word_enabled else None,
                "tts_muted": now < self._tts_mute_until,
                "last_partial": self._last_partial,
                "asr_model": self.asr_dir.name,
                "vad_loaded": self._vad is not None,
            }

    def feed_audio(self, samples: np.ndarray):
        """Feed 16 kHz mono float32 samples into streaming ASR + custom wake-word matcher."""
        if not self._ready or samples is None or len(samples) == 0:
            return

        now = time.monotonic()
        fast_stop_text: Optional[str] = None
        partial_wake_word: Optional[str] = None
        final_events: List[tuple] = []

        with self._lock:
            if now < self._tts_mute_until:
                return

            # Accumulate audio for current utterance (capped at 4s) for acoustic wake-word matching
            self._utterance_audio.append(samples.copy())
            self._utterance_samples += len(samples)
            while self._utterance_samples > 16000 * 4 and len(self._utterance_audio) > 1:
                dropped = self._utterance_audio.pop(0)
                self._utterance_samples -= len(dropped)

            self._stream.accept_waveform(16000, samples.tolist())
            while self._recognizer.is_ready(self._stream):
                self._recognizer.decode_stream(self._stream)

            text = self._recognizer.get_result(self._stream).strip()
            if text and text != self._last_partial:
                self._last_partial = text
                # Fast-path emergency "stop" BEFORE endpointing (<150 ms)
                if contains_stop_keyword(text) and (now - self._last_fast_stop_ts) > 1.2:
                    self._last_fast_stop_ts = now
                    self._reset_utterance()
                    fast_stop_text = text

                # Fast-path partial wake word detection (instant LED feedback!)
                elif self.wake_word_enabled and now >= self._awake_until:
                    matched_ww = self.wake_store.match_text(text)
                    if matched_ww and (now - self._last_partial_wake_ts) > 1.5:
                        self._last_partial_wake_ts = now
                        self._awake_until = now + self.wake_window_sec
                        partial_wake_word = matched_ww

            if fast_stop_text is None and self._recognizer.is_endpoint(self._stream):
                final_text = text
                utt_audio = np.concatenate(self._utterance_audio) if self._utterance_audio else np.zeros(0, dtype=np.float32)
                self._reset_utterance()
                endpoint_pending = (final_text, utt_audio)
            else:
                endpoint_pending = None

        # Run acoustic MFCC/DTW matching outside self._lock so status polls never wait on audio math
        if endpoint_pending is not None:
            ep_text, ep_audio = endpoint_pending
            ac_match = None
            if self.wake_word_enabled and ep_audio is not None and len(ep_audio) > 0:
                ac_hit, ac_score, ac_label = self.wake_store.match_audio(ep_audio)
                if ac_hit:
                    ac_match = f"{ac_label} (voice match {int(ac_score * 100)}%)"
            with self._lock:
                final_events = self._plan_final_utterance(ep_text, utt_audio=None, precomputed_acoustic_match=ac_match)

        # IMPORTANT: Always invoke callbacks OUTSIDE self._lock to prevent AB-BA deadlocks
        # with VoiceManager._lock (e.g. when /api/voice/status polls get_status() concurrently).
        if fast_stop_text is not None:
            if self.on_fast_stop is not None:
                self.on_fast_stop(fast_stop_text)
            return

        if partial_wake_word is not None and self.on_wake is not None:
            self.on_wake(partial_wake_word)

        for kind, payload in final_events:
            if kind == "wake" and self.on_wake is not None:
                self.on_wake(payload)
            elif kind == "transcript" and self.on_transcript is not None:
                raw_text, active = payload
                self.on_transcript(raw_text, active)

    def _reset_utterance(self):
        self._recognizer.reset(self._stream)
        self._last_partial = ""
        self._utterance_audio = []
        self._utterance_samples = 0

    def _plan_final_utterance(
        self,
        raw_text: str,
        utt_audio: Optional[np.ndarray] = None,
        precomputed_acoustic_match: Optional[str] = None,
    ) -> List[tuple]:
        """Compute final utterance state transitions while holding self._lock; returns callbacks to fire after unlock."""
        norm = normalize_transcript(raw_text)
        now = time.monotonic()
        events: List[tuple] = []

        # Always let "stop" through even if asleep
        if norm and contains_stop_keyword(norm):
            events.append(("transcript", (raw_text, True)))
            return events

        if not self.wake_word_enabled:
            if norm:
                events.append(("transcript", (raw_text, True)))
            return events

        # 1. Text wake-word check
        matched_wake = self.wake_store.match_text(norm) if norm else None

        # 2. Acoustic template wake-word check (if user recorded custom wake word!)
        if matched_wake is None:
            if precomputed_acoustic_match is not None:
                matched_wake = precomputed_acoustic_match
            elif utt_audio is not None and len(utt_audio) > 0:
                ac_hit, ac_score, ac_label = self.wake_store.match_audio(utt_audio)
                if ac_hit:
                    matched_wake = f"{ac_label} (voice match {int(ac_score * 100)}%)"

        if matched_wake is not None:
            already_woke_recently = (now - self._last_partial_wake_ts) < 1.5
            self._awake_until = now + self.wake_window_sec
            if not already_woke_recently:
                events.append(("wake", matched_wake))
            # If user spoke wake word + command in one breath ("robot move forward 2 steps"), dispatch!
            if norm:
                base_phrase = self.wake_store.match_text(norm) or ""
                remainder = norm.replace(base_phrase, "", 1).strip() if base_phrase else ""
                if remainder:
                    events.append(("transcript", (raw_text, True)))
            return events

        if now < self._awake_until:
            self._awake_until = now + self.wake_window_sec
            if norm:
                events.append(("transcript", (raw_text, True)))
        elif norm:
            events.append(("transcript", (raw_text, False)))
        return events

    def _handle_final_utterance(self, raw_text: str, utt_audio: Optional[np.ndarray] = None):
        """Compatibility wrapper used by unit tests; fires callbacks outside lock."""
        with self._lock:
            events = self._plan_final_utterance(raw_text, utt_audio)
        for kind, payload in events:
            if kind == "wake" and self.on_wake is not None:
                self.on_wake(payload)
            elif kind == "transcript" and self.on_transcript is not None:
                text, active = payload
                self.on_transcript(text, active)

    def transcribe_buffer(self, samples: np.ndarray) -> str:
        """Transcribe a finite 16 kHz float32 waveform (used for wake-word enrollment & tests)."""
        if not self._ready:
            if not self.init_models():
                raise RuntimeError(self._init_error or "ASR model unavailable")
        with self._lock:
            stream = self._recognizer.create_stream()
            stream.accept_waveform(16000, np.asarray(samples, dtype=np.float32).tolist())
            tail = np.zeros(int(16000 * 0.6), dtype=np.float32)
            stream.accept_waveform(16000, tail.tolist())
            stream.input_finished()
            while self._recognizer.is_ready(stream):
                self._recognizer.decode_stream(stream)
            return self._recognizer.get_result(stream).strip()
