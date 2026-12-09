"""
Customizable "Record Your Own" On-Robot Wake Word Engine (Default: "robot").

Combines two complementary 100% offline matchers on PC2:
  1. Text / ASR matching (partial & final transcripts + dynamic BPE hotwords)
     matching the primary wake word (default "robot") and any ASR transcripts
     learned from the user's own recordings.
  2. Pure-NumPy MFCC + Dynamic Time Warping (DTW) acoustic template matching
     against the user's recorded wake-word audio samples — so custom names,
     accents, or non-English wake words trigger reliably even if ASR misspells them.

All settings and recorded templates persist in /home/unitree/unitree_voice_wake/.
"""

import io
import json
import math
import os
import re
import secrets
import time
import wave
from pathlib import Path
from threading import RLock
from typing import Dict, List, Optional, Tuple

import numpy as np


DEFAULT_WAKE_DIR = Path(os.getenv("UNITREE_WAKE_DIR", str(Path.home() / "unitree_voice_wake")))
DEFAULT_WAKE_WORD = "robot"
SAMPLE_RATE = 16000


def _hz_to_mel(hz: float) -> float:
    return 2595.0 * math.log10(1.0 + hz / 700.0)


def _mel_to_hz(mel: float) -> float:
    return 700.0 * (10.0 ** (mel / 2595.0) - 1.0)


def _build_mel_filterbank(n_fft: int = 512, sr: int = SAMPLE_RATE, n_mels: int = 24) -> np.ndarray:
    low_mel = _hz_to_mel(80.0)
    high_mel = _hz_to_mel(sr / 2.0)
    mel_pts = np.linspace(low_mel, high_mel, n_mels + 2)
    hz_pts = np.array([_mel_to_hz(m) for m in mel_pts])
    bins = np.floor((n_fft + 1) * hz_pts / sr).astype(np.int32)

    fb = np.zeros((n_mels, n_fft // 2 + 1), dtype=np.float32)
    for m in range(1, n_mels + 1):
        left, center, right = bins[m - 1], bins[m], bins[m + 1]
        if center > left:
            for k in range(left, center):
                fb[m - 1, k] = (k - left) / float(center - left)
        if right > center:
            for k in range(center, right):
                fb[m - 1, k] = (right - k) / float(right - center)
    return fb


_MEL_FB = _build_mel_filterbank(512, SAMPLE_RATE, 24)
# Precompute 13-coeff DCT-II matrix (24 -> 13)
_DCT_N = 24
_DCT_K = 13
_DCT_MAT = np.cos(
    math.pi / _DCT_N * (np.arange(_DCT_N)[None, :] + 0.5) * np.arange(_DCT_K)[:, None]
).astype(np.float32)


def trim_silence(samples: np.ndarray, sr: int = SAMPLE_RATE, margin_sec: float = 0.08) -> np.ndarray:
    """Trim leading and trailing silence around the loudest spoken word."""
    x = np.asarray(samples, dtype=np.float32).reshape(-1)
    if len(x) == 0:
        return x
    peak = float(np.max(np.abs(x)))
    if peak < 1e-4:
        return np.zeros(0, dtype=np.float32)

    frame = 320  # 20 ms
    hop = 160    # 10 ms
    if len(x) < frame:
        return x
    n_frames = 1 + (len(x) - frame) // hop
    energies = np.array(
        [float(np.sqrt(np.mean(x[i * hop : i * hop + frame] ** 2))) for i in range(n_frames)],
        dtype=np.float32,
    )
    max_e = float(np.max(energies))
    thresh = max(0.004, max_e * 0.14)
    active = np.where(energies >= thresh)[0]
    if len(active) == 0:
        return np.zeros(0, dtype=np.float32)

    margin = int(margin_sec * sr)
    start = max(0, int(active[0] * hop) - margin)
    end = min(len(x), int(active[-1] * hop + frame) + margin)
    return x[start:end]


def extract_mfcc(samples: np.ndarray, sr: int = SAMPLE_RATE) -> np.ndarray:
    """
    Extract normalized 13-dim MFCC frames (T x 13) from 16 kHz mono float32 audio.
    """
    x = np.asarray(samples, dtype=np.float32).reshape(-1)
    if len(x) < 400:
        return np.zeros((0, _DCT_K), dtype=np.float32)

    # Pre-emphasis filter
    x = np.append(x[0], x[1:] - 0.97 * x[:-1])

    frame_len = 400  # 25 ms
    hop = 160        # 10 ms
    n_fft = 512
    n_frames = 1 + (len(x) - frame_len) // hop
    if n_frames <= 0:
        return np.zeros((0, _DCT_K), dtype=np.float32)

    win = np.hamming(frame_len).astype(np.float32)
    idx = np.arange(frame_len)[None, :] + (np.arange(n_frames) * hop)[:, None]
    frames = x[idx] * win
    mag = np.abs(np.fft.rfft(frames, n=n_fft)) ** 2
    mel_e = np.maximum(1e-10, mag @ _MEL_FB.T)
    log_mel = np.log(mel_e)
    mfcc = (log_mel @ _DCT_MAT.T)[:, 1:]  # Drop c0 energy coeff -> 12 cepstral dims

    # Per-utterance mean & variance normalization (robust to mic gain & room volume)
    mean = np.mean(mfcc, axis=0, keepdims=True)
    std = np.std(mfcc, axis=0, keepdims=True) + 1e-6
    mfcc = (mfcc - mean) / std
    # Unit-normalize each frame vector for cosine distance
    norms = np.linalg.norm(mfcc, axis=1, keepdims=True) + 1e-6
    return (mfcc / norms).astype(np.float32)


def dtw_cosine_similarity(seq_a: np.ndarray, seq_b: np.ndarray) -> float:
    """
    Compute length-normalized DTW cosine similarity in [0.0, 1.0] between two
    unit-normalized MFCC sequences (Ta x D) and (Tb x D).
    """
    ta, tb = len(seq_a), len(seq_b)
    if ta < 5 or tb < 5:
        return 0.0
    # Reject extreme duration mismatch (> 2.8x ratio)
    ratio = max(ta, tb) / float(min(ta, tb))
    if ratio > 2.8:
        return 0.0

    # Cosine cost matrix in [0, 2]
    cost = 1.0 - np.clip(seq_a @ seq_b.T, -1.0, 1.0)
    dp = np.full((ta + 1, tb + 1), np.inf, dtype=np.float32)
    dp[0, 0] = 0.0

    # Sakoe-Chiba band constraint keeps DTW fast (<3 ms) and prevents degenerate warping
    band = max(abs(ta - tb) + 8, int(0.35 * max(ta, tb)))
    for i in range(1, ta + 1):
        j_min = max(1, i - band)
        j_max = min(tb, i + band)
        c_row = cost[i - 1]
        for j in range(j_min, j_max + 1):
            dp[i, j] = c_row[j - 1] + min(dp[i - 1, j], dp[i, j - 1], dp[i - 1, j - 1])

    avg_cost = float(dp[ta, tb]) / float(max(ta, tb))
    return float(max(0.0, min(1.0, 1.0 - avg_cost)))


def decode_wav_bytes_to_16k(wav_bytes: bytes) -> np.ndarray:
    """Decode WAV bytes (8/16-bit mono/stereo, any rate) to 16 kHz mono float32."""
    with wave.open(io.BytesIO(wav_bytes), "rb") as wf:
        sr = wf.getframerate()
        nch = wf.getnchannels()
        sw = wf.getsampwidth()
        raw = wf.readframes(wf.getnframes())

    if sw == 2:
        arr = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
    elif sw == 1:
        arr = (np.frombuffer(raw, dtype=np.uint8).astype(np.float32) - 128.0) / 128.0
    elif sw == 4:
        arr = np.frombuffer(raw, dtype=np.int32).astype(np.float32) / 2147483648.0
    else:
        raise ValueError(f"Unsupported WAV sample width: {sw}")

    if nch > 1:
        arr = arr.reshape(-1, nch).mean(axis=1)

    if sr != SAMPLE_RATE and len(arr) > 1:
        # Linear resample to 16 kHz
        target_len = int(round(len(arr) * (SAMPLE_RATE / float(sr))))
        x_old = np.linspace(0.0, 1.0, len(arr))
        x_new = np.linspace(0.0, 1.0, target_len)
        arr = np.interp(x_new, x_old, arr).astype(np.float32)

    return arr.astype(np.float32)


def write_wav_16k(path: Path, samples: np.ndarray):
    pcm = np.clip(samples * 32767.0, -32768, 32767).astype(np.int16)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(pcm.tobytes())


def _clean_phrase(text: str) -> str:
    s = re.sub(r"[^a-z0-9\s]", " ", (text or "").lower())
    return re.sub(r"\s+", " ", s).strip()


class CustomWakeWordStore:
    """
    Persistent store and matcher for customizable + recorded wake words.
    Default wake word: "robot".
    """

    def __init__(self, base_dir: Optional[Path] = None):
        self.base_dir = Path(base_dir or DEFAULT_WAKE_DIR)
        self.base_dir.mkdir(parents=True, exist_ok=True)
        self._lock = RLock()
        self._primary_wake_word = DEFAULT_WAKE_WORD
        self._custom_aliases: List[str] = []
        self._acoustic_threshold = 0.66
        self._samples: List[Dict] = []
        self._templates: Dict[str, np.ndarray] = {}
        self._load()

    def _cfg_path(self) -> Path:
        return self.base_dir / "config.json"

    def _load(self):
        with self._lock:
            p = self._cfg_path()
            if p.exists():
                try:
                    data = json.loads(p.read_text(encoding="utf-8"))
                    self._primary_wake_word = _clean_phrase(data.get("primary_wake_word")) or DEFAULT_WAKE_WORD
                    self._custom_aliases = [
                        _clean_phrase(a)
                        for a in data.get("custom_aliases", [])
                        if len(_clean_phrase(a)) >= 3
                    ]
                    self._acoustic_threshold = float(data.get("acoustic_threshold", 0.66))
                    self._samples = list(data.get("samples", []))
                except Exception:
                    pass
            # Load MFCC templates from disk
            self._templates.clear()
            valid_samples = []
            for s in self._samples:
                sid = s.get("id")
                tpath = self.base_dir / f"{sid}.npy"
                if sid and tpath.exists():
                    try:
                        self._templates[sid] = np.load(tpath)
                        valid_samples.append(s)
                    except Exception:
                        pass
            self._samples = valid_samples

    def _save(self):
        data = {
            "primary_wake_word": self._primary_wake_word,
            "custom_aliases": self._custom_aliases,
            "acoustic_threshold": self._acoustic_threshold,
            "samples": self._samples,
        }
        tmp = self._cfg_path().with_suffix(".tmp")
        tmp.write_text(json.dumps(data, indent=2), encoding="utf-8")
        os.replace(tmp, self._cfg_path())

    def get_primary_wake_word(self) -> str:
        with self._lock:
            return self._primary_wake_word

    def get_all_text_phrases(self) -> List[str]:
        """Return all active wake phrases (primary + aliases + ASR transcripts from recordings)."""
        with self._lock:
            phrases = []
            for item in (
                [self._primary_wake_word]
                + [a for a in self._custom_aliases if len(_clean_phrase(a)) >= 3]
                + [s.get("label", "") for s in self._samples]
                + [s.get("asr_transcript", "") for s in self._samples if len(_clean_phrase(s.get("asr_transcript", ""))) >= 3]
            ):
                c = _clean_phrase(item)
                if c and c not in phrases:
                    phrases.append(c)
            return phrases or [DEFAULT_WAKE_WORD]

    def set_primary_wake_word(self, phrase: str, acoustic_threshold: Optional[float] = None) -> Dict:
        cleaned = _clean_phrase(phrase)
        if not cleaned:
            raise ValueError("Wake word cannot be empty")
        with self._lock:
            self._primary_wake_word = cleaned
            if acoustic_threshold is not None:
                self._acoustic_threshold = max(0.45, min(0.92, float(acoustic_threshold)))
            self._save()
            return self.get_status()

    def enroll_waveform(
        self,
        samples: np.ndarray,
        label: Optional[str] = None,
        asr_transcript: str = "",
        set_as_primary: bool = True,
    ) -> Dict:
        """
        Trim silence, extract MFCC template, persist WAV + NPY, and register
        both acoustic template and ASR transcript variant.
        """
        trimmed = trim_silence(samples, SAMPLE_RATE)
        if len(trimmed) < int(0.18 * SAMPLE_RATE):
            raise ValueError("Recording too quiet or short — speak clearly near the robot mic")
        peak = float(np.max(np.abs(trimmed)))
        if peak < 0.008:
            raise ValueError("Audio level too low — check that the robot microphone is active")

        mfcc = extract_mfcc(trimmed, SAMPLE_RATE)
        if len(mfcc) < 8:
            raise ValueError("Could not extract speech features from recording")

        asr_clean = _clean_phrase(asr_transcript)
        lbl_clean = _clean_phrase(label) if label else (asr_clean or self._primary_wake_word)

        sid = f"ww_{int(time.time())}_{secrets.token_hex(2)}"
        wav_path = self.base_dir / f"{sid}.wav"
        npy_path = self.base_dir / f"{sid}.npy"
        write_wav_16k(wav_path, trimmed)
        np.save(npy_path, mfcc)

        rec = {
            "id": sid,
            "label": lbl_clean,
            "asr_transcript": asr_clean,
            "duration_sec": round(len(trimmed) / float(SAMPLE_RATE), 2),
            "peak": round(peak, 3),
            "frames": int(len(mfcc)),
            "created_at": time.time(),
        }
        with self._lock:
            self._samples.append(rec)
            self._templates[sid] = mfcc
            if set_as_primary and lbl_clean:
                self._primary_wake_word = lbl_clean
            if (
                len(asr_clean) >= 3
                and asr_clean != self._primary_wake_word
                and asr_clean not in self._custom_aliases
            ):
                self._custom_aliases.append(asr_clean)
            self._save()
        return rec

    def delete_sample(self, sample_id: str) -> bool:
        with self._lock:
            self._samples = [s for s in self._samples if s.get("id") != sample_id]
            self._templates.pop(sample_id, None)
            for ext in (".wav", ".npy"):
                p = self.base_dir / f"{sample_id}{ext}"
                if p.exists():
                    try:
                        p.unlink()
                    except Exception:
                        pass
            self._save()
            return True

    def reset_to_default(self) -> Dict:
        with self._lock:
            for s in list(self._samples):
                sid = s.get("id")
                for ext in (".wav", ".npy"):
                    p = self.base_dir / f"{sid}{ext}"
                    if p.exists():
                        try:
                            p.unlink()
                        except Exception:
                            pass
            self._samples = []
            self._templates.clear()
            self._custom_aliases = []
            self._primary_wake_word = DEFAULT_WAKE_WORD
            self._acoustic_threshold = 0.66
            self._save()
            return self.get_status()

    def match_text(self, text: str) -> Optional[str]:
        """Check whether any active wake phrase appears as whole words in text."""
        norm = _clean_phrase(text)
        if not norm:
            return None
        for phrase in sorted(self.get_all_text_phrases(), key=len, reverse=True):
            if re.search(rf"\b{re.escape(phrase)}\b", norm):
                return phrase
        return None

    def match_audio(self, samples: np.ndarray) -> Tuple[bool, float, Optional[str]]:
        """
        Match a speech segment acoustically against all recorded wake-word
        MFCC templates using DTW cosine similarity.
        """
        with self._lock:
            if not self._templates:
                return False, 0.0, None
            templates = list(self._templates.items())
            labels = {s["id"]: s.get("label", self._primary_wake_word) for s in self._samples}
            thresh = self._acoustic_threshold

        trimmed = trim_silence(samples, SAMPLE_RATE)
        if len(trimmed) < int(0.18 * SAMPLE_RATE):
            return False, 0.0, None
        feat = extract_mfcc(trimmed, SAMPLE_RATE)
        if len(feat) < 8:
            return False, 0.0, None

        best_score = 0.0
        best_label = None
        for sid, tmpl in templates:
            # Also test leading window if user spoke "WakeWord + Command" in one breath
            score = dtw_cosine_similarity(feat, tmpl)
            if len(feat) > int(len(tmpl) * 1.4):
                head_len = min(len(feat), int(len(tmpl) * 1.25))
                score = max(score, dtw_cosine_similarity(feat[:head_len], tmpl))
            if score > best_score:
                best_score = score
                best_label = labels.get(sid)

        return (best_score >= thresh), round(best_score, 3), best_label

    def get_status(self) -> Dict:
        with self._lock:
            return {
                "primary_wake_word": self._primary_wake_word,
                "active_phrases": self.get_all_text_phrases(),
                "acoustic_threshold": round(self._acoustic_threshold, 2),
                "recorded_samples": list(self._samples),
                "has_recorded_templates": len(self._templates) > 0,
            }
