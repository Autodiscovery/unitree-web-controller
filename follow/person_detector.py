"""
Offline on-robot human detector for Unitree PC2 (Jetson Orin NX / x86_64).

Primary backend:
  - YOLOv8n ONNX (640x640, COCO class 0 = person) via OpenCV cv2.dnn
    (models/vision/yolov8n.onnx, downloaded via scripts/download_follow_models.sh)
Fallback backend:
  - OpenCV HOG default people detector (for unit tests / environments without ONNX weights)
"""

import os
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import numpy as np


DEFAULT_VISION_DIR = Path(__file__).resolve().parent.parent / "models" / "vision"
DEFAULT_YOLO_ONNX = DEFAULT_VISION_DIR / "yolov8n.onnx"


@dataclass
class PersonDetection:
    x1: int
    y1: int
    x2: int
    y2: int
    confidence: float
    img_width: int
    img_height: int
    torso_hist: Optional[np.ndarray] = None

    @property
    def width(self) -> int:
        return max(1, self.x2 - self.x1)

    @property
    def height(self) -> int:
        return max(1, self.y2 - self.y1)

    @property
    def cx(self) -> float:
        return 0.5 * (self.x1 + self.x2)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y1 + self.y2)

    @property
    def bbox(self) -> Tuple[int, int, int, int]:
        return (self.x1, self.y1, self.x2, self.y2)

    def to_dict(self) -> dict:
        return {
            "x1": int(self.x1),
            "y1": int(self.y1),
            "x2": int(self.x2),
            "y2": int(self.y2),
            "confidence": round(float(self.confidence), 3),
            "img_width": int(self.img_width),
            "img_height": int(self.img_height),
        }


def extract_torso_histogram(bgr: np.ndarray, x1: int, y1: int, x2: int, y2: int) -> Optional[np.ndarray]:
    """Compute a compact normalized HSV histogram over the upper-torso ROI for target re-ID."""
    h, w = bgr.shape[:2]
    bw = x2 - x1
    bh = y2 - y1
    if bw < 12 or bh < 16:
        return None
    rx1 = max(0, int(x1 + 0.25 * bw))
    rx2 = min(w, int(x1 + 0.75 * bw))
    ry1 = max(0, int(y1 + 0.18 * bh))
    ry2 = min(h, int(y1 + 0.58 * bh))
    if rx2 <= rx1 + 4 or ry2 <= ry1 + 4:
        return None
    roi = bgr[ry1:ry2, rx1:rx2]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1], None, [12, 8], [0, 180, 0, 256]).astype(np.float32)
    norm = float(np.linalg.norm(hist))
    if norm < 1e-6:
        return None
    return (hist.ravel() / norm).astype(np.float32)


def _letterbox(bgr: np.ndarray, size: int = 640) -> Tuple[np.ndarray, float, int, int]:
    """Resize preserving aspect ratio with gray padding to (size, size)."""
    h, w = bgr.shape[:2]
    scale = min(size / float(w), size / float(h))
    nw = max(1, int(round(w * scale)))
    nh = max(1, int(round(h * scale)))
    resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    pad_x = (size - nw) // 2
    pad_y = (size - nh) // 2
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    canvas[pad_y : pad_y + nh, pad_x : pad_x + nw] = resized
    return canvas, scale, pad_x, pad_y


class PersonDetector:
    """Offline human detector (YOLOv8n ONNX via cv2.dnn, with HOG fallback)."""

    def __init__(
        self,
        model_path: Optional[Path] = None,
        conf_threshold: float = 0.45,
        nms_threshold: float = 0.45,
        input_size: int = 640,
        allow_hog_fallback: bool = True,
    ):
        self.model_path = Path(model_path or os.getenv("UNITREE_FOLLOW_MODEL", str(DEFAULT_YOLO_ONNX)))
        self.conf_threshold = float(conf_threshold)
        self.nms_threshold = float(nms_threshold)
        self.input_size = int(input_size)
        self.allow_hog_fallback = bool(allow_hog_fallback)

        self._net = None
        self._hog = None
        self._backend = "uninitialized"
        self._error: Optional[str] = None

    @property
    def backend(self) -> str:
        return self._backend

    @property
    def error(self) -> Optional[str]:
        return self._error

    def init(self) -> bool:
        """Load ONNX detector into cv2.dnn (or fall back to HOG)."""
        if self._net is not None or self._hog is not None:
            return True

        if self.model_path.exists():
            try:
                net = cv2.dnn.readNetFromONNX(str(self.model_path))
                net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
                net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
                self._net = net
                self._backend = f"yolov8n_onnx ({self.model_path.name})"
                self._error = None
                return True
            except Exception as exc:
                self._error = f"ONNX load failed: {exc}"

        if self.allow_hog_fallback:
            try:
                hog = cv2.HOGDescriptor()
                hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
                self._hog = hog
                self._backend = "opencv_hog_fallback"
                return True
            except Exception as exc:
                self._error = f"HOG init failed: {exc}"

        self._backend = "unavailable"
        return False

    def detect_jpeg(self, jpeg_bytes: bytes) -> Tuple[Optional[np.ndarray], List[PersonDetection]]:
        """Decode JPEG bytes to BGR and detect humans."""
        if not jpeg_bytes:
            return None, []
        arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if bgr is None or bgr.size == 0:
            return None, []
        return bgr, self.detect(bgr)

    def detect(self, bgr: np.ndarray) -> List[PersonDetection]:
        """Run human detection on a BGR OpenCV image and return filtered PersonDetections."""
        if bgr is None or bgr.size == 0:
            return []
        if self._net is None and self._hog is None:
            if not self.init():
                return []

        if self._net is not None:
            return self._detect_yolo(bgr)
        if self._hog is not None:
            return self._detect_hog(bgr)
        return []

    def _detect_yolo(self, bgr: np.ndarray) -> List[PersonDetection]:
        h, w = bgr.shape[:2]
        padded, scale, pad_x, pad_y = _letterbox(bgr, self.input_size)
        blob = cv2.dnn.blobFromImage(
            padded, scalefactor=1.0 / 255.0, size=(self.input_size, self.input_size), swapRB=True, crop=False
        )
        self._net.setInput(blob)
        raw = self._net.forward()  # YOLOv8 output: (1, 84, 8400)

        preds = raw[0]
        if preds.ndim == 2 and preds.shape[0] < preds.shape[1]:
            preds = preds.T  # (8400, 84)

        # COCO class 0 is 'person' -> index 4
        if preds.shape[1] < 5:
            return []
        person_scores = preds[:, 4]
        mask = person_scores >= self.conf_threshold
        if not np.any(mask):
            return []

        sel = preds[mask]
        scores = person_scores[mask]

        cx = (sel[:, 0] - pad_x) / scale
        cy = (sel[:, 1] - pad_y) / scale
        bw = sel[:, 2] / scale
        bh = sel[:, 3] / scale

        x1 = np.clip(cx - 0.5 * bw, 0, w - 1)
        y1 = np.clip(cy - 0.5 * bh, 0, h - 1)
        x2 = np.clip(cx + 0.5 * bw, 1, w)
        y2 = np.clip(cy + 0.5 * bh, 1, h)

        boxes_xywh = np.stack([x1, y1, np.maximum(1.0, x2 - x1), np.maximum(1.0, y2 - y1)], axis=1).tolist()
        indices = cv2.dnn.NMSBoxes(boxes_xywh, scores.tolist(), self.conf_threshold, self.nms_threshold)
        if indices is None or len(indices) == 0:
            return []

        flat_idx = np.asarray(indices).reshape(-1).tolist()
        dets: List[PersonDetection] = []
        for idx in flat_idx:
            ix1, iy1, ix2, iy2 = int(round(x1[idx])), int(round(y1[idx])), int(round(x2[idx])), int(round(y2[idx]))
            if (ix2 - ix1) < 16 or (iy2 - iy1) < 28:
                continue
            hist = extract_torso_histogram(bgr, ix1, iy1, ix2, iy2)
            dets.append(
                PersonDetection(
                    x1=ix1,
                    y1=iy1,
                    x2=ix2,
                    y2=iy2,
                    confidence=float(scores[idx]),
                    img_width=w,
                    img_height=h,
                    torso_hist=hist,
                )
            )
        return dets

    def _detect_hog(self, bgr: np.ndarray) -> List[PersonDetection]:
        h, w = bgr.shape[:2]
        scale = 1.0
        proc = bgr
        if w > 640:
            scale = 640.0 / float(w)
            proc = cv2.resize(bgr, (640, max(64, int(round(h * scale)))))
        rects, weights = self._hog.detectMultiScale(
            proc, winStride=(8, 8), padding=(4, 4), scale=1.06
        )
        dets: List[PersonDetection] = []
        for (rx, ry, rw, rh), wt in zip(rects, weights):
            conf = float(wt)
            if conf < 0.35:
                continue
            ix1 = max(0, int(round(rx / scale)))
            iy1 = max(0, int(round(ry / scale)))
            ix2 = min(w, int(round((rx + rw) / scale)))
            iy2 = min(h, int(round((ry + rh) / scale)))
            hist = extract_torso_histogram(bgr, ix1, iy1, ix2, iy2)
            dets.append(
                PersonDetection(
                    x1=ix1,
                    y1=iy1,
                    x2=ix2,
                    y2=iy2,
                    confidence=min(1.0, conf),
                    img_width=w,
                    img_height=h,
                    torso_hist=hist,
                )
            )
        return dets
