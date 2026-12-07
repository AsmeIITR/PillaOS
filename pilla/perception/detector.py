from __future__ import annotations

from pathlib import Path
from typing import Any

from pilla.core.log import get_logger
from pilla.core.types import Detection


class BaseDetector:
    def detect(self, frame) -> list[Detection]:
        raise NotImplementedError

    def close(self) -> None:
        return None


class UltralyticsDetector(BaseDetector):
    def __init__(self, model_path: str, conf: float = 0.35, iou: float = 0.45, classes: list[str] | None = None):
        from ultralytics import YOLO  # type: ignore

        self.log = get_logger("pilla.detector")
        self.model = YOLO(model_path)
        self.conf = conf
        self.iou = iou
        self.classes = classes or []
        self.log.info("Loaded Ultralytics model: %s", model_path)

    def detect(self, frame) -> list[Detection]:
        results = self.model.predict(frame, conf=self.conf, iou=self.iou, verbose=False)
        out: list[Detection] = []
        if not results:
            return out
        r = results[0]
        names = getattr(r, "names", None) or getattr(self.model, "names", {})
        for box in getattr(r, "boxes", []):
            xyxy = box.xyxy[0].tolist()
            conf = float(box.conf[0]) if box.conf is not None else 0.0
            cls_id = int(box.cls[0]) if box.cls is not None else -1
            label = names.get(cls_id, str(cls_id)) if isinstance(names, dict) else str(cls_id)
            if self.classes and label not in self.classes:
                continue
            out.append(Detection(label=label, conf=conf, x1=xyxy[0], y1=xyxy[1], x2=xyxy[2], y2=xyxy[3]))
        return out


class Detector:
    """Factory/wrapper for vision detectors."""

    def __init__(self, config: dict):
        self.cfg = config
        self.log = get_logger("pilla.detector")
        backend = (config.get("backend") or "ultralytics").lower()
        model_path = config.get("model_path", "models/gate.pt")
        conf = float(config.get("conf", 0.35))
        iou = float(config.get("iou", 0.45))
        classes = config.get("classes")

        self.backend_name = backend
        self.model_path = model_path
        self._impl: BaseDetector | None = None

        if not Path(model_path).exists():
            self.log.warning("Detector model not found: %s (detector disabled until trained)", model_path)
            return

        if backend == "ultralytics":
            self._impl = UltralyticsDetector(model_path, conf=conf, iou=iou, classes=classes)
        else:
            # TensorRT/ONNX backends can be added here; keep interface stable.
            self.log.warning("Backend '%s' not implemented yet; use ultralytics or add backend. Detector disabled.", backend)

    @property
    def available(self) -> bool:
        return self._impl is not None

    def detect(self, frame) -> list[Detection]:
        if not self._impl:
            return []
        return self._impl.detect(frame)

    def close(self) -> None:
        if self._impl:
            self._impl.close()
