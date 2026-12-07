from __future__ import annotations

import time
from typing import Iterator

from pilla.core.log import get_logger


def build_gstreamer_pipeline(cfg: dict) -> str:
    template = cfg.get("pipeline")
    if not template:
        raise ValueError("camera.pipeline missing")
    return template.format(
        sensor_id=cfg.get("sensor_id", 0),
        width=cfg.get("width", 1280),
        height=cfg.get("height", 720),
        fps=cfg.get("fps", 30),
        flip_method=cfg.get("flip_method", 0),
    )


class Camera:
    def __init__(self, config: dict):
        self.cfg = config
        self.log = get_logger("pilla.camera")
        self.cap = None

    def open(self):
        try:
            import cv2  # type: ignore
        except Exception as e:
            raise RuntimeError(f"OpenCV required for camera: {e}") from e
        source = self.cfg.get("source", "csi")
        if source == "csi":
            pipeline = build_gstreamer_pipeline(self.cfg)
            self.log.info("Opening CSI camera via GStreamer")
            self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        else:
            dev = self.cfg.get("device", 0)
            self.log.info("Opening video device %s", dev)
            self.cap = cv2.VideoCapture(dev)
        if not self.cap or not self.cap.isOpened():
            raise RuntimeError("Failed to open camera")
        return self

    def read(self):
        if not self.cap:
            raise RuntimeError("Camera not opened")
        ok, frame = self.cap.read()
        if not ok:
            return None
        return frame

    def frames(self) -> Iterator:
        while True:
            frame = self.read()
            if frame is None:
                time.sleep(0.01)
                continue
            yield frame

    def close(self) -> None:
        if self.cap:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None
