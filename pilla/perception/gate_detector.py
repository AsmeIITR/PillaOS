from __future__ import annotations

from dataclasses import dataclass

from pilla.core.types import Detection


@dataclass
class GateTarget:
    found: bool
    cx_norm: float = 0.0  # -1 left .. +1 right
    cy_norm: float = 0.0  # -1 up .. +1 down
    area_norm: float = 0.0
    confidence: float = 0.0
    bbox: tuple[float, float, float, float] | None = None
    label: str = "gate"


def pick_gate_detection(detections: list[Detection], frame_w: int, frame_h: int, label: str = "gate") -> GateTarget:
    candidates = [d for d in detections if d.label == label]
    if not candidates:
        return GateTarget(found=False)
    # choose highest confidence, tie-break by area
    d = sorted(candidates, key=lambda x: (x.conf, x.area), reverse=True)[0]
    cx = d.cx / max(1.0, frame_w)
    cy = d.cy / max(1.0, frame_h)
    return GateTarget(
        found=True,
        cx_norm=(cx - 0.5) * 2.0,
        cy_norm=(cy - 0.5) * 2.0,
        area_norm=d.area / max(1.0, frame_w * frame_h),
        confidence=d.conf,
        bbox=(d.x1, d.y1, d.x2, d.y2),
        label=d.label,
    )
