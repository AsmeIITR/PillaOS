from __future__ import annotations

from dataclasses import dataclass

from pilla.core.types import MotionIntent
from pilla.perception.gate_detector import GateTarget


@dataclass
class ServoGains:
    yaw_kp: float = 0.8
    heave_kp: float = 0.6
    sway_kp: float = 0.0      # use sway only if needed; yaw usually better
    forward_surge: float = 0.25
    align_deadband: float = 0.08
    max_area_for_approach: float = 0.35  # when larger, switch to pass-through


class VisualServo:
    """Converts gate target error into MotionIntent.

    Frame convention: cx_norm/cy_norm in [-1,1], 0 is centered.
    +cx means target is right of center -> yaw right (positive).
    +cy means target is below center -> heave down (negative up).
    """

    def __init__(self, gains: ServoGains | None = None):
        self.g = gains or ServoGains()
        self.lost_count = 0

    def update(self, target: GateTarget) -> tuple[str, MotionIntent]:
        if not target.found:
            self.lost_count += 1
            # search: slow yaw scan
            if self.lost_count < 40:
                return "SEARCH", MotionIntent(yaw=0.15, source="vision-search")
            return "LOST", MotionIntent(source="vision-lost")

        self.lost_count = 0
        ex = target.cx_norm
        ey = target.cy_norm

        if abs(ex) < self.g.align_deadband:
            ex = 0.0
        if abs(ey) < self.g.align_deadband:
            ey = 0.0

        yaw = max(-0.4, min(0.4, self.g.yaw_kp * ex))
        heave = max(-0.4, min(0.4, -self.g.heave_kp * ey))  # image down => dive? invert: +cy down means go down
        sway = max(-0.3, min(0.3, self.g.sway_kp * ex))

        aligned = abs(target.cx_norm) < 0.12 and abs(target.cy_norm) < 0.12
        if target.area_norm >= self.g.max_area_for_approach and aligned:
            return "PASS_THROUGH", MotionIntent(surge=0.5, yaw=yaw * 0.3, heave=heave * 0.3, source="vision-pass")
        if aligned:
            return "APPROACH", MotionIntent(surge=self.g.forward_surge, yaw=yaw, heave=heave, sway=sway, source="vision-approach")
        return "ALIGN", MotionIntent(surge=0.05, yaw=yaw, heave=heave, sway=sway, source="vision-align")
