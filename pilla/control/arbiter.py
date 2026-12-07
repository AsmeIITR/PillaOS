from __future__ import annotations

import time
from dataclasses import dataclass

from pilla.comms.commands import intent_to_rc_override, neutral_rc
from pilla.core.log import get_logger
from pilla.core.types import MotionIntent, VehicleState


@dataclass
class ControlSource:
    name: str
    priority: int
    intent: MotionIntent
    expires_at: float


class CommandArbiter:
    """Selects highest-priority non-expired command source and applies safety limits."""

    def __init__(self, config: dict):
        self.cfg = config
        self.log = get_logger("pilla.arbiter")
        self._sources: dict[str, ControlSource] = {}

    def update(self, name: str, intent: MotionIntent, priority: int, ttl_s: float) -> None:
        self._sources[name] = ControlSource(name=name, priority=priority, intent=intent.clamp(), expires_at=time.time() + ttl_s)

    def clear(self, name: str) -> None:
        self._sources.pop(name, None)

    def select(self) -> MotionIntent:
        now = time.time()
        active = [s for s in self._sources.values() if s.expires_at >= now]
        if not active:
            return MotionIntent(source="idle")
        active.sort(key=lambda s: s.priority, reverse=True)
        chosen = active[0]
        intent = MotionIntent(**chosen.intent.to_dict())
        intent.source = chosen.name
        return self._apply_limits(intent)

    def _apply_limits(self, intent: MotionIntent) -> MotionIntent:
        # Conservative defaults; tune in config later.
        lim = self.cfg.get("limits", {})
        for axis, default in (("surge", 0.7), ("sway", 0.6), ("heave", 0.6), ("yaw", 0.5), ("roll", 0.4), ("pitch", 0.4)):
            m = float(lim.get(axis, default))
            v = getattr(intent, axis)
            setattr(intent, axis, max(-m, min(m, v)))
        return intent

    def to_rc(self, intent: MotionIntent) -> dict[int, int]:
        return intent_to_rc_override(intent, self.cfg.get("control", {}))

    def neutral(self) -> dict[int, int]:
        return neutral_rc(self.cfg.get("control", {}))


def depth_safety_clamp(intent: MotionIntent, state: VehicleState, config: dict) -> MotionIntent:
    safety = config.get("safety", {})
    dmin = float(safety.get("depth_min_m", -0.5))
    dmax = float(safety.get("depth_max_m", 2.0))
    out = MotionIntent(**intent.to_dict())
    # heave: +up in our convention
    if state.depth_m >= dmax and out.heave < 0:
        out.heave = 0.0
        out.source = out.source + "+depth_max"
    if state.depth_m <= dmin and out.heave > 0:
        out.heave = 0.0
        out.source = out.source + "+depth_min"
    return out
