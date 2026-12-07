from __future__ import annotations

from dataclasses import dataclass, field, asdict
from time import time
from typing import Any


def now() -> float:
    return time()


@dataclass
class MotionIntent:
    """Normalized motion command in vehicle/body frame.

    Values are in [-1.0, 1.0]. surge: +forward, sway: +right, heave: +down-positive-rc? 
    We use vehicle convention: surge +forward, sway +right, heave +up, yaw +clockwise.
    The MAVLink layer converts to ArduSub RC conventions.
    """

    surge: float = 0.0
    sway: float = 0.0
    heave: float = 0.0
    yaw: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    source: str = "unknown"
    stamp: float = field(default_factory=now)

    def clamp(self) -> "MotionIntent":
        for k in ("surge", "sway", "heave", "yaw", "roll", "pitch"):
            v = getattr(self, k)
            setattr(self, k, max(-1.0, min(1.0, float(v))))
        return self

    def is_zero(self, eps: float = 1e-3) -> bool:
        return all(abs(getattr(self, k)) <= eps for k in ("surge", "sway", "heave", "yaw", "roll", "pitch"))

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class VehicleState:
    connected: bool = False
    armed: bool = False
    mode: str = "UNKNOWN"
    system_status: int = 0
    last_heartbeat: float = 0.0

    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    rollspeed: float = 0.0
    pitchspeed: float = 0.0
    yawspeed: float = 0.0

    depth_m: float = 0.0
    alt_m: float = 0.0
    pressure_mbar: float = 0.0
    temperature_c: float = 0.0

    battery_v: float = 0.0
    battery_a: float | None = None
    battery_remaining_pct: float | None = None

    groundspeed_mps: float = 0.0
    climb_mps: float = 0.0
    heading_deg: float | None = None

    gps_fix: int = 0
    sats: int = 0

    lat: int | None = None
    lon: int | None = None

    errors: list[str] = field(default_factory=list)
    stamp: float = field(default_factory=now)

    def age_s(self) -> float:
        return now() - self.last_heartbeat if self.last_heartbeat else float("inf")

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class Detection:
    label: str
    conf: float
    x1: float
    y1: float
    x2: float
    y2: float
    stamp: float = field(default_factory=now)

    @property
    def cx(self) -> float:
        return (self.x1 + self.x2) / 2

    @property
    def cy(self) -> float:
        return (self.y1 + self.y2) / 2

    @property
    def area(self) -> float:
        return max(0.0, self.x2 - self.x1) * max(0.0, self.y2 - self.y1)


@dataclass
class MissionStatus:
    name: str = ""
    state: str = "idle"
    detail: str = ""
    started_at: float = 0.0
    stamp: float = field(default_factory=now)
    ok: bool | None = None
