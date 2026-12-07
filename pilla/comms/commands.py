from __future__ import annotations

from pilla.core.types import MotionIntent


def clamp_pwm(v: int, lo: int = 1100, hi: int = 1900) -> int:
    return max(lo, min(hi, int(v)))


def intent_to_rc_override(intent: MotionIntent, cfg: dict) -> dict[int, int]:
    """Convert normalized MotionIntent to ArduSub RC channel override map.

    ArduSub default RC mapping (also in config): 1 roll,2 pitch,3 throttle,4 yaw,5 forward,6 lateral.
    Convention used here:
      - surge  (+forward) -> channel forward, higher PWM
      - sway   (+right)   -> channel lateral, higher PWM
      - heave  (+up)      -> channel throttle, higher PWM (ArduSub: higher throttle = up)
      - yaw    (+cw/right yaw) -> channel yaw, higher PWM
      - roll/pitch passed through
    """
    rc = cfg.get("rc_neutral", 1500)
    lo = cfg.get("rc_min", 1100)
    hi = cfg.get("rc_max", 1900)
    ch = cfg.get("channels", {})
    scale = cfg.get("scale", {})

    def ch_pwm(name: str, value: float) -> tuple[int, int] | None:
        chan = ch.get(name)
        if not chan:
            return None
        s = float(scale.get(name, 300))
        pwm = clamp_pwm(int(round(rc + value * s)), lo, hi)
        return int(chan), pwm

    i = intent.clamp()
    out: dict[int, int] = {}

    # Neutral baseline for the 6 motion channels
    for name in ("roll", "pitch", "throttle", "yaw", "forward", "lateral"):
        chan = ch.get(name)
        if chan:
            out[int(chan)] = int(rc)

    mapping = {
        "forward": i.surge,
        "lateral": i.sway,
        "throttle": i.heave,
        "yaw": i.yaw,
        "roll": i.roll,
        "pitch": i.pitch,
    }
    for name, val in mapping.items():
        item = ch_pwm(name, val)
        if item:
            out[item[0]] = item[1]
    return out


def neutral_rc(cfg: dict) -> dict[int, int]:
    rc = cfg.get("rc_neutral", 1500)
    ch = cfg.get("channels", {})
    return {int(v): int(rc) for v in ch.values() if isinstance(v, int)}
