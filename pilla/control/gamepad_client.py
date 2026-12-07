from __future__ import annotations

import argparse
import json
import socket
import time

from pilla.core.config import load_config
from pilla.core.log import setup_logging, get_logger


def _apply_deadzone(v: float, dz: float) -> float:
    if abs(v) < dz:
        return 0.0
    # rescale remaining range
    sign = 1.0 if v > 0 else -1.0
    return sign * (abs(v) - dz) / (1.0 - dz)


def main(argv: list[str] | None = None) -> int:
    """Run on the LAPTOP. Reads gamepad and sends MotionIntent packets to Jetson."""
    parser = argparse.ArgumentParser(prog="pilla-teleop-client", description="Send gamepad commands to Pilla over LAN")
    parser.add_argument("--host", required=True, help="Jetson IP address")
    parser.add_argument("--port", type=int, default=14555)
    parser.add_argument("--config", default="config/teleop.yaml")
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--log-level", default="INFO")
    args = parser.parse_args(argv)

    setup_logging(args.log_level)
    log = get_logger("pilla.gamepad")

    try:
        import pygame  # type: ignore
    except Exception as e:
        log.error("pygame is required on the laptop client: pip install pygame (%s)", e)
        return 2

    cfg = load_config(args.config)
    ccfg = cfg.get("controller", {})
    deadzone = float(ccfg.get("deadzone", 0.12))
    axis_map = ccfg.get("axis_map", {"surge": 1, "sway": 0, "yaw": 3, "heave": 4})
    invert = ccfg.get("invert", {"surge": True, "sway": False, "yaw": False, "heave": True})
    buttons_map = ccfg.get("buttons", {})
    deadman_button = ccfg.get("deadman_button", None)

    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() < 1:
        log.error("No joystick detected")
        return 1
    js = pygame.joystick.Joystick(0)
    js.init()
    log.info("Joystick: %s axes=%s buttons=%s", js.get_name(), js.get_numaxes(), js.get_numbuttons())

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (args.host, args.port)
    seq = 0

    def axis(name: str) -> float:
        idx = axis_map.get(name)
        if idx is None or idx >= js.get_numaxes():
            return 0.0
        v = float(js.get_axis(int(idx)))
        if invert.get(name, False):
            v = -v
        return _apply_deadzone(v, deadzone)

    log.info("Sending to %s:%s at %.1f Hz. Ctrl+C to stop.", args.host, args.port, args.rate)
    period = 1.0 / max(1.0, args.rate)
    try:
        while True:
            pygame.event.pump()
            pressed = {name: bool(js.get_button(int(idx))) for name, idx in buttons_map.items() if idx < js.get_numbuttons()}

            deadman_ok = True
            if deadman_button is not None and int(deadman_button) < js.get_numbuttons():
                deadman_ok = bool(js.get_button(int(deadman_button)))
            pressed["deadman"] = deadman_ok

            intent = {
                "surge": axis("surge") if deadman_ok else 0.0,
                "sway": axis("sway") if deadman_ok else 0.0,
                "heave": axis("heave") if deadman_ok else 0.0,
                "yaw": axis("yaw") if deadman_ok else 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "buttons": pressed,
                "seq": seq,
                "stamp": time.time(),
            }
            sock.sendto(json.dumps(intent).encode("utf-8"), dest)
            seq += 1
            time.sleep(period)
    except KeyboardInterrupt:
        # send neutral on exit
        for _ in range(3):
            sock.sendto(json.dumps({"surge": 0, "sway": 0, "heave": 0, "yaw": 0, "roll": 0, "pitch": 0, "buttons": {}, "seq": seq, "stamp": time.time()}).encode("utf-8"), dest)
            time.sleep(0.05)
        log.info("Stopped")
        return 0
    finally:
        sock.close()
        pygame.quit()


if __name__ == "__main__":
    raise SystemExit(main())
