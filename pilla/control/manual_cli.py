from __future__ import annotations

import select
import signal
import sys
import termios
import time
import tty

from pilla.comms.commands import intent_to_rc_override, neutral_rc
from pilla.control.arbiter import safe_intent
from pilla.core.log import get_logger
from pilla.core.types import MotionIntent
from pilla.safety.watchdog import CommandWatchdog


def run_terminal_teleop(bridge, vehicle_cfg: dict) -> int:
    """Keyboard teleop with watchdog and deadman-on-keypress behavior.

    Keys:
      w/s forward/back, a/d lateral left/right, i/k up/down, j/l yaw left/right
      space neutral, r arm, f disarm, m ALT_HOLD, n MANUAL, e estop/disarm, q quit
      +/- speed
    """
    log = get_logger("pilla.teleop")
    control_cfg = vehicle_cfg.get("control", {})
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    intent = MotionIntent(source="keyboard")
    speed = 0.5
    running = True
    last_key = 0.0

    def safe_neutral():
        try:
            bridge.send_rc_override(neutral_rc(control_cfg))
        except Exception:
            pass

    watchdog = CommandWatchdog(timeout_s=float(vehicle_cfg.get("safety", {}).get("command_timeout_s", 0.4)), on_timeout=safe_neutral, name="teleop_watchdog")
    watchdog.start()

    def report_state(prefix: str) -> None:
        try:
            s = bridge.get_state()
            log.info("%s armed=%s mode=%s", prefix, s.armed, s.mode)
        except Exception as e:
            log.error("state read failed: %s", e)

    def on_sig(_s, _f):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    print("Pilla teleop. w/s surge, a/d sway, i/k heave, j/l yaw, space stop, r arm, f disarm, m ALT_HOLD, n MANUAL, e estop, +/- speed, q quit")
    print("Safety: keep props off for bench test. Neutral sent when keys stop or on timeout.")
    report_state("Current state:")

    try:
        tty.setcbreak(fd)
        last_send = 0.0
        while running:
            now = time.time()
            dr, _, _ = select.select([sys.stdin], [], [], 0.05)
            if dr:
                ch = sys.stdin.read(1)
                last_key = now
                if ch == 'q':
                    running = False
                    break
                elif ch == ' ':
                    intent = MotionIntent(source="keyboard")
                elif ch == 'w':
                    intent.surge = min(1.0, speed)
                elif ch == 's':
                    intent.surge = max(-1.0, -speed)
                elif ch == 'a':
                    intent.sway = max(-1.0, -speed)
                elif ch == 'd':
                    intent.sway = min(1.0, speed)
                elif ch == 'i':
                    intent.heave = min(1.0, speed)
                elif ch == 'k':
                    intent.heave = max(-1.0, -speed)
                elif ch == 'j':
                    intent.yaw = max(-1.0, -speed)
                elif ch == 'l':
                    intent.yaw = min(1.0, speed)
                elif ch == 'r':
                    log.info("Arm requested")
                    try:
                        bridge.arm(force=False)
                        time.sleep(1.2)
                        report_state("After arm:")
                    except Exception as e:
                        log.error("arm failed: %s", e)
                elif ch == 'f':
                    log.info("Disarm requested")
                    try:
                        bridge.disarm(force=False)
                        time.sleep(1.2)
                        report_state("After disarm:")
                    except Exception as e:
                        log.error("disarm failed: %s", e)
                elif ch == 'm':
                    bridge.set_mode("ALT_HOLD")
                    time.sleep(0.8)
                    report_state("After mode:")
                elif ch == 'n':
                    bridge.set_mode("MANUAL")
                    time.sleep(0.8)
                    report_state("After mode:")
                elif ch == 'e':
                    log.warning("E-STOP")
                    intent = MotionIntent(source="keyboard")
                    safe_neutral()
                    try:
                        bridge.disarm(force=True)
                        time.sleep(1.2)
                        report_state("After E-STOP:")
                    except Exception:
                        pass
                elif ch in ('+', '='):
                    speed = min(1.0, speed + 0.1)
                    print(f"speed={speed:.1f}")
                elif ch == '-':
                    speed = max(0.1, speed - 0.1)
                    print(f"speed={speed:.1f}")

            # deadman: no key recently => neutral
            if now - last_key > 0.25 and not intent.is_zero():
                intent = MotionIntent(source="keyboard")

            if now - last_send >= 0.1:
                safe = safe_intent(intent, bridge.get_state(), vehicle_cfg)
                bridge.send_rc_override(intent_to_rc_override(safe, control_cfg))
                watchdog.kick()
                last_send = now
        return 0
    finally:
        try:
            safe_neutral()
            time.sleep(0.1)
            bridge.clear_rc_override()
        except Exception:
            pass
        watchdog.stop()
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        print("\nTeleop exited cleanly.")
