"""Individual thruster test for ArduSub.

ArduSub's ``MAV_CMD_DO_MOTOR_TEST`` handler lives on the COMMAND_INT path and
has a few firmware-specific requirements:

* The vehicle must be **armed** before the test can start.
* ``param1`` is the raw 0-based motor output index used by
  ``AP_MotorsMatrix::output_test_num`` (0 -> SERVO1 / motor 1).
* ``param2`` must be ``MOTOR_TEST_THROTTLE_PERCENT`` (0) or PWM (1).
* ``param6`` (the COMMAND_INT ``y`` field) must be ``MOTOR_TEST_ORDER_BOARD``.
* Commands must keep arriving at >= 2 Hz or the firmware stops the test,
  disarms, and enforces a 10 second cooldown before another attempt.

The CLI exposes motor numbers as 1..N by default and subtracts ``index_base``
before sending them to the firmware. Pass ``--index-base 0`` to address raw
output indices instead.

This module is intentionally hardware-light so it can be unit tested with a
fake bridge. Nothing here touches a vehicle unless ``run_motor_test`` is called
with a connected bridge.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Iterable

from pilla.core.log import get_logger

# MAVLink / ArduSub constants (kept local so tests do not need pymavlink).
MAV_CMD_DO_MOTOR_TEST = 209
MAV_RESULT_ACCEPTED = 0
MOTOR_TEST_THROTTLE_PERCENT = 0
MOTOR_TEST_ORDER_BOARD = 2

# The ArduSub motor test has to be fed faster than 2 Hz or it times out.
MIN_SAFE_RATE_HZ = 5.0
DEFAULT_RATE_HZ = 10.0

# Modes where arming could start autonomous motion. A bench motor test must
# not run in these; switch to MANUAL while disarmed.
AUTONOMOUS_MODES = {"AUTO", "GUIDED", "CIRCLE", "POSHOLD", "SURFTRAK"}


def power_to_ardusub_pct(power_pct: float, *, reverse: bool = False) -> float:
    """Convert user power percent to ArduSub motor-test throttle percent.

    ArduSub maps 0..100% linearly across RC min..max:
      0%   -> RC min  (full reverse)
      50%  -> RC mid  (neutral / stop)
      100% -> RC max  (full forward)

    A user asking for "10% throttle" expects ~10% power, not near-full-reverse.
    This helper maps 0..100 power to 50..100 (forward) or 50..0 (reverse).
    """
    power = max(0.0, min(100.0, float(power_pct)))
    delta = power / 2.0
    return 50.0 - delta if reverse else 50.0 + delta


def motor_test_command(raw_motor: int, throttle_pct: float) -> dict[str, Any]:
    """Build the keyword arguments for ``MAVLinkBridge.send_command_int``.

    ``throttle_pct`` is the ArduSub motor-test percent: 0=full reverse,
    50=neutral, 100=full forward. Use :func:`power_to_ardusub_pct` for a
    human-friendly power percentage.
    """
    return {
        "command": MAV_CMD_DO_MOTOR_TEST,
        "param1": float(raw_motor),
        "param2": float(MOTOR_TEST_THROTTLE_PERCENT),
        "param3": float(throttle_pct),
        "param4": 0.0,
        # param5 (x) = motor count, unused by ArduSub
        "x": 0,
        # param6 (y) = test order
        "y": MOTOR_TEST_ORDER_BOARD,
        # param7 (z) = unused
        "z": 0.0,
    }


def parse_motor_list(spec: str | None, *, count: int, index_base: int = 1) -> list[int]:
    """Parse a motor selection such as ``1-8``, ``1,3,5`` or ``all``.

    ``count`` is the number of thrusters and ``index_base`` is the user-facing
    numbering base (1 -> motor numbers 1..count). The result keeps the
    user-facing numbering; conversion to raw indices happens in
    :class:`MotorTestPlan`.
    """
    if count <= 0:
        raise ValueError("thruster count must be positive")
    if index_base not in (0, 1):
        raise ValueError("index_base must be 0 or 1")

    if spec is None or str(spec).strip().lower() in ("", "all", "*"):
        return list(range(index_base, index_base + count))

    selected: set[int] = set()
    for chunk in str(spec).split(","):
        chunk = chunk.strip()
        if not chunk:
            continue
        if "-" in chunk:
            lo_s, hi_s = chunk.split("-", 1)
            lo, hi = int(lo_s), int(hi_s)
            if hi < lo:
                lo, hi = hi, lo
            selected.update(range(lo, hi + 1))
        else:
            selected.add(int(chunk))

    motors = sorted(selected)
    if not motors:
        raise ValueError("no motors selected")

    for motor in motors:
        raw = motor - index_base
        if raw < 0 or raw >= count:
            valid = f"{index_base}..{index_base + count - 1}"
            raise ValueError(
                f"motor {motor} is out of range for {count} thrusters "
                f"(valid motor numbers: {valid})"
            )
    return motors


@dataclass
class MotorTestPlan:
    motors: list[int]
    throttle_pct: float = 10.0
    duration_s: float = 2.0
    rate_hz: float = DEFAULT_RATE_HZ
    settle_s: float = 0.6
    index_base: int = 1
    reverse: bool = False

    def __post_init__(self) -> None:
        if not self.motors:
            raise ValueError("motor list is empty")
        if not (0.0 < self.throttle_pct <= 100.0):
            raise ValueError("throttle power must be in (0, 100] percent")
        if self.duration_s <= 0.0:
            raise ValueError("duration must be > 0 seconds")
        if self.settle_s < 0.0:
            raise ValueError("settle must be >= 0 seconds")
        if self.rate_hz < MIN_SAFE_RATE_HZ:
            raise ValueError(f"rate must be >= {MIN_SAFE_RATE_HZ:g} Hz for ArduSub motor test")
        self.motors = list(self.motors)

    def raw_index(self, motor: int) -> int:
        return int(motor) - int(self.index_base)

    @property
    def ardusub_throttle_pct(self) -> float:
        """ArduSub MOTOR_TEST_THROTTLE_PERCENT value (50 = neutral)."""
        return power_to_ardusub_pct(self.throttle_pct, reverse=self.reverse)

    def describe(self) -> str:
        direction = "reverse" if self.reverse else "forward"
        lines = [
            "Motor test plan (PROPS MUST BE REMOVED)",
            f"  motors      : {', '.join(str(m) for m in self.motors)}",
            f"  raw indices : {', '.join(str(self.raw_index(m)) for m in self.motors)}",
            f"  power       : {self.throttle_pct:g}% {direction} (ArduSub motor-test {self.ardusub_throttle_pct:g}%, 50=stop)",
            f"  duration    : {self.duration_s:g}s per motor",
            f"  rate        : {self.rate_hz:g} Hz",
            f"  settle      : {self.settle_s:g}s between motors",
        ]
        return "\n".join(lines)


class _AckTracker:
    """Collects COMMAND_ACK results and STATUSTEXT lines during a test."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.results: list[int] = []
        self.texts: list[str] = []

    def __call__(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "COMMAND_ACK" and int(getattr(msg, "command", -1)) == MAV_CMD_DO_MOTOR_TEST:
            with self._lock:
                self.results.append(int(msg.result))
        elif mtype == "STATUSTEXT":
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("utf-8", errors="ignore")
            text = str(text)
            low = text.lower()
            if any(k in low for k in ("motor", "arm", "disarm", "safety", "depth", "throttle", "failsafe", "lost", "manual")):
                with self._lock:
                    self.texts.append(text)

    @property
    def failure(self) -> int | None:
        with self._lock:
            for result in self.results:
                if result != MAV_RESULT_ACCEPTED:
                    return result
        return None

    def recent_texts(self, limit: int = 5) -> list[str]:
        with self._lock:
            return self.texts[-limit:]


def _hold(
    bridge: Any,
    raw_motor: int,
    throttle_pct: float,
    duration_s: float,
    rate_hz: float,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    keepalive: Callable[[], None] | None = None,
) -> None:
    """Send the same motor test frame repeatedly for ``duration_s``."""
    period = 1.0 / max(MIN_SAFE_RATE_HZ, float(rate_hz))
    end = clock() + max(0.0, float(duration_s))
    while True:
        if keepalive is not None:
            try:
                keepalive()
            except Exception:  # noqa: BLE001 - keepalive must not kill the test
                pass
        bridge.send_command_int(**motor_test_command(raw_motor, throttle_pct))
        now = clock()
        remaining = end - now
        if remaining <= 0:
            return
        sleep(min(period, remaining))


def _stop_motors(
    bridge: Any,
    raw_motors: Iterable[int],
    rate_hz: float,
    settle_s: float,
    clock: Callable[[], float],
    sleep: Callable[[float], None],
    rounds: int = 3,
    keepalive: Callable[[], None] | None = None,
) -> None:
    """Send neutral/stop to the tested motors a few times.

    For ArduSub MOTOR_TEST_THROTTLE_PERCENT, 50%% is neutral/stop.
    (0%% is full reverse, 100%% is full forward.)
    """
    raw_motors = list(dict.fromkeys(raw_motors))
    if not raw_motors:
        return
    neutral = 50.0
    for raw in raw_motors:
        try:
            _hold(bridge, raw, neutral, 0.0, rate_hz, clock, sleep, keepalive=keepalive)
        except Exception:  # noqa: BLE001 - best effort during cleanup
            pass
    extra = max(0, int(rounds) - 1)
    interval = max(1.0 / max(MIN_SAFE_RATE_HZ, float(rate_hz)), 0.02)
    for _ in range(extra):
        if keepalive is not None:
            try:
                keepalive()
            except Exception:  # noqa: BLE001
                pass
        for raw in raw_motors:
            try:
                bridge.send_command_int(**motor_test_command(raw, neutral))
            except Exception:  # noqa: BLE001
                pass
        sleep(min(interval, max(0.0, settle_s) or interval))


def run_motor_test(
    bridge: Any,
    plan: MotorTestPlan,
    *,
    force_arm: bool = False,
    disarm: bool = True,
    keepalive: Callable[[], None] | None = None,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
    out: Callable[[str], None] = print,
) -> int:
    """Arm, spin each selected motor, then stop and disarm.

    Returns ``0`` on success, ``2`` on error and ``130`` if interrupted.
    """
    log = get_logger("pilla.motor_test")
    tracker = _AckTracker()
    registered = False
    if hasattr(bridge, "add_handler"):
        bridge.add_handler(tracker)
        registered = True

    tested: list[int] = []
    try:
        # Drop any stale teleop/mission RC overrides before we take over.
        try:
            bridge.clear_rc_override()
        except Exception:  # noqa: BLE001
            pass

        state = bridge.get_state()
        mode = str(getattr(state, "mode", "") or "").upper()
        if mode in AUTONOMOUS_MODES:
            if state.armed:
                out(
                    f"ERROR: vehicle is armed in {mode}. Disarm before a motor test."
                )
                return 2
            out(f"Switching mode {mode} -> MANUAL for the bench motor test.")
            bridge.set_mode("MANUAL")
            sleep(1.0)

        if not state.armed:
            out("Arming vehicle for motor test...")
            bridge.arm(force=force_arm)
            deadline = clock() + 5.0
            while clock() < deadline:
                if keepalive is not None:
                    try:
                        keepalive()
                    except Exception:  # noqa: BLE001
                        pass
                if bridge.get_state().armed:
                    break
                sleep(0.2)
            state = bridge.get_state()
            if not state.armed:
                out(
                    "ERROR: vehicle did not arm. Check the battery / arming checks, "
                    "or retry with --force-arm (props off!)."
                )
                for text in tracker.recent_texts():
                    out(f"  autopilot: {text}")
                return 2
            out("Armed. Starting motor test.")
        else:
            out("Vehicle is already armed. Starting motor test.")

        total = len(plan.motors)
        for index, motor in enumerate(plan.motors, start=1):
            raw = plan.raw_index(motor)
            out(
                f"[{index}/{total}] motor {motor} (raw output {raw}) "
                f"at {plan.throttle_pct:g}% power "
                f"(ArduSub {plan.ardusub_throttle_pct:g}%, 50=stop) for {plan.duration_s:g}s"
            )
            tested.append(raw)
            _hold(bridge, raw, plan.ardusub_throttle_pct, plan.duration_s, plan.rate_hz, clock, sleep, keepalive=keepalive)

            if not bridge.get_state().armed:
                out("ERROR: vehicle disarmed during motor test (failsafe or safety check).")
                for text in tracker.recent_texts():
                    out(f"  autopilot: {text}")
                out("Hint: wait ~10 s after a failed motor test before retrying.")
                return 2

            failure = tracker.failure
            if failure is not None:
                out(f"ERROR: autopilot rejected the motor test (MAV_RESULT={failure}).")
                for text in tracker.recent_texts():
                    out(f"  autopilot: {text}")
                return 2

            # Stop this motor before moving to the next one.
            # ArduSub motor-test 50% is neutral/stop (not 0%).
            _hold(bridge, raw, 50.0, plan.settle_s, plan.rate_hz, clock, sleep, keepalive=keepalive)

        # Give every tested output a clean zero before disarming.
        _stop_motors(bridge, tested, plan.rate_hz, plan.settle_s, clock, sleep, keepalive=keepalive)
        out("Motor test complete.")
        return 0
    except KeyboardInterrupt:
        out("Interrupted by user - stopping motors.")
        return 130
    except Exception as exc:  # noqa: BLE001
        log.error("Motor test failed: %s", exc)
        out(f"ERROR: motor test failed: {exc}")
        return 2
    finally:
        _stop_motors(bridge, tested, plan.rate_hz, plan.settle_s, clock, sleep)
        if disarm:
            try:
                bridge.disarm(force=False)
                out("Disarmed.")
            except Exception as exc:  # noqa: BLE001
                log.warning("Final disarm failed: %s", exc)
                out(f"WARNING: final disarm failed: {exc}")
        try:
            bridge.clear_rc_override()
        except Exception:  # noqa: BLE001
            pass
        if registered:
            bridge.remove_handler(tracker)
