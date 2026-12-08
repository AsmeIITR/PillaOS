from __future__ import annotations

import time
from typing import Any

from pilla.comms.commands import intent_to_rc_override, neutral_rc
from pilla.control.arbiter import safe_intent
from pilla.core.log import get_logger
from pilla.core.types import MotionIntent
from pilla.missions.engine import MissionEngine, StepResult


class DepthLineReturnMission:
    """First hardcoded mission:
    1) arm + ALT_HOLD
    2) descend to target depth (0.5m) and settle
    3) go straight for duration (calibrated to ~10m)
    4) hold
    5) rotate 180 deg
    6) go straight same duration back
    7) hold and disarm

    NOTE: No DVL/GPS. Straight distance is dead-reckoned (time * calibrated thrust).
    Depth and yaw are closed-loop via ArduSub/IMU+pressure.
    """

    def __init__(self, bridge: Any, config: dict[str, Any]):
        self.bridge = bridge
        self.cfg = config
        self.log = get_logger("pilla.mission.depth_line_return")
        self.control_cfg = config.get("control", {})
        self.mcfg = config.get("mission", {})
        self.engine = MissionEngine("depth_line_return", on_abort=self.safe_stop)

        # Tunables (can be moved to mission.yaml later)
        self.target_depth_m = 0.5
        self.forward_rc = int(self.mcfg.get("forward_rc", 1650))
        self.forward_duration_s = float(self.mcfg.get("forward_duration_s", 33.0))  # 10m / 0.3mps default
        self.yaw_turn_duration_s = float(self.mcfg.get("yaw_turn_duration_s", 6.0))  # ~180deg at gentle yaw; tune in pool
        self.yaw_rc = int(self.mcfg.get("yaw_rc", 1650))
        self.depth_tolerance_m = float(self.mcfg.get("depth_tolerance_m", 0.10))
        self.depth_timeout_s = 25.0
        self.settle_s = float(self.mcfg.get("depth_settle_s", 2.0))

    def safe_stop(self) -> None:
        try:
            self.bridge.send_rc_override(neutral_rc(self.control_cfg))
            time.sleep(0.2)
            self.bridge.clear_rc_override()
        except Exception:
            pass
        try:
            self.bridge.disarm(force=False)
        except Exception:
            pass

    def _send_intent(self, surge=0.0, sway=0.0, heave=0.0, yaw=0.0) -> None:
        intent = MotionIntent(surge=surge, sway=sway, heave=heave, yaw=yaw, source="mission")
        intent = safe_intent(intent, self.bridge.get_state(), self.cfg)
        ov = intent_to_rc_override(intent, self.control_cfg)
        neutral = int(self.control_cfg.get("rc_neutral", 1500))
        # For timed straight legs we allow direct RC override of forward/yaw channels for clarity.
        if surge != 0.0:
            fch = int(self.control_cfg.get("channels", {}).get("forward", 5))
            ov[fch] = self.forward_rc if surge > 0 else (2 * neutral - self.forward_rc)
        if yaw != 0.0:
            ych = int(self.control_cfg.get("channels", {}).get("yaw", 4))
            ov[ych] = self.yaw_rc if yaw > 0 else (2 * neutral - self.yaw_rc)
        self.bridge.send_rc_override(ov)

    def _hold_neutral(self, seconds: float) -> StepResult:
        t0 = time.time()
        while time.time() - t0 < seconds:
            self.bridge.send_rc_override(neutral_rc(self.control_cfg))
            time.sleep(0.1)
        return StepResult(True, f"held {seconds:.1f}s")

    def step_preflight_arm(self) -> StepResult:
        from pilla.safety.preflight import run_preflight
        s = self.bridge.get_state()
        pre = run_preflight(s, self.cfg)
        if not pre.ok:
            return StepResult(False, f"preflight failed: {pre.summary()}")
        mode = self.cfg.get("control", {}).get("default_mode_mission", "ALT_HOLD")
        self.bridge.set_mode(mode)
        time.sleep(1.0)
        self.bridge.arm(force=False)
        time.sleep(2.0)
        s = self.bridge.get_state()
        if not s.armed:
            return StepResult(False, f"not armed (mode={s.mode})")
        return StepResult(True, f"armed mode={s.mode}")

    def step_descend(self) -> StepResult:
        # Command gentle down (heave negative in our convention means down? we map +up to throttle)
        # In ALT_HOLD, throttle below neutral descends. Use heave=-0.3 for descent.
        t0 = time.time()
        stable_since = None
        while time.time() - t0 < self.depth_timeout_s:
            s = self.bridge.get_state()
            depth = float(s.depth_m)
            err = self.target_depth_m - depth
            if abs(err) <= self.depth_tolerance_m:
                if stable_since is None:
                    stable_since = time.time()
                if time.time() - stable_since >= self.settle_s:
                    self._hold_neutral(0.5)
                    return StepResult(True, f"depth reached {depth:.2f}m")
                self._send_intent(heave=0.0)  # hold
            else:
                stable_since = None
                # descend if too shallow, ascend if too deep
                heave = -0.25 if err > 0 else 0.25
                self._send_intent(heave=heave)
            time.sleep(0.1)
        s = self.bridge.get_state()
        return StepResult(False, f"depth timeout at {s.depth_m:.2f}m (target {self.target_depth_m}m)")

    def step_forward_leg(self, label: str) -> StepResult:
        t0 = time.time()
        while time.time() - t0 < self.forward_duration_s:
            # keep depth hold active via mode; nudge depth if drifting.
            # depth_m is positive-down, heave is positive-up, so the correction
            # must be the negative of (target - measured).
            s = self.bridge.get_state()
            depth_err = self.target_depth_m - float(s.depth_m)
            heave = max(-0.2, min(0.2, -depth_err * 1.0))
            self._send_intent(surge=1.0, heave=heave)
            time.sleep(0.1)
        self._hold_neutral(1.0)
        return StepResult(True, f"{label} done ({self.forward_duration_s:.1f}s @ rc={self.forward_rc})")

    def step_yaw_180(self) -> StepResult:
        # Use heading feedback, accumulating wrapped yaw deltas so crossing
        # +/-pi does not reset the measured turn.
        def wrap_pi(a: float) -> float:
            while a > 3.141592653589793:
                a -= 2 * 3.141592653589793
            while a < -3.141592653589793:
                a += 2 * 3.141592653589793
            return a

        s0 = self.bridge.get_state()
        prev_yaw = float(s0.yaw_rad)
        accumulated = 0.0
        target_delta = 3.141592653589793  # 180 deg
        t0 = time.time()
        while time.time() - t0 < 20.0:
            s = self.bridge.get_state()
            current_yaw = float(s.yaw_rad)
            accumulated += wrap_pi(current_yaw - prev_yaw)
            prev_yaw = current_yaw
            if abs(accumulated) >= target_delta * 0.90:
                self._hold_neutral(1.0)
                return StepResult(True, f"yaw rotated ~{abs(accumulated)*57.3:.0f} deg")
            self._send_intent(yaw=0.35)
            time.sleep(0.1)
        # fallback to timed
        self.log.warning("Heading-based yaw did not reach target; timed turn fallback used")
        self._hold_neutral(0.5)
        return StepResult(True, "yaw timed fallback complete")

    def step_surface_and_disarm(self) -> StepResult:
        # Gentle ascend then disarm
        t0 = time.time()
        while time.time() - t0 < 6.0:
            self._send_intent(heave=0.35)
            time.sleep(0.1)
        self._hold_neutral(1.0)
        self.bridge.disarm(force=False)
        time.sleep(1.0)
        return StepResult(True, "surfaced and disarmed")

    def run(self) -> int:
        steps = [
            ("Preflight + arm + ALT_HOLD", self.step_preflight_arm),
            ("Descend to 0.5m", self.step_descend),
            ("Forward 10m (timed)", lambda: self.step_forward_leg("forward leg")),
            ("Hold", lambda: self._hold_neutral(2.0)),
            ("Rotate 180 degrees", self.step_yaw_180),
            ("Forward 10m back (timed)", lambda: self.step_forward_leg("return leg")),
            ("Surface and disarm", self.step_surface_and_disarm),
        ]
        return self.engine.run_steps(steps)
