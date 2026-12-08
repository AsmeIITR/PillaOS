from __future__ import annotations

import time
from typing import Any

from pilla.comms.commands import intent_to_rc_override, neutral_rc
from pilla.control.arbiter import safe_intent
from pilla.core.log import get_logger
from pilla.core.types import MotionIntent
from pilla.missions.engine import MissionEngine, StepResult
from pilla.safety.preflight import run_preflight
from pilla.perception.camera import Camera
from pilla.perception.detector import Detector
from pilla.perception.gate_detector import pick_gate_detection
from pilla.perception.visual_servo import VisualServo


class GatePassMission:
    """Vision-based gate mission (pool).

    Requires: trained model available in config/camera.yaml detector.model_path.
    Behavior: hold depth/mode -> search/align/approach/pass-through using visual servo.
    No DVL: horizontal control is relative to gate only.
    """

    def __init__(self, bridge: Any, vehicle_config: dict[str, Any], camera_config: dict[str, Any]):
        self.bridge = bridge
        self.vcfg = vehicle_config
        self.ccfg = camera_config
        self.log = get_logger("pilla.mission.gate_pass")
        self.engine = MissionEngine("gate_pass", on_abort=self.safe_stop)
        self.control_cfg = vehicle_config.get("control", {})

    def safe_stop(self) -> None:
        try:
            self.bridge.send_rc_override(neutral_rc(self.control_cfg))
            time.sleep(0.1)
            self.bridge.clear_rc_override()
        except Exception:
            pass
        # Never leave the vehicle armed and coasting after a mission/abort.
        try:
            self.bridge.disarm(force=False)
        except Exception:
            pass

    def run(self) -> int:
        detector = Detector(self.ccfg.get("detector", {}))
        if not detector.available:
            self.log.error("No detector model available. Train/export model first.")
            return 2

        cam = Camera(self.ccfg.get("camera", {}))
        servo = VisualServo()
        timeout_s = float(self.vcfg.get("mission", {}).get("gate_timeout_s", 120.0))

        def step() -> StepResult:
            pre = run_preflight(self.bridge.get_state(), self.vcfg)
            if not pre.ok:
                return StepResult(False, f"preflight failed: {pre.summary()}")
            self.bridge.set_mode(self.vcfg.get("control", {}).get("default_mode_mission", "ALT_HOLD"))
            time.sleep(1.0)
            self.bridge.arm(force=False)
            time.sleep(2.0)
            s = self.bridge.get_state()
            if not s.armed:
                return StepResult(False, f"not armed (mode={s.mode})")

            cam.open()
            t0 = time.time()
            pass_started = None
            try:
                while time.time() - t0 < timeout_s:
                    frame = cam.read()
                    if frame is None:
                        time.sleep(0.02)
                        continue
                    h, w = frame.shape[:2]
                    detections = detector.detect(frame)
                    target = pick_gate_detection(detections, w, h, label="gate")
                    phase, intent = servo.update(target)

                    # Safety: keep heave gentle, never surge hard when lost
                    if phase == "LOST" and (time.time() - t0) > 30:
                        self.safe_stop()
                        return StepResult(False, "gate not found")

                    intent = safe_intent(intent, self.bridge.get_state(), self.vcfg)
                    self.bridge.send_rc_override(intent_to_rc_override(intent, self.control_cfg))
                    self.log.info("phase=%s found=%s conf=%.2f area=%.3f ex=%.2f ey=%.2f", phase, target.found, target.confidence, target.area_norm, target.cx_norm, target.cy_norm)

                    if phase == "PASS_THROUGH":
                        if pass_started is None:
                            pass_started = time.time()
                        if time.time() - pass_started > 4.0:
                            self.bridge.send_rc_override(neutral_rc(self.control_cfg))
                            return StepResult(True, "passed gate (timed commit)")
                    else:
                        pass_started = None

                    time.sleep(0.1)
            finally:
                cam.close()
                detector.close()
                self.safe_stop()
            return StepResult(False, "gate mission timeout")

        return self.engine.run_steps([("Gate search/align/pass", step)])
