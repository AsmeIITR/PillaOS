from __future__ import annotations

import signal
import time

from pilla.comms.commands import intent_to_rc_override, neutral_rc
from pilla.control.arbiter import safe_intent
from pilla.control.teleop_server import TeleopServer
from pilla.core.log import get_logger
from pilla.core.types import MotionIntent
from pilla.safety.watchdog import CommandWatchdog


class TeleopRuntime:
    """Runs on Jetson: receives LAN gamepad intents and sends RC override to Pixhawk."""

    def __init__(self, bridge, vehicle_cfg: dict, teleop_cfg: dict):
        self.bridge = bridge
        self.vcfg = vehicle_cfg
        self.tcfg = teleop_cfg
        self.log = get_logger("pilla.teleop_runtime")
        scfg = teleop_cfg.get("server", {})
        self.server = TeleopServer(
            host=scfg.get("host", "0.0.0.0"),
            port=int(scfg.get("port", 14555)),
            client_timeout_s=float(scfg.get("client_timeout_s", 0.5)),
        )
        self._running = False

    def run(self) -> int:
        self.server.start()
        self._running = True

        def on_sig(_s, _f):
            self._running = False

        signal.signal(signal.SIGINT, on_sig)
        signal.signal(signal.SIGTERM, on_sig)

        control_cfg = self.vcfg.get("control", {})
        last_btn = {}

        def safe_neutral():
            try:
                self.bridge.send_rc_override(neutral_rc(control_cfg))
            except Exception:
                pass

        watchdog = CommandWatchdog(timeout_s=float(self.vcfg.get("safety", {}).get("command_timeout_s", 0.4)), on_timeout=safe_neutral, name="teleop_runtime_watchdog")
        watchdog.start()

        self.log.info("Teleop runtime active. Waiting for laptop client on UDP %s:%s ...", self.server.host, self.server.port)
        try:
            while self._running:
                intent = self.server.get_intent()
                buttons = self.server.get_buttons()
                self._handle_buttons(buttons, last_btn)
                last_btn = buttons

                st = self.server.status()
                if not st.get("active"):
                    intent = MotionIntent(source="no-client")

                # Shared safety path: axis limits + depth window clamp.
                intent = safe_intent(intent, self.bridge.get_state(), self.vcfg)
                ov = intent_to_rc_override(intent, control_cfg)
                self.bridge.send_rc_override(ov)
                watchdog.kick()
                time.sleep(0.05)  # 20 Hz
            return 0
        finally:
            try:
                self.bridge.send_rc_override(neutral_rc(control_cfg))
                time.sleep(0.1)
                self.bridge.clear_rc_override()
            except Exception:
                pass
            watchdog.stop()
            self.server.stop()
            self.log.info("Teleop runtime stopped")

    def _handle_buttons(self, buttons: dict, last: dict) -> None:
        # edge-triggered actions
        def pressed(name: str) -> bool:
            return bool(buttons.get(name)) and not bool(last.get(name))

        try:
            if pressed("arm"):
                self.log.info("Button: arm")
                self.bridge.arm(force=False)
            if pressed("disarm"):
                self.log.info("Button: disarm")
                self.bridge.disarm(force=False)
            if pressed("mode_depth_hold"):
                self.log.info("Button: mode ALT_HOLD")
                self.bridge.set_mode("ALT_HOLD")
            if pressed("mode_manual"):
                self.log.info("Button: mode MANUAL")
                self.bridge.set_mode("MANUAL")
            if pressed("estop"):
                self.log.warning("Button: E-STOP")
                self.bridge.send_rc_override(neutral_rc(self.vcfg.get("control", {})))
                self.bridge.disarm(force=True)
        except Exception as e:
            self.log.error("Button action failed: %s", e)
