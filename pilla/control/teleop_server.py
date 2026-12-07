from __future__ import annotations

import json
import socket
import threading
import time
from typing import Any

from pilla.comms.commands import intent_to_rc_override
from pilla.core.log import get_logger
from pilla.core.types import MotionIntent


class TeleopServer:
    """Receives MotionIntent JSON packets over UDP from laptop gamepad client.

    Packet format (JSON dict): {"surge":..,"sway":..,"heave":..,"yaw":..,"roll":..,"pitch":..,
                                "buttons": {"arm":bool,...}, "seq":int, "stamp":float}
    """

    def __init__(self, host: str = "0.0.0.0", port: int = 14555, client_timeout_s: float = 0.5):
        self.host = host
        self.port = int(port)
        self.client_timeout_s = float(client_timeout_s)
        self.log = get_logger("pilla.teleop_server")
        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._last_intent = MotionIntent(source="network")
        self._last_packet_t = 0.0
        self._last_buttons: dict[str, Any] = {}
        self._last_seq = -1

    def start(self) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self.port))
        self._sock.settimeout(0.2)
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="teleop-udp")
        self._thread.start()
        self.log.info("Teleop server listening on %s:%s", self.host, self.port)

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._sock:
            try:
                self._sock.close()
            except Exception:
                pass

    def _loop(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                data, addr = self._sock.recvfrom(4096)
            except socket.timeout:
                continue
            except Exception as e:
                if not self._stop.is_set():
                    self.log.warning("recv error: %s", e)
                continue
            try:
                payload = json.loads(data.decode("utf-8"))
            except Exception:
                continue
            intent = MotionIntent(
                surge=float(payload.get("surge", 0.0)),
                sway=float(payload.get("sway", 0.0)),
                heave=float(payload.get("heave", 0.0)),
                yaw=float(payload.get("yaw", 0.0)),
                roll=float(payload.get("roll", 0.0)),
                pitch=float(payload.get("pitch", 0.0)),
                source=f"network:{addr[0]}",
            ).clamp()
            with self._lock:
                self._last_intent = intent
                self._last_packet_t = time.time()
                self._last_buttons = dict(payload.get("buttons") or {})
                self._last_seq = int(payload.get("seq", self._last_seq))

    def get_intent(self) -> MotionIntent:
        with self._lock:
            age = time.time() - self._last_packet_t if self._last_packet_t else float("inf")
            if age > self.client_timeout_s:
                return MotionIntent(source="network-timeout")
            return MotionIntent(**self._last_intent.to_dict())

    def get_buttons(self) -> dict[str, Any]:
        with self._lock:
            age = time.time() - self._last_packet_t if self._last_packet_t else float("inf")
            if age > self.client_timeout_s:
                return {}
            return dict(self._last_buttons)

    def status(self) -> dict[str, Any]:
        with self._lock:
            age = time.time() - self._last_packet_t if self._last_packet_t else None
            return {"last_packet_age_s": age, "seq": self._last_seq, "active": age is not None and age <= self.client_timeout_s}
