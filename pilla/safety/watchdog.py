from __future__ import annotations

import threading
import time
from typing import Callable

from pilla.core.log import get_logger


class CommandWatchdog:
    """Triggers safe action when command/heartbeat freshness expires."""

    def __init__(self, timeout_s: float, on_timeout: Callable[[], None], name: str = "watchdog"):
        self.timeout_s = float(timeout_s)
        self.on_timeout = on_timeout
        self.log = get_logger(f"pilla.{name}")
        self._last = time.time()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._tripped = False
        self._lock = threading.Lock()

    def kick(self) -> None:
        with self._lock:
            self._last = time.time()
            self._tripped = False

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="pilla-watchdog")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)

    def _loop(self) -> None:
        while not self._stop.is_set():
            time.sleep(0.05)
            with self._lock:
                age = time.time() - self._last
                tripped = self._tripped
            if age > self.timeout_s and not tripped:
                with self._lock:
                    self._tripped = True
                self.log.warning("Watchdog timeout (%.2fs) -> safe action", age)
                try:
                    self.on_timeout()
                except Exception as e:  # noqa: BLE001
                    self.log.error("Watchdog safe action failed: %s", e)
