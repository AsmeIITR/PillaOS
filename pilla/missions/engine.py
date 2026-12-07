from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable

from pilla.core.log import get_logger


@dataclass
class StepResult:
    ok: bool
    detail: str = ""


class MissionEngine:
    """Tiny sequential mission runner with timeouts and safe abort."""

    def __init__(self, name: str, on_abort: Callable[[], None] | None = None):
        self.name = name
        self.on_abort = on_abort
        self.log = get_logger(f"pilla.mission.{name}")

    def run_steps(self, steps: list[tuple[str, Callable[[], StepResult]]]) -> int:
        self.log.info("Mission '%s' starting (%d steps)", self.name, len(steps))
        for i, (name, fn) in enumerate(steps, 1):
            self.log.info("[%d/%d] %s", i, len(steps), name)
            try:
                res = fn()
            except Exception as e:  # noqa: BLE001
                self.log.error("Step '%s' raised: %s", name, e)
                self._abort()
                return 1
            if not res.ok:
                self.log.error("Step '%s' failed: %s", name, res.detail)
                self._abort()
                return 1
            self.log.info("Step '%s' OK: %s", name, res.detail)
        self.log.info("Mission '%s' completed", self.name)
        return 0

    def _abort(self) -> None:
        self.log.warning("Mission '%s' aborting -> safe stop", self.name)
        if self.on_abort:
            try:
                self.on_abort()
            except Exception as e:  # noqa: BLE001
                self.log.error("Abort handler failed: %s", e)

    @staticmethod
    def wait(seconds: float, poll: Callable[[], bool] | None = None, poll_dt: float = 0.1) -> StepResult:
        t0 = time.time()
        while time.time() - t0 < seconds:
            if poll and not poll():
                return StepResult(False, "poll condition failed")
            time.sleep(poll_dt)
        return StepResult(True, f"waited {seconds:.1f}s")
