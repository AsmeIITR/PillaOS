from __future__ import annotations

from dataclasses import dataclass, field

from pilla.core.types import VehicleState


@dataclass
class PreflightResult:
    ok: bool
    checks: list[dict] = field(default_factory=list)

    def summary(self) -> str:
        bad = [c for c in self.checks if not c["ok"]]
        return "ok" if not bad else f"{len(bad)} failed: " + ", ".join(c["name"] for c in bad)


def run_preflight(state: VehicleState, config: dict, *, require_disarmed: bool = False) -> PreflightResult:
    checks = []
    safety = config.get("safety", {})

    def add(name: str, ok: bool, detail: str = ""):
        checks.append({"name": name, "ok": bool(ok), "detail": detail})

    hb_timeout = float(safety.get("heartbeat_timeout_s", config.get("mavlink", {}).get("heartbeat_timeout_s", 3.0)))
    add("heartbeat", state.age_s() < hb_timeout, f"age={state.age_s():.2f}s")
    add("connected", state.connected, f"connected={state.connected}")
    add("mode_known", state.mode not in ("", "UNKNOWN"), state.mode)
    add("pressure", state.pressure_mbar > 100, f"{state.pressure_mbar:.2f} mbar")
    add("depth_sane", state.depth_m > float(safety.get("depth_min_m", -5.0)) and state.depth_m < float(safety.get("depth_max_m", 100.0)), f"{state.depth_m:.2f} m")

    batt_min = float(safety.get("battery_min_v", 0.0))
    require_battery = bool(safety.get("require_battery", True))
    if state.battery_v < 2.0:
        # Implausible reading: no battery monitor / USB-only bench power.
        if require_battery:
            add("battery", False, f"{state.battery_v:.2f}V (no valid battery reading; check BATT_* / power) ")
        else:
            add("battery", True, f"{state.battery_v:.2f}V (invalid reading ignored: require_battery=false)")
    elif batt_min > 0:
        add("battery", state.battery_v >= batt_min, f"{state.battery_v:.2f}V >= {batt_min:.2f}V")
    else:
        add("battery_present", state.battery_v > 0, f"{state.battery_v:.2f}V")

    if require_disarmed:
        add("disarmed", not state.armed, f"armed={state.armed}")

    # GPS not required for pool/no-DVL missions, but report.
    add("gps_not_required", True, f"fix={state.gps_fix} sats={state.sats} (not required)")

    ok = all(c["ok"] for c in checks if c["name"] != "gps_not_required")
    return PreflightResult(ok=ok, checks=checks)
