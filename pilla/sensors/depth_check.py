"""Detect whether ArduSub has an external water depth sensor.

ArduSub considers a depth sensor present only when a barometer reporting
``AP_Baro::BARO_TYPE_WATER`` is detected at boot. It then sets that barometer
as primary and ``depth_sensor_present = true`` (see ArduSub ``system.cpp``).

There is no standard MAVLink flag for that bit, so this module infers it from:

* ``BARO_PRIMARY`` - 0-based index of the barometer ArduSub selected.
* ``BARO1/2/3_DEVID`` - non-zero means that barometer instance was detected.
* ``SCALED_PRESSURE`` / ``SCALED_PRESSURE2`` / ``SCALED_PRESSURE3`` - which
  barometer instances are actually publishing.

If ``BARO_PRIMARY`` is not 0, ArduSub selected an external barometer as the
depth source. If it is 0 but BARO2/BARO3 exist, an external barometer is wired
up but was not classified as a water depth sensor.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Iterable

DEPTH_PARAM_NAMES = [
    "BARO_PRIMARY",
    "BARO_EXT_BUS",
    "BARO_PROBE_EXT",
    "BARO1_DEVID",
    "BARO2_DEVID",
    "BARO3_DEVID",
    "SURFACE_DEPTH",
    "FS_PRESS_ENABLE",
    "FS_PRESS_MAX",
]

_PRESSURE_MSG_IDS = {
    "SCALED_PRESSURE": 0,
    "SCALED_PRESSURE2": 1,
    "SCALED_PRESSURE3": 2,
}


def _num(value: Any, default: float | None = 0.0) -> float | None:
    if value is None:
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def evaluate_depth_sensor(
    params: dict[str, Any],
    observed_pressure_indices: Iterable[int] = (),
) -> dict[str, Any]:
    """Decide whether an external water depth sensor is present.

    ``params`` maps ArduSub parameter names to values (missing -> ``None``).
    ``observed_pressure_indices`` contains 0 for SCALED_PRESSURE, 1 for
    SCALED_PRESSURE2 and 2 for SCALED_PRESSURE3.
    """
    raw_primary = params.get("BARO_PRIMARY")
    primary: int | None = None
    if raw_primary is not None:
        try:
            primary = int(round(float(raw_primary)))
        except (TypeError, ValueError):
            primary = None

    devids: list[float | None] = []
    for name in ("BARO1_DEVID", "BARO2_DEVID", "BARO3_DEVID"):
        devids.append(_num(params.get(name), None))

    external_devids = [
        (i + 1, devids[i])
        for i in range(1, 3)
        if devids[i] not in (None, 0.0)
    ]
    observed = sorted({int(i) for i in observed_pressure_indices})
    external_observed = [i for i in observed if i >= 1]
    hardware_seen = bool(external_devids) or bool(external_observed)

    missing = [name for name in DEPTH_PARAM_NAMES if name not in params]

    result: dict[str, Any] = {
        "primary": primary,
        "devids": devids,
        "external_devids": external_devids,
        "observed_pressure_indices": observed,
        "external_hardware_seen": hardware_seen,
        "missing_params": missing,
    }

    if primary is None:
        result.update(
            present=None,
            verdict="UNKNOWN",
            reason="BARO_PRIMARY could not be read, so the depth source is unknown.",
        )
    elif primary != 0:
        result.update(
            present=True,
            verdict="PRESENT",
            reason=(
                f"ArduSub selected barometer instance {primary + 1} "
                f"(BARO_PRIMARY={primary}) as primary; that is an external "
                "water pressure sensor."
            ),
        )
    elif hardware_seen:
        who = ", ".join(f"BARO{idx + 1}_DEVID={devid:g}" for idx, devid in external_devids)
        if external_observed:
            extra = "SCALED_PRESSURE " + "/".join(str(i + 1) for i in external_observed)
            who = f"{who}; " if who else ""
            who += extra
        result.update(
            present=None,
            verdict="UNCERTAIN",
            reason=(
                "An external barometer is detected "
                f"({who or 'extra pressure message'}) but ArduSub did not select "
                "it as primary (BARO_PRIMARY=0). It may not be classified as a "
                "water sensor, or the wiring/type is wrong."
            ),
        )
    else:
        result.update(
            present=False,
            verdict="NOT DETECTED",
            reason=(
                "Only the onboard barometer was found; no external depth "
                "(water) sensor is present."
            ),
        )
    return result


class _Sampler:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.pressure_indices: set[int] = set()
        self.depth_samples: list[float] = []
        self.texts: list[str] = []

    def __call__(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype in _PRESSURE_MSG_IDS:
            with self._lock:
                self.pressure_indices.add(_PRESSURE_MSG_IDS[mtype])
        elif mtype == "GLOBAL_POSITION_INT":
            # ArduSub: relative_alt is up-positive millimetres, depth is negative.
            depth = -float(msg.relative_alt) / 1000.0
            with self._lock:
                self.depth_samples.append(depth)
                self.depth_samples = self.depth_samples[-20:]
        elif mtype == "STATUSTEXT":
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("utf-8", errors="ignore")
            text = str(text)
            low = text.lower()
            if any(k in low for k in ("depth", "baro", "pressure", "sensor")):
                with self._lock:
                    self.texts.append(text)
                    self.texts = self.texts[-10:]

    def snapshot(self) -> tuple[set[int], list[float], list[str]]:
        with self._lock:
            return set(self.pressure_indices), list(self.depth_samples), list(self.texts)


def check_depth_sensor(
    bridge: Any,
    *,
    listen_s: float = 3.0,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> dict[str, Any]:
    """Read baro parameters and listen for pressure messages."""
    sampler = _Sampler()
    registered = False
    if hasattr(bridge, "add_handler"):
        bridge.add_handler(sampler)
        registered = True

    try:
        # Ask for the extra baro messages explicitly; they are not always in
        # MAV_DATA_STREAM_ALL. 200 ms == 5 Hz.
        for msg_id in (29, 137, 138):
            try:
                bridge.set_message_interval(msg_id, 200_000)
            except Exception:  # noqa: BLE001 - older firmware may not support it
                pass

        params: dict[str, Any] = {}
        for name in DEPTH_PARAM_NAMES:
            try:
                params[name] = bridge.fetch_param(name, timeout=2.0)
            except Exception:  # noqa: BLE001
                params[name] = None

        deadline = clock() + max(0.0, float(listen_s))
        while clock() < deadline:
            sleep(min(0.2, max(0.0, deadline - clock())))

        observed, depth_samples, texts = sampler.snapshot()
        result = evaluate_depth_sensor(params, observed)
        state = bridge.get_state()
        result.update(
            params=params,
            state={
                "depth_m": state.depth_m,
                "pressure_mbar": state.pressure_mbar,
                "temperature_c": state.temperature_c,
            },
            depth_samples=depth_samples,
            status_texts=texts,
        )
        return result
    finally:
        if registered:
            bridge.remove_handler(sampler)


def format_depth_report(result: dict[str, Any]) -> str:
    """Render a :func:`check_depth_sensor` result as human-readable text."""
    params = result.get("params", {})
    devids = result.get("devids", [None, None, None])
    observed = result.get("observed_pressure_indices", [])
    state = result.get("state", {})
    lines = ["Depth sensor check", "------------------"]

    def show(name: str) -> None:
        value = params.get(name)
        if value is None:
            lines.append(f"  {name:16s} = <no response>")
        else:
            lines.append(f"  {name:16s} = {value:g}")

    devid_names = {"BARO1_DEVID", "BARO2_DEVID", "BARO3_DEVID"}
    for name in DEPTH_PARAM_NAMES:
        if name not in devid_names:
            show(name)

    pressure_names = ("SCALED_PRESSURE", "SCALED_PRESSURE2", "SCALED_PRESSURE3")
    for i, devid in enumerate(devids, start=1):
        if devid is None:
            tag = "<no response>"
        elif devid == 0.0:
            tag = "not detected"
        else:
            tag = f"detected (devid={devid:g})"
        lines.append(f"  BARO{i}_DEVID      = {tag}")

    if observed:
        lines.append(
            "  pressure messages: "
            + ", ".join(pressure_names[i] for i in observed if 0 <= i < len(pressure_names))
        )
    else:
        lines.append("  pressure messages: none observed")

    if state:
        lines.append(
            "  reading          : "
            f"depth={state.get('depth_m', 0.0):.3f}m "
            f"pressure={state.get('pressure_mbar', 0.0):.2f}mbar "
            f"temp={state.get('temperature_c', 0.0):.2f}C"
        )

    for text in result.get("status_texts", []):
        lines.append(f"  statustext       : {text}")

    lines.append("")
    lines.append(f"Verdict: {result.get('verdict', 'UNKNOWN')} - {result.get('reason', '')}")
    return "\n".join(lines)
