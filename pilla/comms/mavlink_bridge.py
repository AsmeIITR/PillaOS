from __future__ import annotations

import threading
import time
from typing import Any, Callable

from pymavlink import mavutil

from pilla.core.log import get_logger
from pilla.core.types import VehicleState


class MAVLinkBridge:
    """Single-owner MAVLink connection to Pixhawk (ArduSub).

    Provides telemetry state, parameter access, and command helpers.
    """

    def __init__(self, config: dict[str, Any]):
        self.cfg = config
        self.log = get_logger("pilla.mav")
        self.master: mavutil.mavfile | None = None
        self.state = VehicleState()
        self._lock = threading.RLock()
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._params: dict[str, float] = {}
        self._param_total: int | None = None
        self._param_event = threading.Event()
        self._msg_handlers: list[Callable[[Any], None]] = []
        self._heartbeat_period_s = float(config.get("heartbeat_period_s", 1.0))
        # ArduSub mode mapping (name -> id)
        self._mode_map: dict[str, int] = {}
        self._mode_map_rev: dict[int, str] = {}

    # --- connection ---
    def connect(self) -> None:
        port = self.cfg.get("port")
        baud = int(self.cfg.get("baud", 115200))
        fallback = self.cfg.get("fallback_port")
        candidates = [p for p in [port, fallback] if p]
        last_err: Exception | None = None
        for p in candidates:
            try:
                self.log.info("Connecting MAVLink: %s baud=%s", p, baud)
                self.master = mavutil.mavlink_connection(p, baud=baud, source_system=int(self.cfg.get("source_system", 255)), source_component=int(self.cfg.get("source_component", 190)))
                hb = self._wait_autopilot_heartbeat(float(self.cfg.get("heartbeat_timeout_s", 5.0)))
                if hb is None:
                    raise TimeoutError(f"No ArduSub/autopilot heartbeat on {p}")
                # Lock onto the autopilot component, not the companion/camera
                # component that may also publish heartbeats on the same link.
                self.master.target_system = int(hb.get_srcSystem())
                self.master.target_component = int(hb.get_srcComponent())
                self._load_mode_map()
                self.state.connected = True
                self.state.last_heartbeat = time.time()
                self.state.system_status = int(getattr(hb, "system_status", 0))
                self.state.armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.state.mode = self._mode_name_from_hb(hb)
                self.log.info("Heartbeat: sys=%s comp=%s type=%s autopilot=%s mode=%s", self.master.target_system, self.master.target_component, hb.type, hb.autopilot, self.state.mode)
                return
            except Exception as e:  # noqa: BLE001
                last_err = e
                self.log.warning("Connect failed on %s: %s", p, e)
                if self.master:
                    try:
                        self.master.close()
                    except Exception:
                        pass
                self.master = None
        raise RuntimeError(f"Could not connect to Pixhawk. Last error: {last_err}")

    def _wait_autopilot_heartbeat(self, timeout_s: float) -> Any | None:
        """Wait for a heartbeat from ArduPilot/ArduSub, ignoring companion nodes."""
        if not self.master:
            return None
        deadline = time.time() + max(0.5, timeout_s)
        while time.time() < deadline:
            msg = self.master.recv_match(type="HEARTBEAT", blocking=True, timeout=min(0.5, max(0.1, deadline - time.time())))
            if msg is None:
                continue
            is_ardupilot = int(getattr(msg, "autopilot", -1)) == int(getattr(mavutil.mavlink, "MAV_AUTOPILOT_ARDUPILOTMEGA", 3))
            is_sub = int(getattr(msg, "type", -1)) == int(getattr(mavutil.mavlink, "MAV_TYPE_SUBMARINE", 12))
            if is_ardupilot or is_sub:
                return msg
            self.log.debug("Ignoring non-autopilot heartbeat from sys=%s comp=%s type=%s autopilot=%s", msg.get_srcSystem(), msg.get_srcComponent(), getattr(msg, "type", "?"), getattr(msg, "autopilot", "?"))
        return None

    def close(self) -> None:
        self.stop()
        if self.master:
            try:
                self.master.close()
            except Exception:
                pass
            self.master = None

    @property
    def target(self) -> tuple[int, int]:
        if not self.master:
            raise RuntimeError("Not connected")
        return self.master.target_system, self.master.target_component

    # --- mode helpers ---
    def _load_mode_map(self) -> None:
        if not self.master:
            return
        mapping = None
        if hasattr(mavutil, 'mode_mapping_sub'):
            mapping = mavutil.mode_mapping_sub
        if not mapping:
            try:
                mapping = mavutil.mode_mapping_byname(mavutil.mavlink.MAV_TYPE_SUBMARINE)
            except Exception:
                mapping = None
        if not mapping:
            mapping = {"STABILIZE": 0, "ACRO": 1, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "CIRCLE": 7, "SURFACE": 9, "POSHOLD": 16, "MANUAL": 19}

        name_to_id: dict[str, int] = {}
        id_to_name: dict[int, str] = {}
        for k, v in mapping.items():
            # handle both {name:id} and {id:name}
            if isinstance(k, str) and isinstance(v, (int, float)):
                name_to_id[k.upper()] = int(v)
                id_to_name[int(v)] = k.upper()
            elif isinstance(v, str) and isinstance(k, (int, float)):
                name_to_id[v.upper()] = int(k)
                id_to_name[int(k)] = v.upper()
            else:
                # try best-effort
                try:
                    name_to_id[str(k).upper()] = int(v)
                    id_to_name[int(v)] = str(k).upper()
                except Exception:
                    try:
                        name_to_id[str(v).upper()] = int(k)
                        id_to_name[int(k)] = str(v).upper()
                    except Exception:
                        continue
        self._mode_map = name_to_id
        self._mode_map_rev = id_to_name

    def mode_name_to_id(self, name: str) -> int:
        n = name.upper()
        if n not in self._mode_map:
            raise ValueError(f"Unknown mode '{name}'. Known: {sorted(self._mode_map)}")
        return self._mode_map[n]

    def _mode_name_from_hb(self, hb: Any) -> str:
        custom = int(getattr(hb, "custom_mode", -1))
        # mode map can be name->id or id->name depending on source
        for name, mid in self._mode_map.items():
            try:
                if int(mid) == custom:
                    return str(name).upper()
            except Exception:
                pass
        # try reverse
        rev = getattr(self, '_mode_map_rev', {})
        if custom in rev:
            return str(rev[custom]).upper()
        return f"CUSTOM_{custom}"

    # --- telemetry loop ---
    def start(self) -> None:
        if not self.master:
            raise RuntimeError("Not connected")
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self.request_streams()
        self._thread = threading.Thread(target=self._rx_loop, name="mav-rx", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def request_streams(self, rate_hz: int = 4) -> None:
        if not self.master:
            return
        ts, tc = self.target
        try:
            with self._send_lock:
                self.master.mav.request_data_stream_send(ts, tc, mavutil.mavlink.MAV_DATA_STREAM_ALL, rate_hz, 1)
        except Exception as e:
            self.log.debug("request_data_stream_send failed: %s", e)

    def add_handler(self, fn: Callable[[Any], None]) -> None:
        self._msg_handlers.append(fn)

    def remove_handler(self, fn: Callable[[Any], None]) -> None:
        try:
            self._msg_handlers.remove(fn)
        except ValueError:
            pass

    def _send_gcs_heartbeat(self) -> None:
        """Publish a GCS heartbeat so ArduSub GCS failsafe sees us as present."""
        if not self.master:
            return
        try:
            with self._send_lock:
                self.master.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
        except Exception as e:  # noqa: BLE001
            self.log.debug("GCS heartbeat send failed: %s", e)

    def _rx_loop(self) -> None:
        assert self.master is not None
        last_hb = 0.0
        while not self._stop.is_set():
            now = time.time()
            if now - last_hb >= self._heartbeat_period_s:
                self._send_gcs_heartbeat()
                last_hb = now
            try:
                msg = self.master.recv_match(blocking=True, timeout=0.5)
            except Exception as e:
                self.log.warning("recv error: %s", e)
                time.sleep(0.1)
                continue
            if msg is None:
                continue
            self._handle_msg(msg)
            for fn in list(self._msg_handlers):
                try:
                    fn(msg)
                except Exception:
                    pass

    def _handle_msg(self, msg: Any) -> None:
        t = msg.get_type()
        s = self.state
        with self._lock:
            if t == "HEARTBEAT":
                # Ignore companion/camera/GCS heartbeats. On this vehicle the
                # Cube also emits a non-autopilot heartbeat (component 0) which
                # otherwise overwrites mode/armed state and makes Pilla flicker
                # between MANUAL and STABILIZE.
                is_ardupilot = int(getattr(msg, "autopilot", -1)) == int(getattr(mavutil.mavlink, "MAV_AUTOPILOT_ARDUPILOTMEGA", 3))
                is_sub = int(getattr(msg, "type", -1)) == int(getattr(mavutil.mavlink, "MAV_TYPE_SUBMARINE", 12))
                if not (is_ardupilot or is_sub):
                    return
                s.connected = True
                s.last_heartbeat = time.time()
                s.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                s.mode = self._mode_name_from_hb(msg)
                s.system_status = int(msg.system_status)
            elif t == "ATTITUDE":
                s.roll_rad = float(msg.roll)
                s.pitch_rad = float(msg.pitch)
                s.yaw_rad = float(msg.yaw)
                s.rollspeed = float(msg.rollspeed)
                s.pitchspeed = float(msg.pitchspeed)
                s.yawspeed = float(msg.yawspeed)
                s.stamp = time.time()
            elif t == "VFR_HUD":
                s.groundspeed_mps = float(msg.groundspeed)
                s.climb_mps = float(msg.climb)
                s.alt_m = float(msg.alt)
                s.heading_deg = float(msg.heading)
            elif t == "GLOBAL_POSITION_INT":
                s.depth_m = -float(msg.relative_alt) / 1000.0  # ArduSub: relative_alt is up-positive mm
                s.lat = int(msg.lat)
                s.lon = int(msg.lon)
            elif t == "SYS_STATUS":
                if msg.voltage_battery != 65535:
                    s.battery_v = float(msg.voltage_battery) / 1000.0
                if msg.current_battery not in (-1, 32767):
                    s.battery_a = float(msg.current_battery) / 100.0
                if 0 <= msg.battery_remaining <= 100:
                    s.battery_remaining_pct = float(msg.battery_remaining)
            elif t == "BATTERY_STATUS":
                if msg.voltages and msg.voltages[0] not in (65535,):
                    s.battery_v = float(msg.voltages[0]) / 1000.0
            elif t == "SCALED_PRESSURE":
                s.pressure_mbar = float(msg.press_abs)
                # ArduSub temperature is centi-deg C
                s.temperature_c = float(msg.temperature) / 100.0
            elif t == "GPS_RAW_INT":
                s.gps_fix = int(msg.fix_type)
                s.sats = int(msg.satellites_visible)
            elif t == "PARAM_VALUE":
                name = msg.param_id
                if isinstance(name, bytes):
                    name = name.decode("utf-8", errors="ignore")
                name = name.rstrip("\x00")
                self._params[name] = float(msg.param_value)
                try:
                    self._param_total = int(msg.param_count)
                except Exception:
                    pass
                self._param_event.set()
            elif t == "STATUSTEXT":
                text = msg.text
                if isinstance(text, bytes):
                    text = text.decode("utf-8", errors="ignore")
                self.log.info("STATUSTEXT[%s]: %s", msg.severity, text)

    def get_state(self) -> VehicleState:
        with self._lock:
            # return a shallow copy
            return VehicleState(**self.state.to_dict())

    # --- commands ---
    def _send(self, fn_name: str, *args, **kwargs) -> None:
        if not self.master:
            raise RuntimeError("Not connected")
        fn = getattr(self.master.mav, fn_name)
        # MAVLink packets must not interleave on the serial link.
        with self._send_lock:
            fn(*args, **kwargs)

    def arm(self, force: bool = False) -> None:
        ts, tc = self.target
        p2 = 21196 if force else 0
        self.log.info("Arming (force=%s)", force)
        self._send(
            "command_long_send",
            ts, tc,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1, p2, 0, 0, 0, 0, 0,
        )

    def disarm(self, force: bool = False) -> None:
        ts, tc = self.target
        p2 = 21196 if force else 0
        self.log.info("Disarming (force=%s)", force)
        self._send(
            "command_long_send",
            ts, tc,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0, p2, 0, 0, 0, 0, 0,
        )

    def set_mode(self, mode: str) -> None:
        if not self.master:
            raise RuntimeError("Not connected")
        mode_id = self.mode_name_to_id(mode)
        self.log.info("Setting mode %s (%s)", mode, mode_id)
        with self._send_lock:
            self.master.set_mode(mode_id)

    def send_rc_override(self, channels: dict[int, int]) -> None:
        # channels: 1-based channel -> pwm (1100-1900), 0 to release
        ts, tc = self.target
        # MAVLink RC_CHANNELS_OVERRIDE takes chan1..chan8 raw
        vals = [65535] * 8  # UINT16_MAX = ignore
        for ch, pwm in channels.items():
            if 1 <= ch <= 8:
                vals[ch - 1] = int(max(0, min(65535, pwm)))
        self._send(
            "rc_channels_override_send",
            ts, tc,
            vals[0], vals[1], vals[2], vals[3], vals[4], vals[5], vals[6], vals[7],
        )

    def clear_rc_override(self) -> None:
        # release channels (0 = release for override semantics on ArduSub)
        ts, tc = self.target
        self._send("rc_channels_override_send", ts, tc, 0, 0, 0, 0, 0, 0, 0, 0)

    def send_manual_control(self, x: float, y: float, z: float, r: float, buttons: int = 0) -> None:
        # MANUAL_CONTROL: x pitch forward(-1000..1000), y roll, z thrust(0..1000), r yaw
        ts, _tc = self.target
        self._send(
            "manual_control_send",
            ts,
            int(max(-1000, min(1000, x))),
            int(max(-1000, min(1000, y))),
            int(max(0, min(1000, z))),
            int(max(-1000, min(1000, r))),
            int(buttons),
        )

    def set_servo(self, servo_num: int, pwm: int) -> None:
        ts, tc = self.target
        self._send(
            "command_long_send",
            ts, tc,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
            0,
            float(servo_num), float(pwm), 0, 0, 0, 0, 0,
        )

    def send_command_long(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
        param3: float = 0.0,
        param4: float = 0.0,
        param5: float = 0.0,
        param6: float = 0.0,
        param7: float = 0.0,
        confirmation: int = 0,
    ) -> None:
        """Send a MAV_CMD via COMMAND_LONG."""
        ts, tc = self.target
        self._send(
            "command_long_send",
            ts, tc,
            int(command),
            int(confirmation),
            float(param1), float(param2), float(param3), float(param4),
            float(param5), float(param6), float(param7),
        )

    def send_command_int(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
        param3: float = 0.0,
        param4: float = 0.0,
        x: int = 0,
        y: int = 0,
        z: float = 0.0,
        frame: int | None = None,
        current: int = 0,
        autocontinue: int = 0,
    ) -> None:
        """Send a MAV_CMD via COMMAND_INT.

        Some ArduSub handlers (e.g. DO_MOTOR_TEST) only exist on the
        COMMAND_INT path and read param5/param6 from the integer fields.
        """
        if frame is None:
            frame = int(getattr(mavutil.mavlink, "MAV_FRAME_GLOBAL", 0))
        ts, tc = self.target
        self._send(
            "command_int_send",
            ts, tc,
            int(frame),
            int(command),
            int(current),
            int(autocontinue),
            float(param1), float(param2), float(param3), float(param4),
            int(x), int(y), float(z),
        )

    def set_message_interval(self, message_id: int, interval_us: int) -> None:
        """Ask the autopilot to stream a MAVLink message at the given interval."""
        self.send_command_long(
            int(getattr(mavutil.mavlink, "MAV_CMD_SET_MESSAGE_INTERVAL", 511)),
            float(message_id),
            float(interval_us),
        )

    # --- params ---
    def _require_rx(self) -> None:
        if not self.master:
            raise RuntimeError("Not connected")
        if not (self._thread and self._thread.is_alive()):
            raise RuntimeError("Telemetry loop not running; call start() before reading params")

    def fetch_param(self, name: str, timeout: float = 3.0) -> float | None:
        self._require_rx()
        ts, tc = self.target
        with self._lock:
            self._params.pop(name, None)
        self._param_event.clear()
        self._send(
            "param_request_read_send",
            ts, tc,
            name.encode("utf-8"),
            -1,
        )
        deadline = time.time() + max(0.5, timeout)
        while time.time() < deadline:
            with self._lock:
                if name in self._params:
                    return self._params[name]
            if self._param_event.wait(timeout=0.1):
                self._param_event.clear()
        with self._lock:
            return self._params.get(name)

    def set_param(self, name: str, value: float, param_type: int = mavutil.mavlink.MAV_PARAM_TYPE_REAL32) -> bool:
        self._require_rx()
        ts, tc = self.target
        with self._lock:
            self._params.pop(name, None)
        self._param_event.clear()
        self._send(
            "param_set_send",
            ts, tc,
            name.encode("utf-8"),
            float(value),
            param_type,
        )
        # The RX thread receives the echoed PARAM_VALUE and updates the cache.
        deadline = time.time() + 3.0
        while time.time() < deadline:
            with self._lock:
                if name in self._params:
                    return True
            if self._param_event.wait(timeout=0.1):
                self._param_event.clear()
        return False

    def get_all_params(self, timeout_total: float = 60.0) -> dict[str, float]:
        self._require_rx()
        ts, tc = self.target
        with self._lock:
            self._params.clear()
            self._param_total = None
        self._param_event.clear()
        self._send("param_request_list_send", ts, tc)
        t0 = time.time()
        last_progress = t0
        while time.time() - t0 < max(1.0, timeout_total):
            with self._lock:
                total = self._param_total
                count = len(self._params)
            if total and count >= total:
                break
            if self._param_event.wait(timeout=0.2):
                self._param_event.clear()
                last_progress = time.time()
            elif count > 0 and (time.time() - last_progress) > 3.0:
                break
        with self._lock:
            return dict(self._params)
