from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path

from pilla.comms.mavlink_bridge import MAVLinkBridge
from pilla.comms.commands import intent_to_rc_override, neutral_rc
from pilla.core.config import load_config
from pilla.core.log import setup_logging, get_logger
from pilla.core.types import MotionIntent


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_VEHICLE = ROOT / "config" / "vehicle.yaml"
DEFAULT_TELEOP = ROOT / "config" / "teleop.yaml"


def _load_vehicle(path: str | None) -> dict:
    return load_config(path or DEFAULT_VEHICLE)


def _bridge_from_cfg(cfg: dict, connect: bool = True, start_rx: bool = True) -> MAVLinkBridge:
    bridge = MAVLinkBridge(cfg["mavlink"])
    if connect:
        bridge.connect()
    if start_rx:
        bridge.start()
        # give telemetry a moment
        time.sleep(0.5)
    return bridge


def cmd_status(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        for _ in range(args.count):
            s = bridge.get_state()
            out = {
                "connected": s.connected,
                "armed": s.armed,
                "mode": s.mode,
                "heartbeat_age_s": round(s.age_s(), 2),
                "roll_deg": round(s.roll_rad * 57.2958, 2),
                "pitch_deg": round(s.pitch_rad * 57.2958, 2),
                "yaw_deg": round(s.yaw_rad * 57.2958, 2),
                "heading_deg": s.heading_deg,
                "depth_m": round(s.depth_m, 3),
                "pressure_mbar": round(s.pressure_mbar, 2),
                "temp_c": round(s.temperature_c, 2),
                "battery_v": round(s.battery_v, 3),
                "battery_a": s.battery_a,
                "battery_remaining_pct": s.battery_remaining_pct,
                "gps_fix": s.gps_fix,
                "sats": s.sats,
            }
            if args.json:
                print(json.dumps(out))
            else:
                print(
                    f"conn={out['connected']} armed={out['armed']} mode={out['mode']} hb_age={out['heartbeat_age_s']}s | "
                    f"rpy=({out['roll_deg']},{out['pitch_deg']},{out['yaw_deg']})deg hdg={out['heading_deg']} | "
                    f"depth={out['depth_m']}m press={out['pressure_mbar']}mbar temp={out['temp_c']}C | "
                    f"bat={out['battery_v']}V curr={out['battery_a']}A rem={out['battery_remaining_pct']}% | gps={out['gps_fix']} sats={out['sats']}"
                )
            if args.count > 1:
                time.sleep(args.interval)
        return 0
    finally:
        bridge.close()


def cmd_doctor(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    log = get_logger("pilla.doctor")
    cfg = _load_vehicle(args.config)
    ok = True

    # config
    port = cfg.get("mavlink", {}).get("port")
    log.info("Config port: %s", port)
    if port and Path(port).exists():
        log.info("[OK] MAVLink device exists: %s", port)
    else:
        log.warning("[WARN] MAVLink device not found at %s (will try fallback)", port)

    # mavlink
    try:
        bridge = _bridge_from_cfg(cfg)
    except Exception as e:
        log.error("[FAIL] MAVLink connect: %s", e)
        return 2
    try:
        s = bridge.get_state()
        batt_min = float(cfg.get("safety", {}).get("battery_min_v", 0.0))
        require_battery = bool(cfg.get("safety", {}).get("require_battery", True))
        if s.battery_v < 2.0:
            batt_ok = not require_battery
            batt_detail = f"{s.battery_v:.2f}V (invalid/USB power; require_battery={require_battery})"
        else:
            batt_ok = s.battery_v >= batt_min if batt_min > 0 else s.battery_v > 0
            batt_detail = f"{s.battery_v:.2f}V (min {batt_min:.1f}V)"
        checks = [
            ("heartbeat", s.age_s() < float(cfg.get("mavlink", {}).get("heartbeat_timeout_s", 3.0)), f"age={s.age_s():.2f}s"),
            ("mode", s.mode not in ("UNKNOWN", ""), s.mode),
            ("battery_voltage", batt_ok, batt_detail),
            ("pressure", s.pressure_mbar > 0, f"{s.pressure_mbar:.2f}mbar"),
            ("gps (not required)", True, f"fix={s.gps_fix} sats={s.sats}"),
        ]
        for name, passed, detail in checks:
            if passed:
                log.info("[OK] %s: %s", name, detail)
            else:
                log.error("[FAIL] %s: %s", name, detail)
                ok = False

        # quick param sanity
        for p in ("FRAME_CONFIG", "SERVO1_FUNCTION", "BATT_MONITOR"):
            v = bridge.fetch_param(p, timeout=2.0)
            if v is None:
                log.warning("[WARN] param %s: no response", p)
            else:
                log.info("[OK] param %s=%s", p, v)

        # Depth sensor presence (ArduSub only uses an external barometer when
        # it is classified as a water pressure sensor and set primary).
        baro_primary = bridge.fetch_param("BARO_PRIMARY", timeout=2.0)
        baro2 = bridge.fetch_param("BARO2_DEVID", timeout=2.0)
        baro3 = bridge.fetch_param("BARO3_DEVID", timeout=2.0)
        if baro_primary is None:
            log.warning("[WARN] depth sensor: BARO_PRIMARY unavailable")
        elif int(round(baro_primary)) != 0:
            log.info("[OK] depth sensor: external barometer active (BARO_PRIMARY=%s)", baro_primary)
        elif (baro2 or 0) != 0 or (baro3 or 0) != 0:
            log.warning(
                "[WARN] depth sensor: external baro detected but not primary "
                "(BARO2_DEVID=%s BARO3_DEVID=%s BARO_PRIMARY=%s)",
                baro2,
                baro3,
                baro_primary,
            )
        else:
            log.warning("[WARN] depth sensor: no external sensor detected (onboard baro only)")
    finally:
        bridge.close()

    # camera check (best-effort)
    cam_cfg_path = ROOT / "config" / "camera.yaml"
    if cam_cfg_path.exists():
        cam_cfg = load_config(cam_cfg_path).get("camera", {})
        log.info("Camera config: source=%s %sx%s@%s", cam_cfg.get("source"), cam_cfg.get("width"), cam_cfg.get("height"), cam_cfg.get("fps"))
        try:
            import cv2  # type: ignore
            log.info("[OK] OpenCV available: %s", cv2.__version__)
        except Exception as e:
            log.warning("[WARN] OpenCV not available: %s", e)

    return 0 if ok else 1


def cmd_arm(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        if args.mode:
            bridge.set_mode(args.mode)
            time.sleep(0.5)
        bridge.arm(force=args.force)
        time.sleep(1.0)
        s = bridge.get_state()
        print(f"armed={s.armed} mode={s.mode}")
        return 0 if s.armed or args.force else 1
    finally:
        bridge.close()


def cmd_disarm(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        bridge.disarm(force=args.force)
        time.sleep(1.0)
        s = bridge.get_state()
        print(f"armed={s.armed} mode={s.mode}")
        return 0
    finally:
        bridge.close()


def cmd_mode(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        bridge.set_mode(args.mode)
        time.sleep(0.5)
        s = bridge.get_state()
        print(f"mode={s.mode} armed={s.armed}")
        return 0
    finally:
        bridge.close()


def cmd_param(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        if args.action == "get":
            v = bridge.fetch_param(args.name)
            if v is None:
                print(f"{args.name}: <no response>")
                return 1
            print(f"{args.name} = {v}")
            return 0
        if args.action == "set":
            ok = bridge.set_param(args.name, float(args.value))
            print(f"{args.name} = {args.value} {'OK' if ok else 'NO_ECHO'}")
            return 0 if ok else 1
        if args.action == "list":
            params = bridge.get_all_params()
            for k in sorted(params):
                print(f"{k} = {params[k]}")
            print(f"# total={len(params)}")
            return 0
        raise ValueError("unknown param action")
    finally:
        bridge.close()


def cmd_teleop(args: argparse.Namespace) -> int:
    """Terminal keyboard teleop (RC override) with watchdog."""
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    from pilla.control.manual_cli import run_terminal_teleop
    try:
        return run_terminal_teleop(bridge, cfg)
    finally:
        bridge.close()


def cmd_run(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        if args.mission == "depth_line_return":
            from pilla.missions.tasks.depth_line_return import DepthLineReturnMission
            mission = DepthLineReturnMission(bridge=bridge, config=cfg)
            return mission.run()
        if args.mission == "gate_pass":
            from pilla.missions.tasks.gate_pass import GatePassMission
            cam_cfg = load_config(ROOT / "config" / "camera.yaml")
            mission = GatePassMission(bridge=bridge, vehicle_config=cfg, camera_config=cam_cfg)
            return mission.run()
        print(f"Unknown mission: {args.mission}")
        return 2
    finally:
        try:
            bridge.send_rc_override(neutral_rc(cfg.get("control", {})))
        except Exception:
            pass
        try:
            bridge.disarm(force=False)
        except Exception:
            pass
        try:
            bridge.clear_rc_override()
        except Exception:
            pass
        bridge.close()


def cmd_teleop_server(args: argparse.Namespace) -> int:
    """Jetson-side LAN teleop server. Receives UDP intents from laptop gamepad client."""
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    tcfg = load_config(args.teleop_config or DEFAULT_TELEOP)
    bridge = _bridge_from_cfg(cfg)
    from pilla.control.teleop_runtime import TeleopRuntime
    runtime = TeleopRuntime(bridge=bridge, vehicle_cfg=cfg, teleop_cfg=tcfg)
    try:
        return runtime.run()
    finally:
        bridge.close()


def cmd_preflight(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        from pilla.safety.preflight import run_preflight
        s = bridge.get_state()
        res = run_preflight(s, cfg)
        for c in res.checks:
            mark = "OK" if c["ok"] else "FAIL"
            print(f"[{mark}] {c['name']}: {c['detail']}")
        print(f"preflight: {res.summary()}")
        return 0 if res.ok else 1
    finally:
        bridge.close()


def cmd_depth_check(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    bridge = _bridge_from_cfg(cfg)
    try:
        from pilla.sensors.depth_check import check_depth_sensor, format_depth_report

        result = check_depth_sensor(bridge, listen_s=args.listen)
        print(format_depth_report(result))
        present = result.get("present")
        if present is True:
            return 0
        if present is None:
            return 2
        return 1
    finally:
        bridge.close()


def cmd_motor_test(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = _load_vehicle(args.config)
    from pilla.control.motor_test import MotorTestPlan, parse_motor_list, run_motor_test

    count = int(cfg.get("vehicle", {}).get("thrusters", 8))
    mt_cfg = cfg.get("motor_test", {}) or {}
    index_base = int(args.index_base)
    throttle = args.throttle if args.throttle is not None else float(mt_cfg.get("throttle_pct", 10.0))
    duration = args.duration if args.duration is not None else float(mt_cfg.get("duration_s", 2.0))
    rate = args.rate if args.rate is not None else float(mt_cfg.get("rate_hz", 10.0))
    settle = args.settle if args.settle is not None else float(mt_cfg.get("settle_s", 0.6))

    try:
        motors = parse_motor_list(args.motors, count=count, index_base=index_base)
        plan = MotorTestPlan(
            motors=motors,
            throttle_pct=throttle,
            duration_s=duration,
            rate_hz=rate,
            settle_s=settle,
            index_base=index_base,
            reverse=bool(getattr(args, "reverse", False)),
        )
    except ValueError as exc:
        print(f"ERROR: {exc}")
        return 2

    print(plan.describe())
    print()
    print("!!! REMOVE ALL PROPELLERS BEFORE RUNNING A MOTOR TEST !!!")
    print()

    if args.dry_run:
        print("Dry run: no connection, no arming, no motor output.")
        return 0

    if not args.yes:
        try:
            answer = input("Type YES to arm the vehicle and spin these motors: ").strip()
        except (EOFError, KeyboardInterrupt):
            answer = ""
        if answer != "YES":
            print("Aborted.")
            return 3

    bridge = _bridge_from_cfg(cfg)
    try:
        from pilla.comms.commands import neutral_rc
        neutral = neutral_rc(cfg.get("control", {}))

        def _keepalive() -> None:
            # ArduSub can trigger FS_PILOT_INPUT ("Lost manual control") during a
            # bench motor test because no pilot stick/RC input is arriving.
            # Send neutral RC override + neutral MANUAL_CONTROL as keepalive.
            # This does not change vehicle params and does not affect motor-test
            # outputs (motor test writes outputs directly).
            try:
                bridge.send_rc_override(neutral)
            except Exception:
                pass
            try:
                bridge.send_manual_control(0, 0, 500, 0)
            except Exception:
                pass

        return run_motor_test(
            bridge,
            plan,
            force_arm=args.force_arm,
            keepalive=_keepalive,
        )
    finally:
        bridge.close()


def cmd_camera_check(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cam_cfg = load_config(args.camera_config).get("camera", {})
    from pilla.perception.camera import Camera
    cam = Camera(cam_cfg)
    cam.open()
    try:
        frame = None
        for _ in range(30):
            frame = cam.read()
            if frame is not None:
                break
            time.sleep(0.05)
        if frame is None:
            print("camera: no frame")
            return 1
        out = Path(args.save)
        out.parent.mkdir(parents=True, exist_ok=True)
        import cv2  # type: ignore
        cv2.imwrite(str(out), frame)
        h, w = frame.shape[:2]
        print(f"camera: ok {w}x{h} saved={out}")
        return 0
    finally:
        cam.close()


def cmd_vision_preview(args: argparse.Namespace) -> int:
    setup_logging(args.log_level)
    cfg = load_config(args.camera_config)
    from pilla.perception.camera import Camera
    from pilla.perception.detector import Detector
    from pilla.perception.gate_detector import pick_gate_detection

    cam = Camera(cfg.get("camera", {}))
    detector = None if args.no_detect else Detector(cfg.get("detector", {}))
    cam.open()
    try:
        n = 0
        while True:
            frame = cam.read()
            if frame is None:
                time.sleep(0.02)
                continue
            n += 1
            detections = detector.detect(frame) if detector and detector.available else []
            h, w = frame.shape[:2]
            target = pick_gate_detection(detections, w, h, label="gate")
            print(json.dumps({"frame": n, "detections": len(detections), "gate_found": target.found, "conf": round(target.confidence, 3), "cx_norm": round(target.cx_norm, 3), "cy_norm": round(target.cy_norm, 3), "area_norm": round(target.area_norm, 4)}))
            if args.save:
                try:
                    import cv2  # type: ignore
                    draw = frame.copy()
                    for d in detections:
                        cv2.rectangle(draw, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), (0, 255, 0), 2)
                        cv2.putText(draw, f"{d.label} {d.conf:.2f}", (int(d.x1), max(20, int(d.y1)-5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)
                    out = Path(args.save)
                    out.parent.mkdir(parents=True, exist_ok=True)
                    cv2.imwrite(str(out), draw)
                except Exception:
                    pass
            if args.frames and n >= args.frames:
                break
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if detector:
            detector.close()
        cam.close()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="pilla", description="Pilla AUV framework")
    p.add_argument("--config", default=str(DEFAULT_VEHICLE), help="Path to vehicle YAML config")
    p.add_argument("--log-level", default="INFO")
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("status", help="Show live vehicle status")
    s.add_argument("--count", type=int, default=1)
    s.add_argument("--interval", type=float, default=1.0)
    s.add_argument("--json", action="store_true")
    s.set_defaults(func=cmd_status)

    s = sub.add_parser("doctor", help="Run connectivity/sensor checks")
    s.set_defaults(func=cmd_doctor)

    s = sub.add_parser("arm", help="Arm vehicle")
    s.add_argument("--force", action="store_true")
    s.add_argument("--mode", default=None, help="Set mode before arming")
    s.set_defaults(func=cmd_arm)

    s = sub.add_parser("disarm", help="Disarm vehicle")
    s.add_argument("--force", action="store_true")
    s.set_defaults(func=cmd_disarm)

    s = sub.add_parser("mode", help="Set flight mode")
    s.add_argument("mode", help="Mode name (e.g. ALT_HOLD, MANUAL, STABILIZE)")
    s.set_defaults(func=cmd_mode)

    s = sub.add_parser("param", help="Get/set/list parameters")
    sp = s.add_subparsers(dest="action", required=True)
    g = sp.add_parser("get")
    g.add_argument("name")
    g.set_defaults(func=cmd_param)
    st = sp.add_parser("set")
    st.add_argument("name")
    st.add_argument("value")
    st.set_defaults(func=cmd_param)
    ls = sp.add_parser("list")
    ls.set_defaults(func=cmd_param)

    s = sub.add_parser("teleop", help="Terminal keyboard teleop (RC override)")
    s.add_argument("--teleop-config", default=str(DEFAULT_TELEOP))
    s.set_defaults(func=cmd_teleop)

    s = sub.add_parser("teleop-server", help="Jetson-side LAN teleop server for laptop gamepad client")
    s.add_argument("--teleop-config", default=str(DEFAULT_TELEOP))
    s.set_defaults(func=cmd_teleop_server)

    s = sub.add_parser("preflight", help="Run preflight safety checks")
    s.set_defaults(func=cmd_preflight)

    s = sub.add_parser("depth-check", help="Check whether an external depth sensor is detected")
    s.add_argument("--listen", type=float, default=3.0, help="Seconds to listen for barometer messages")
    s.set_defaults(func=cmd_depth_check)

    s = sub.add_parser("motor-test", help="Spin each motor one-by-one (PROPS OFF)")
    s.add_argument("--motors", default=None, help="Motor numbers, e.g. '1-8' or '1,3,5' (default: all)")
    s.add_argument("--throttle", type=float, default=None, help="Power percent, 0-100 (default: config, 10%%)")
    s.add_argument("--duration", type=float, default=None, help="Seconds per motor (default: config, 2s)")
    s.add_argument("--rate", type=float, default=None, help="Command rate in Hz (default: config, 10Hz)")
    s.add_argument("--settle", type=float, default=None, help="Stop/settle seconds between motors (default: 0.6s)")
    s.add_argument("--reverse", action="store_true", help="Spin in reverse instead of forward")
    s.add_argument("--index-base", type=int, choices=(0, 1), default=1, help="Motor numbering base (default: 1)")
    s.add_argument("--force-arm", action="store_true", help="Use forced arming if normal arming fails")
    s.add_argument("--yes", action="store_true", help="Skip the interactive PROPS-OFF confirmation")
    s.add_argument("--dry-run", action="store_true", help="Show the plan only; do not connect, arm or spin")
    s.set_defaults(func=cmd_motor_test)

    s = sub.add_parser("camera-check", help="Open CSI camera and capture test frame")
    s.add_argument("--camera-config", default=str(ROOT / "config" / "camera.yaml"))
    s.add_argument("--save", default="/tmp/opencode/pilla_camera_test.jpg")
    s.set_defaults(func=cmd_camera_check)

    s = sub.add_parser("vision-preview", help="Run camera+detector preview/headless loop")
    s.add_argument("--camera-config", default=str(ROOT / "config" / "camera.yaml"))
    s.add_argument("--frames", type=int, default=0, help="0 = run until Ctrl+C")
    s.add_argument("--save", default="/tmp/opencode/pilla_vision.jpg")
    s.add_argument("--no-detect", action="store_true")
    s.set_defaults(func=cmd_vision_preview)

    s = sub.add_parser("run", help="Run a hardcoded mission")
    s.add_argument("mission", choices=["depth_line_return", "gate_pass"])
    s.set_defaults(func=cmd_run)

    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
