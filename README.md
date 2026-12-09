# Pilla

Pilla is a Python control framework for an **8-thruster vectored AUV** built around:

- **Pixhawk CubeOrange+** running **ArduSub** (handles motor mixing, stabilization, depth/attitude control, ESC outputs)
- **Jetson Orin Nano** running Pilla (manual control, mission execution, camera/perception)
- **CSI IMX477** camera for vision tasks (e.g. gate detection)
- **Laptop + gamepad** for operator control over LAN

Pilla focuses on high-level control and autonomy while letting ArduSub handle low-level vehicle stabilization.

> **Safety first**
> - Test with **propellers removed** on the bench before any water test.
> - Keep a person ready to **disarm / E-stop** at all times.
> - Verify mode, arm state, and RC override behavior before pool use.
> - Use conservative limits in `config/vehicle.yaml` for pool testing.

---

## Features

### 1. MAVLink bridge (Pixhawk <-> Jetson)
- Single-owner MAVLink connection over USB (`pymavlink`)
- Auto-connect using stable serial-by-id path (with fallback)
- Live telemetry: armed state, mode, heartbeat age, attitude, heading, depth, pressure, temperature, battery, GPS status
- Commands:
  - arm / disarm
  - set flight mode
  - RC channel override (manual/mission control)
  - MANUAL_CONTROL message support
  - parameter read / set / full parameter dump

Code: `pilla/comms/mavlink_bridge.py`, `pilla/comms/commands.py`

### 2. Manual control (terminal)
- Keyboard teleop from Jetson terminal
- Sends RC overrides at fixed rate
- Deadman-style behavior: motion stops when keys are not being pressed
- Watchdog neutral command on timeout
- Emergency stop (neutral + disarm)

Code: `pilla/control/manual_cli.py`

### 3. Manual control (gamepad over LAN)
- Laptop reads a gamepad (pygame) and sends normalized motion commands to Jetson over UDP
- Jetson teleop server receives commands and forwards to Pixhawk as RC overrides
- Deadman button support (motion only while held)
- Button actions: arm, disarm, ALT_HOLD, MANUAL, E-stop
- Client timeout safety (neutral when packets stop)

Code: `pilla/control/gamepad_client.py`, `pilla/control/teleop_server.py`, `pilla/control/teleop_runtime.py`

### 4. Hardcoded mission system
- Simple sequential mission engine with step logging, timeouts, and safe abort
- Preflight checks before arming
- First mission: `depth_line_return`
  1. Preflight + arm + `ALT_HOLD`
  2. Descend to 0.5 m (pressure/depth feedback)
  3. Go straight for a calibrated duration (~10 m, dead-reckoned)
  4. Hold
  5. Yaw ~180° (heading feedback)
  6. Go straight back for same duration
  7. Surface and disarm

Code: `pilla/missions/engine.py`, `pilla/missions/tasks/depth_line_return.py`

### 5. Perception / camera pipeline (IMX477 CSI)
- CSI camera capture using Jetson GStreamer pipeline (`nvarguscamerasrc`)
- Camera check command (captures a test frame)
- Vision preview command (headless loop, prints detections JSON, saves annotated frame)

Code: `pilla/perception/camera.py`, `config/camera.yaml`

### 6. Object detection + gate visual servo (scaffold)
- Detector wrapper with stable interface (Ultralytics backend implemented; TensorRT/ONNX can be added)
- Gate target selection from detections
- Visual servo converts image error to motion intent:
  - `SEARCH` (slow yaw scan)
  - `ALIGN` (center gate)
  - `APPROACH` (move forward while centered)
  - `PASS_THROUGH` (commit forward when close/aligned)
- `gate_pass` mission uses camera + detector + visual servo (requires trained model)

Code: `pilla/perception/detector.py`, `pilla/perception/gate_detector.py`, `pilla/perception/visual_servo.py`, `pilla/missions/tasks/gate_pass.py`

### 7. Safety & diagnostics
- `doctor`: connection/sensor/config checks
- `preflight`: arm/readiness checks (heartbeat, mode, pressure, depth sanity, battery, GPS note)
- `depth-check`: reports whether ArduSub detected an external water depth sensor
- `motor-test`: spins each thruster one at a time (props off) to verify wiring and direction
- Command watchdog (neutral on timeout)
- LAN client timeout (neutral when no packets)
- Depth/limit clamps in arbiter (foundation)
- Safe mission abort (neutral RC + disarm attempt)

Code: `pilla/safety/preflight.py`, `pilla/safety/watchdog.py`, `pilla/control/arbiter.py`

### 8. Training helpers
- YOLO dataset structure checker (images/labels sanity check)

Code: `pilla/training/dataset_check.py`

---

## Repository layout

```text
pilla/
  README.md
  pyproject.toml
  config/
    vehicle.yaml          # MAVLink, control mapping, safety, mission tuning
    teleop.yaml           # LAN teleop + gamepad mapping
    camera.yaml           # IMX477 CSI pipeline + detector config
  pilla/
    comms/                # MAVLink bridge and RC/command mapping
    control/              # terminal teleop, LAN teleop, arbiter, gamepad client, motor test
    core/                 # config/types/log utilities
    missions/             # mission engine + tasks
    perception/           # camera, detector, gate logic, visual servo
    safety/               # preflight, watchdog
    sensors/              # depth sensor presence/health checks
    training/             # dataset checks / training helpers
    ui/                   # CLI
  models/                 # model files (not committed)
  scripts/                # (for bringup scripts/systemd/router configs)
  tests/
  cube_live_params.txt    # example/live param dump captured from Cube (if present)
```

---

## Requirements

- Linux (tested workflow targets Jetson Orin Nano)
- Python 3.10+
- Pixhawk CubeOrange+ running ArduSub, connected by USB
- Python packages:
  - `pymavlink`
  - `pyyaml`
- Optional:
  - `pygame` (laptop gamepad client)
  - `opencv-python` (camera/vision; Jetson often has OpenCV preinstalled)
  - `ultralytics` (training/inference with YOLO `.pt`)

---

## Installation

### On Jetson (vehicle)

```bash
cd /home/asme/PillaOS
python3 -m venv .venv
source .venv/bin/activate
pip install -e .
```

Optional extras:

```bash
pip install -e '.[perception]'   # opencv + numpy (if needed)
pip install -e '.[teleop]'       # pygame (only needed if joystick is on Jetson)
```

### On Laptop (gamepad controller client)

```bash
# copy repo or install package on laptop
python3 -m venv .venv
source .venv/bin/activate
pip install -e '.[teleop]'
```

> If you don't install the package, you can still run commands from the repo root with:
> `PYTHONPATH=. python3 -m pilla.ui.cli ...`

---

## Configuration

### 1. Vehicle / MAVLink (`config/vehicle.yaml`)

Key fields:

- `mavlink.port`: serial-by-id path to Cube (recommended)
- `mavlink.baud`: usually `115200` for USB
- `safety.command_timeout_s`: neutral/stop timeout
- `safety.depth_max_m`: pool depth safety cap
- `safety.battery_min_v`: minimum battery voltage for preflight
- `safety.require_battery`: fail preflight on an invalid/low battery (set `false` only for USB-power, props-off bench tests)
- `limits.*`: per-axis command clamps applied to every control source
- `control.channels`: ArduSub RC channel mapping (must match live `RCMAP_*`)
- `control.scale`: normalized command to RC PWM delta
- `mission.*`: dead-reckoning and depth tuning

Example (default in this repo):

```yaml
mavlink:
  port: /dev/serial/by-id/usb-CubePilot_CubeOrange+_3E0026000D51333233343437-if00
  fallback_port: /dev/ttyACM0
  baud: 115200
```

### 2. Teleop / gamepad (`config/teleop.yaml`)

- UDP server host/port (Jetson side)
- client timeout (deadman over network)
- gamepad axis mapping, inversion, deadzone
- button mapping (arm/disarm/mode/estop/deadman)

### 3. Camera / detector (`config/camera.yaml`)

- CSI source (`sensor_id`, width, height, fps)
- GStreamer pipeline for IMX477
- detector backend/model/conf/classes

---

## Usage

Run from the repo root (`/home/asme/PillaOS`).

You can use either:

```bash
# installed console script
pilla <command>

# or without installing
PYTHONPATH=. python3 -m pilla.ui.cli <command>
```

### Check connection and telemetry

```bash
PYTHONPATH=. python3 -m pilla.ui.cli status
PYTHONPATH=. python3 -m pilla.ui.cli status --count 10 --interval 0.5
PYTHONPATH=. python3 -m pilla.ui.cli status --json
```

Shows: connection, arm state, mode, heartbeat age, roll/pitch/yaw, heading, depth, pressure, temperature, battery, GPS.

### Run diagnostics

```bash
PYTHONPATH=. python3 -m pilla.ui.cli doctor
PYTHONPATH=. python3 -m pilla.ui.cli preflight
```

- `doctor`: checks MAVLink device, heartbeat, mode, pressure, basic params, depth sensor, OpenCV presence
- `preflight`: readiness checks before arming/mission

### Check the depth sensor

`status` shows a depth/pressure reading, but the Cube's **internal** barometer also
produces one. To find out whether ArduSub actually detected an **external water
depth sensor** (e.g. Blue Robotics Bar30/Bar02):

```bash
PYTHONPATH=. python3 -m pilla.ui.cli depth-check
PYTHONPATH=. python3 -m pilla.ui.cli depth-check --listen 5
```

It reads `BARO_PRIMARY`, `BARO1/2/3_DEVID`, `BARO_EXT_BUS`, `BARO_PROBE_EXT`,
`SURFACE_DEPTH`, watches `SCALED_PRESSURE` / `SCALED_PRESSURE2` /
`SCALED_PRESSURE3`, and prints a verdict:

- **PRESENT** — `BARO_PRIMARY != 0`: ArduSub selected an external water sensor as the depth source.
- **UNCERTAIN** — an external barometer exists (`BARO2/3_DEVID`) but `BARO_PRIMARY = 0`:
  it was not classified as a water sensor (wrong wiring/type or probe settings).
- **NOT DETECTED** — only the onboard barometer was found.

Exit codes: `0` present, `1` not detected, `2` uncertain.

`pilla doctor` also prints a one-line depth-sensor warning.

### Arm / disarm / mode

```bash
PYTHONPATH=. python3 -m pilla.ui.cli arm --mode ALT_HOLD
PYTHONPATH=. python3 -m pilla.ui.cli disarm
PYTHONPATH=. python3 -m pilla.ui.cli mode ALT_HOLD
```

Use `--force` only when you know exactly why (not recommended for normal use).

### Read/write parameters

```bash
PYTHONPATH=. python3 -m pilla.ui.cli param get FRAME_CONFIG
PYTHONPATH=. python3 -m pilla.ui.cli param set <NAME> <VALUE>
PYTHONPATH=. python3 -m pilla.ui.cli param list > /tmp/opencode/cube_params.txt
```

> Be careful with `param set` — wrong values can affect vehicle safety.

### Terminal teleop (keyboard, Jetson)

```bash
PYTHONPATH=. python3 -m pilla.ui.cli teleop
```

Keys:
- `w` / `s`: forward / back (surge)
- `a` / `d`: left / right (sway)
- `i` / `k`: up / down (heave)
- `j` / `l`: yaw left / yaw right
- `space`: neutral/stop
- `r`: arm
- `f`: disarm
- `m`: `ALT_HOLD` mode
- `n`: `MANUAL` mode
- `+` / `-`: speed scale
- `e`: emergency stop (neutral + disarm)
- `q`: quit

Notes:
- RC override is used (ArduSub-friendly for manual control).
- Keep props off for first bench test.

### Gamepad teleop over LAN (laptop -> Jetson)

This matches your setup: **gamepad on laptop, laptop connected to Jetson by LAN**.

#### On Jetson (server)

```bash
PYTHONPATH=. python3 -m pilla.ui.cli teleop-server
```

This listens for UDP packets (default `0.0.0.0:14555` from `config/teleop.yaml`) and sends RC overrides to Pixhawk.

#### On Laptop (client)

```bash
pilla-teleop-client --host <JETSON_IP> --port 14555 --config config/teleop.yaml
```

Default mapping (see `config/teleop.yaml`, adjust for your controller):
- Left stick: surge/sway
- Right stick: yaw
- Heave axis: configured axis (often triggers/right stick Y depending on controller)
- Deadman: hold configured button (default RB / button 5) to allow motion
- Buttons: arm / disarm / ALT_HOLD / MANUAL / E-stop

Safety:
- If deadman is not held, motion is zeroed.
- If network packets stop, Jetson server times out and sends neutral.

### Motor test (bench only, PROPS OFF)

Spins each thruster **one at a time** so you can verify wiring, order, and direction.

```bash
# Show the plan without connecting or spinning anything
PYTHONPATH=. python3 -m pilla.ui.cli motor-test --dry-run

# Test all 8 motors at 10% for 2 s each
PYTHONPATH=. python3 -m pilla.ui.cli motor-test

# Pick motors, lower throttle, shorter runs
PYTHONPATH=. python3 -m pilla.ui.cli motor-test --motors 1,3,5-8 --throttle 7 --duration 1.5
```

Options:
- `--motors` — `1-8`, `1,3,5`, or omit for all (default numbering is 1..N)
- `--index-base {0,1}` — `1` (default) maps motor 1 to raw output 0; use `0` to send raw indices directly
- `--throttle` — power percent, 0-100 (default `motor_test.throttle_pct` in `config/vehicle.yaml`, 10%)
- `--reverse` — spin in reverse instead of forward (for direction checks)
- `--duration` / `--settle` / `--rate` — seconds per motor, stop time between motors, command rate
- `--force-arm` — only if normal arming fails
- `--yes` — skip the interactive `YES` confirmation
- `--dry-run` — plan only

What it does:
1. Asks you to remove props and type `YES` (unless `--yes`).
2. Arms the vehicle (ArduSub requires armed for `DO_MOTOR_TEST`).
3. Sends `MAV_CMD_DO_MOTOR_TEST` via `COMMAND_INT` at 10 Hz for each motor.
4. Sends neutral/stop between motors, then disarms in a `finally` block (also on Ctrl+C).

> **Throttle mapping:** Pilla's `--throttle` is actual power. ArduSub's
> `MOTOR_TEST_THROTTLE_PERCENT` uses 50% = stop, 100% = full forward, 0% = full reverse.
> So `--throttle 10` sends 55% to ArduSub, and `--throttle 10 --reverse` sends 45%.
> This is why a raw 10% previously felt like full speed (it was ~80% reverse).

> During the test Pilla also sends a neutral keepalive (RC override + `MANUAL_CONTROL`)
> so ArduSub's pilot-input failsafe does not disarm mid-test on the bench.

> ArduSub stops the test if commands are more than 0.5 s apart, disarms, and enforces a
> 10 second cooldown. If you interrupt a run, wait ~10 s before retrying.

### Run hardcoded missions

```bash
PYTHONPATH=. python3 -m pilla.ui.cli run depth_line_return
```

Available missions:
- `depth_line_return` (implemented)
- `gate_pass` (implemented, requires trained gate model + camera)

#### Mission: `depth_line_return`

Behavior:
- preflight + arm + `ALT_HOLD`
- descend/hold at `0.5 m` depth
- move forward for configured duration (calibrated to ~10 m)
- hold
- yaw ~180°
- move forward back
- surface and disarm

Tune in `config/vehicle.yaml`:

```yaml
mission:
  forward_speed_mps_estimate: 0.3
  forward_rc: 1650
  forward_duration_s: 33.0    # calibrate for ~10m in your pool
  depth_tolerance_m: 0.10
  depth_settle_s: 2.0
```

**Calibration tip (pool):**
1. Mark 10 m.
2. Run one forward leg only (or use mission with short test) at fixed `forward_rc`.
3. Measure actual distance.
4. Scale `forward_duration_s` by `target_distance / actual_distance`.

### Camera check (IMX477 CSI)

```bash
PYTHONPATH=. python3 -m pilla.ui.cli camera-check
PYTHONPATH=. python3 -m pilla.ui.cli camera-check --save /tmp/opencode/pilla_camera_test.jpg
```

This opens the CSI pipeline from `config/camera.yaml` and saves one frame.

### Vision preview / detector test

```bash
PYTHONPATH=. python3 -m pilla.ui.cli vision-preview --frames 30
PYTHONPATH=. python3 -m pilla.ui.cli vision-preview --frames 0   # until Ctrl+C
PYTHONPATH=. python3 -m pilla.ui.cli vision-preview --no-detect
```

- Prints per-frame JSON (`detections`, `gate_found`, normalized gate center/area)
- Saves annotated frame to `/tmp/opencode/pilla_vision.jpg` by default
- If no model is present, detector is disabled (preview still works)

### Gate mission (vision)

```bash
PYTHONPATH=. python3 -m pilla.ui.cli run gate_pass
```

Requirements:
- camera working
- trained gate model available at `config/camera.yaml -> detector.model_path`
- pool-tested safety limits

---

## Gate model workflow (dataset already available)

Pilla includes a dataset checker; training/export is typically done as an offline step.

### 1. Validate dataset layout (YOLO format)

```bash
python3 - <<'PY'
from pilla.training.dataset_check import check_yolo_dataset
print(check_yolo_dataset('models/dataset'))
PY
```

Expected structure (example):

```text
models/dataset/
  images/train/*.jpg
  images/val/*.jpg
  labels/train/*.txt
  labels/val/*.txt
  data.yaml
```

### 2. Train (recommended on a GPU workstation)

Use Ultralytics YOLO (v8/v11) with your dataset `data.yaml`.

### 3. Export for Jetson

- Development: use `.pt`
- Deployment on Orin Nano: export to **TensorRT** engine (`.engine`) for best performance

Then set model path in `config/camera.yaml`:

```yaml
detector:
  backend: ultralytics
  model_path: models/gate.pt   # or engine backend/path when added
  conf: 0.35
  classes: ["gate"]
```

---

## No-DVL drift strategy (important)

Without a DVL/USBL/GPS/optical-flow velocity reference, **true X/Y drift-free hold is not possible**. Pilla uses a layered approach:

- **Z (depth):** closed-loop using pressure sensor + ArduSub `ALT_HOLD` (best available on this build)
- **Roll/Pitch/Yaw:** stabilized by ArduSub IMU/EKF; yaw/heading used for mission turns
- **X/Y (horizontal):**
  - **Blind legs:** calibrated timed thrust (dead-reckoning) for short pool runs
  - **Gate task:** visual servo relative to the gate (best practical no-DVL method for target-relative navigation)
- **Operational mitigations:** neutral buoyancy/trim, low speed, command timeouts, hold/settle steps

Future upgrade for better XY hold in pool: downward optical flow / DVL.

---

## Safety checklist (recommended)

Before bench test (props off):
- Confirm `pilla status` and `pilla doctor`
- Confirm correct mode changes
- Confirm arm/disarm works
- Run `pilla motor-test` and confirm each numbered thruster spins in the expected direction
- Confirm teleop commands produce expected RC override behavior
- Confirm E-stop works

Before pool test:
- Calibrate IMU/compass/pressure in ArduSub as needed
- Verify battery voltage reading is valid
- Set conservative `depth_max_m`, RC scales, and mission durations
- Test `depth_line_return` with short duration first
- Keep tether/operator ready

---

## Troubleshooting

### No heartbeat / cannot connect
- Check USB cable and Cube power
- Confirm device exists: `ls /dev/serial/by-id/ /dev/ttyACM*`
- Ensure no other program owns the serial port (only one MAVLink owner). If using QGC + Pilla together, use `mavlink-routerd`.
- Check `config/vehicle.yaml` port/baud

### Battery shows invalid/very low voltage (e.g. ~0.24V)
- Verify power module wiring/calibration
- Check ArduSub params: `BATT_MONITOR`, `BATT_VOLT_MULT`, `BATT_VOLT_PIN`, etc.
- `preflight`/`doctor` will flag this by design

### Depth reading looks valid but there is no external depth sensor

- The onboard barometer alone can produce a small depth/pressure reading.
- Run `pilla depth-check`. `PRESENT` requires `BARO_PRIMARY != 0` (ArduSub selected an external water sensor).
- If it says `UNCERTAIN`, check the sensor wiring and `BARO_PROBE_EXT` / `BARO_EXT_BUS`; the barometer was detected but not classified as a water sensor.
- In the water, ArduSub emits `Depth sensor is not connected.` when you select a depth-hold mode if no water sensor is present.

### Motor test does not spin anything

- Confirm props are off and the vehicle is armed (`pilla status`).
- A hardware safety switch must be disarmed/pressed before ArduSub allows a motor test.
- A failed attempt triggers a 10 second cooldown; wait and retry.
- Try `--index-base 0` if your firmware addresses raw output indices (motor 1 = raw 0).
- If normal arming fails on USB bench power, use the main battery or `--force-arm` with props off.

### Teleop does nothing
- Confirm vehicle is armed and in an appropriate mode (`ALT_HOLD`/`MANUAL`)
- Confirm RC override is reaching Pixhawk
- Check gamepad mapping/deadman button in `config/teleop.yaml`
- For LAN teleop, confirm Jetson IP/port and no firewall blocking UDP

### Camera fails to open
- Confirm IMX477 CSI connection and sensor ID
- Test pipeline with `gst-launch-1.0` / Jetson camera tools
- Adjust `config/camera.yaml` pipeline, resolution, fps
- Run `pilla camera-check`

### `gate_pass` says no model
- Train/export a model and set `detector.model_path`
- Validate dataset with `check_yolo_dataset()`

---

## Development notes

- Main CLI entry: `pilla/ui/cli.py`
- Console scripts (after install): `pilla`, `pilla-teleop-client`
- Python module entry also works: `python3 -m pilla`
- The code is intentionally modular: comms, control, missions, perception, safety are separated.

Suggested next improvements:
- MAVLink-router config for simultaneous QGC + Pilla
- TensorRT detector backend for Orin
- Data logging/MCAP replay
- Better PID tuning interface for visual servo
- Downward optical flow integration for XY hold
