from __future__ import annotations

import time
import unittest
from pathlib import Path

from pilla.comms.commands import intent_to_rc_override, neutral_rc
from pilla.control.arbiter import apply_axis_limits, safe_intent
from pilla.core.config import load_config
from pilla.core.types import MotionIntent, VehicleState

ROOT = Path(__file__).resolve().parents[1]


def _cfg() -> dict:
    return load_config(ROOT / "config" / "vehicle.yaml")


def _state(**kwargs) -> VehicleState:
    base = dict(
        connected=True,
        mode="MANUAL",
        pressure_mbar=985.0,
        depth_m=0.0,
        battery_v=16.0,
        last_heartbeat=time.time(),
    )
    base.update(kwargs)
    return VehicleState(**base)


class ChannelMappingTest(unittest.TestCase):
    def test_channels_match_live_rcmap(self) -> None:
        ch = _cfg()["control"]["channels"]
        # Live Cube: RCMAP_PITCH=1, RCMAP_ROLL=2
        self.assertEqual(ch["roll"], 2)
        self.assertEqual(ch["pitch"], 1)
        self.assertEqual(ch["throttle"], 3)
        self.assertEqual(ch["yaw"], 4)
        self.assertEqual(ch["forward"], 5)
        self.assertEqual(ch["lateral"], 6)

    def test_neutral_rc_covers_all_channels(self) -> None:
        out = neutral_rc(_cfg()["control"])
        self.assertEqual(out, {1: 1500, 2: 1500, 3: 1500, 4: 1500, 5: 1500, 6: 1500})

    def test_forward_maps_to_channel_five(self) -> None:
        cfg = _cfg()["control"]
        out = intent_to_rc_override(MotionIntent(surge=0.5), cfg)
        self.assertEqual(out[5], 1650)
        self.assertEqual(out[3], 1500)


class LimitsTest(unittest.TestCase):
    def test_axis_limits_are_applied_without_mutating_input(self) -> None:
        intent = MotionIntent(surge=1.0, sway=1.0, heave=1.0, yaw=1.0)
        out = apply_axis_limits(intent, _cfg())
        self.assertEqual(out.surge, 0.7)
        self.assertEqual(out.sway, 0.6)
        self.assertEqual(out.heave, 0.6)
        self.assertEqual(out.yaw, 0.5)
        # input must be untouched
        self.assertEqual(intent.surge, 1.0)

    def test_depth_clamp_blocks_descent_at_max_depth(self) -> None:
        cfg = _cfg()
        out = safe_intent(MotionIntent(heave=-0.5), _state(depth_m=2.5), cfg)
        self.assertEqual(out.heave, 0.0)
        self.assertIn("depth_max", out.source)

    def test_depth_clamp_allows_descent_inside_window(self) -> None:
        cfg = _cfg()
        out = safe_intent(MotionIntent(heave=-0.5), _state(depth_m=1.0), cfg)
        self.assertEqual(out.heave, -0.5)


class PreflightTest(unittest.TestCase):
    def test_battery_is_required_by_default(self) -> None:
        from pilla.safety.preflight import run_preflight

        res = run_preflight(_state(battery_v=0.24), _cfg())
        self.assertFalse(res.ok)
        self.assertIn("battery", res.summary())

    def test_usb_bench_power_can_be_ignored(self) -> None:
        from pilla.safety.preflight import run_preflight

        cfg = _cfg()
        cfg["safety"]["require_battery"] = False
        res = run_preflight(_state(battery_v=0.24), cfg)
        self.assertTrue(res.ok, res.summary())

    def test_good_battery_passes(self) -> None:
        from pilla.safety.preflight import run_preflight

        res = run_preflight(_state(battery_v=16.0), _cfg())
        self.assertTrue(res.ok, res.summary())


if __name__ == "__main__":
    unittest.main()
