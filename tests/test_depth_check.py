from __future__ import annotations

import unittest

from pilla.sensors.depth_check import evaluate_depth_sensor, format_depth_report


def _params(**overrides):
    base = {
        "BARO_PRIMARY": 0,
        "BARO_EXT_BUS": -1,
        "BARO_PROBE_EXT": 0,
        "BARO1_DEVID": 12345,
        "BARO2_DEVID": 0,
        "BARO3_DEVID": 0,
        "SURFACE_DEPTH": 0,
        "FS_PRESS_ENABLE": 0,
        "FS_PRESS_MAX": 0,
    }
    base.update(overrides)
    return base


class EvaluateDepthSensorTest(unittest.TestCase):
    def test_external_primary_means_present(self) -> None:
        result = evaluate_depth_sensor(
            _params(BARO_PRIMARY=1, BARO2_DEVID=67890),
            observed_pressure_indices={0, 1},
        )
        self.assertTrue(result["present"])
        self.assertEqual(result["verdict"], "PRESENT")
        self.assertIn("external", result["reason"].lower())

    def test_only_onboard_means_not_detected(self) -> None:
        result = evaluate_depth_sensor(_params(), observed_pressure_indices={0})
        self.assertFalse(result["present"])
        self.assertEqual(result["verdict"], "NOT DETECTED")

    def test_external_baro_not_primary_is_uncertain(self) -> None:
        result = evaluate_depth_sensor(
            _params(BARO_PRIMARY=0, BARO2_DEVID=67890),
            observed_pressure_indices={0},
        )
        self.assertIsNone(result["present"])
        self.assertEqual(result["verdict"], "UNCERTAIN")
        self.assertTrue(result["external_hardware_seen"])

    def test_extra_pressure_message_is_detected(self) -> None:
        result = evaluate_depth_sensor(_params(), observed_pressure_indices={0, 1})
        self.assertIsNone(result["present"])
        self.assertEqual(result["verdict"], "UNCERTAIN")

    def test_missing_primary_is_unknown(self) -> None:
        params = _params()
        params["BARO_PRIMARY"] = None
        result = evaluate_depth_sensor(params)
        self.assertIsNone(result["present"])
        self.assertEqual(result["verdict"], "UNKNOWN")

    def test_report_contains_verdict(self) -> None:
        result = evaluate_depth_sensor(_params(BARO_PRIMARY=1, BARO2_DEVID=1))
        result.update(params=_params(BARO_PRIMARY=1, BARO2_DEVID=1), state={})
        text = format_depth_report(result)
        self.assertIn("Verdict: PRESENT", text)
        self.assertNotIn("BARO1_DEVID      = <no response>", text)


if __name__ == "__main__":
    unittest.main()
