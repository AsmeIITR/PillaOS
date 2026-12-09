from __future__ import annotations

import unittest
from types import SimpleNamespace

from pilla.control.motor_test import (
    MOTOR_TEST_ORDER_BOARD,
    MOTOR_TEST_THROTTLE_PERCENT,
    MotorTestPlan,
    motor_test_command,
    parse_motor_list,
    power_to_ardusub_pct,
    run_motor_test,
)


class FakeTime:
    def __init__(self) -> None:
        self.t = 0.0

    def clock(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += max(0.0, float(dt))


class FakeBridge:
    def __init__(self, arm_ok: bool = True, mode: str = "MANUAL") -> None:
        self.sent: list[dict] = []
        self.handlers: list = []
        self.armed = False
        self.arm_ok = arm_ok
        self.mode = mode
        self.disarm_calls = 0

    def get_state(self):
        return SimpleNamespace(armed=self.armed, mode=self.mode)

    def arm(self, force: bool = False) -> None:
        if self.arm_ok:
            self.armed = True

    def disarm(self, force: bool = False) -> None:
        self.armed = False
        self.disarm_calls += 1

    def set_mode(self, mode: str) -> None:
        self.mode = mode

    def clear_rc_override(self) -> None:
        pass

    def add_handler(self, fn) -> None:
        self.handlers.append(fn)

    def remove_handler(self, fn) -> None:
        if fn in self.handlers:
            self.handlers.remove(fn)

    def send_command_int(self, **kwargs) -> None:
        self.sent.append(kwargs)


class ParseMotorListTest(unittest.TestCase):
    def test_all_defaults_to_one_based_range(self) -> None:
        self.assertEqual(parse_motor_list(None, count=4), [1, 2, 3, 4])
        self.assertEqual(parse_motor_list("all", count=4), [1, 2, 3, 4])

    def test_ranges_and_commas(self) -> None:
        self.assertEqual(parse_motor_list("1-3,5", count=8), [1, 2, 3, 5])
        self.assertEqual(parse_motor_list("5,1,3", count=8), [1, 3, 5])

    def test_zero_based_selection(self) -> None:
        self.assertEqual(parse_motor_list("0-2", count=4, index_base=0), [0, 1, 2])

    def test_out_of_range_rejected(self) -> None:
        with self.assertRaises(ValueError):
            parse_motor_list("9", count=8)
        with self.assertRaises(ValueError):
            parse_motor_list("0", count=8, index_base=1)


class MotorCommandTest(unittest.TestCase):
    def test_command_uses_board_order_and_percent(self) -> None:
        kw = motor_test_command(3, 12.5)
        self.assertEqual(kw["command"], 209)
        self.assertEqual(kw["param1"], 3.0)
        self.assertEqual(kw["param2"], MOTOR_TEST_THROTTLE_PERCENT)
        self.assertEqual(kw["param3"], 12.5)
        self.assertEqual(kw["y"], MOTOR_TEST_ORDER_BOARD)

    def test_plan_maps_user_motor_to_raw_index(self) -> None:
        plan = MotorTestPlan(motors=[1, 8])
        self.assertEqual(plan.raw_index(1), 0)
        self.assertEqual(plan.raw_index(8), 7)

    def test_plan_rejects_unsafe_rate(self) -> None:
        with self.assertRaises(ValueError):
            MotorTestPlan(motors=[1], rate_hz=2.0)

    def test_plan_rejects_bad_throttle(self) -> None:
        with self.assertRaises(ValueError):
            MotorTestPlan(motors=[1], throttle_pct=0.0)

    def test_power_maps_around_neutral(self) -> None:
        # ArduSub motor-test percent: 50 is neutral, forward > 50, reverse < 50.
        self.assertEqual(power_to_ardusub_pct(0.0), 50.0)
        self.assertEqual(power_to_ardusub_pct(10.0), 55.0)
        self.assertEqual(power_to_ardusub_pct(100.0), 100.0)
        self.assertEqual(power_to_ardusub_pct(10.0, reverse=True), 45.0)
        self.assertEqual(power_to_ardusub_pct(100.0, reverse=True), 0.0)

    def test_plan_reports_ardusub_throttle(self) -> None:
        forward = MotorTestPlan(motors=[1], throttle_pct=20.0)
        reverse = MotorTestPlan(motors=[1], throttle_pct=20.0, reverse=True)
        self.assertEqual(forward.ardusub_throttle_pct, 60.0)
        self.assertEqual(reverse.ardusub_throttle_pct, 40.0)


class BridgeCommandIntTest(unittest.TestCase):
    def test_bridge_sends_motor_test_via_command_int(self) -> None:
        from pilla.comms.mavlink_bridge import MAVLinkBridge

        class FakeMav:
            def __init__(self) -> None:
                self.calls = []

            def command_int_send(self, *args) -> None:
                self.calls.append(args)

        class FakeMaster:
            target_system = 1
            target_component = 1

            def __init__(self) -> None:
                self.mav = FakeMav()

        bridge = MAVLinkBridge({})
        bridge.master = FakeMaster()
        bridge.send_command_int(**motor_test_command(2, 7.5))

        args = bridge.master.mav.calls[0]
        self.assertEqual(args[0], 1)
        self.assertEqual(args[1], 1)
        self.assertEqual(args[3], 209)       # MAV_CMD_DO_MOTOR_TEST
        self.assertEqual(args[6], 2.0)       # param1: raw motor index
        self.assertEqual(args[7], 0.0)       # param2: percent throttle
        self.assertEqual(args[8], 7.5)       # param3: throttle
        self.assertEqual(args[10], 0)        # x: motor count (unused)
        self.assertEqual(args[11], 2)        # y: MOTOR_TEST_ORDER_BOARD


class RunMotorTestTest(unittest.TestCase):
    def test_spins_each_motor_then_disarms(self) -> None:
        bridge = FakeBridge()
        fake = FakeTime()
        plan = MotorTestPlan(motors=[1, 2], throttle_pct=10.0, duration_s=0.2, settle_s=0.1, rate_hz=10.0)
        rc = run_motor_test(
            bridge,
            plan,
            clock=fake.clock,
            sleep=fake.sleep,
            out=lambda _msg: None,
        )
        self.assertEqual(rc, 0)
        self.assertFalse(bridge.armed)
        self.assertGreaterEqual(bridge.disarm_calls, 1)
        self.assertGreater(len(bridge.sent), 0)

        # Active frames must run around ArduSub neutral (50), not full reverse.
        # 10% power -> ArduSub 55%.
        active = [kw for kw in bridge.sent if kw["param3"] > 50.0]
        self.assertTrue(any(kw["param1"] == 0.0 for kw in active))
        self.assertTrue(any(kw["param1"] == 1.0 for kw in active))
        self.assertTrue(all(abs(kw["param3"] - 55.0) < 1e-9 for kw in active))
        self.assertTrue(all(kw["y"] == MOTOR_TEST_ORDER_BOARD for kw in bridge.sent))

        # Tested outputs get neutral (50) on cleanup, never full reverse (0).
        neutral = [kw for kw in bridge.sent if kw["param3"] == 50.0]
        self.assertTrue(any(kw["param1"] == 0.0 for kw in neutral))
        self.assertTrue(any(kw["param1"] == 1.0 for kw in neutral))
        self.assertFalse(any(kw["param3"] == 0.0 for kw in bridge.sent))

    def test_auto_mode_switches_to_manual_when_disarmed(self) -> None:
        bridge = FakeBridge(mode="AUTO")
        fake = FakeTime()
        plan = MotorTestPlan(motors=[1], duration_s=0.1, settle_s=0.0)
        rc = run_motor_test(
            bridge,
            plan,
            clock=fake.clock,
            sleep=fake.sleep,
            out=lambda _msg: None,
        )
        self.assertEqual(rc, 0)
        self.assertEqual(bridge.mode, "MANUAL")

    def test_armed_autonomous_mode_is_refused(self) -> None:
        bridge = FakeBridge(mode="AUTO")
        bridge.armed = True
        fake = FakeTime()
        plan = MotorTestPlan(motors=[1], duration_s=0.1, settle_s=0.0)
        rc = run_motor_test(
            bridge,
            plan,
            clock=fake.clock,
            sleep=fake.sleep,
            out=lambda _msg: None,
        )
        self.assertEqual(rc, 2)
        self.assertEqual(bridge.sent, [])

    def test_arm_failure_stops_before_spinning(self) -> None:
        bridge = FakeBridge(arm_ok=False)
        fake = FakeTime()
        plan = MotorTestPlan(motors=[1], duration_s=0.1, settle_s=0.0)
        rc = run_motor_test(
            bridge,
            plan,
            clock=fake.clock,
            sleep=fake.sleep,
            out=lambda _msg: None,
        )
        self.assertEqual(rc, 2)
        self.assertEqual(bridge.sent, [])


if __name__ == "__main__":
    unittest.main()
