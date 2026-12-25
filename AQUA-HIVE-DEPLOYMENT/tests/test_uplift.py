from dataclasses import replace
import unittest

from aquahive.uplift import UpliftConfig, UpliftController, UpliftPhase, UpliftRequest, UpliftTelemetry


class UpliftTests(unittest.TestCase):
    def setUp(self):
        self.c = UpliftController(UpliftConfig(hardware_commissioned=True))
        self.armed = UpliftRequest(armed=True)
        self.start = replace(self.armed, start=True, allow_upper=True)
        self.off = UpliftTelemetry(0, 1.5, .25, 0, 0, 25, True, True)
        self.lower = replace(self.off, lower_valve_open=True, pressure_pa_gauge=22000, flow_m3_s=.00025)
        self.upper = replace(self.off, upper_valve_open=True, pressure_pa_gauge=9000, flow_m3_s=.00025)

    def step(self, t, data=None, request=None):
        return self.c.step(t, replace(data or self.off, timestamp_s=t), request or self.start)

    def begin(self):
        self.step(0, request=self.armed)
        pre = self.step(.1)
        self.assertEqual(pre.phase, UpliftPhase.LOWER_PREOPEN)
        self.assertFalse(pre.pump_enabled)
        self.assertTrue(pre.lower_valve_open)
        low = self.step(.2, self.lower)
        self.assertEqual(low.phase, UpliftPhase.LOWER)
        self.assertTrue(low.pump_enabled)

    def test_default_disabled_and_start_edge(self):
        self.assertAlmostEqual(self.c.required_pressure_pa_gauge(1.5), 17709.975)
        dis = UpliftController()
        self.assertFalse(dis.step(0, self.off, self.armed).pump_enabled)
        self.assertEqual(self.step(0).reason, "release_start_to_enable")
        self.begin_after_release()

    def begin_after_release(self):
        self.step(.05, request=self.armed)
        self.assertEqual(self.step(.1).phase, UpliftPhase.LOWER_PREOPEN)

    def test_two_layer_sequence_and_dwell_no_automatic_restart(self):
        self.begin()
        for i in range(3, 22):
            self.assertTrue(self.step(i / 10, self.lower).pump_enabled)
        up = self.step(2.3, self.lower)
        self.assertEqual(up.phase, UpliftPhase.UPPER_PREOPEN)
        self.assertFalse(up.pump_enabled)
        self.assertTrue(up.upper_valve_open)
        self.assertEqual(self.step(2.4, self.lower).phase, UpliftPhase.UPPER_PREOPEN)
        self.assertTrue(self.step(2.5, self.upper).pump_enabled)
        for i in range(26, 35):
            self.assertTrue(self.step(i / 10, self.upper).pump_enabled)
        off = self.step(3.6, self.upper)
        self.assertEqual(off.phase, UpliftPhase.DWELL)
        self.assertFalse(off.pump_enabled or off.upper_valve_open or off.lower_valve_open)
        for i in range(37, 67):
            self.step(i / 10)
        self.assertEqual(self.step(6.7).phase, UpliftPhase.COMPLETE)
        self.assertEqual(self.step(6.8).phase, UpliftPhase.COMPLETE)

    def test_missing_feedback_fault_and_reset_disarmed(self):
        self.step(0, request=self.armed)
        self.step(.1)
        for i in range(2, 6):
            self.assertFalse(self.step(i / 10).pump_enabled)
        out = self.step(.61)
        self.assertTrue(out.fault)
        self.assertEqual(out.reason, "valve_feedback_timeout")
        self.assertTrue(self.step(.7, request=replace(self.start, operator_reset=True)).fault)
        self.assertEqual(self.step(.8, request=UpliftRequest(operator_reset=True)).phase, UpliftPhase.IDLE)
        self.assertFalse(self.step(.9).pump_enabled)

    def test_reordered_open_feedback_latches_fault_before_lower_start(self):
        self.step(.10, request=self.armed)
        self.assertFalse(self.step(.20).pump_enabled)
        delayed = replace(self.lower, timestamp_s=.15)
        out = self.c.step(.30, delayed, self.start)
        self.assertEqual(out.reason, "out_of_order_telemetry")
        self.assertTrue(out.fault)
        self.assertFalse(out.pump_enabled or out.lower_valve_open or out.upper_valve_open)

    def test_lower_feedback_must_be_measured_strictly_after_open_command(self):
        self.step(.10, request=self.armed)
        self.c.step(.20, replace(self.off, timestamp_s=.10), self.start)
        for tick, stamp in ((.25, .15), (.30, .20)):
            out = self.c.step(tick, replace(self.lower, timestamp_s=stamp), self.start)
            self.assertEqual(out.phase, UpliftPhase.LOWER_PREOPEN)
            self.assertFalse(out.pump_enabled)
        out = self.c.step(.40, replace(self.lower, timestamp_s=.39), self.start)
        self.assertEqual(out.phase, UpliftPhase.LOWER)
        self.assertTrue(out.pump_enabled)

    def test_upper_does_not_accept_feedback_from_before_switch(self):
        self.begin()
        for i in range(3, 22):
            self.step(i / 10, self.lower)
        out = self.c.step(2.3, replace(self.lower, timestamp_s=2.29), self.start)
        self.assertEqual(out.phase, UpliftPhase.UPPER_PREOPEN)
        out = self.c.step(2.4, replace(self.upper, timestamp_s=2.295), self.start)
        self.assertEqual(out.phase, UpliftPhase.UPPER_PREOPEN)
        self.assertFalse(out.pump_enabled)
        self.assertTrue(self.c.step(2.5, replace(self.upper, timestamp_s=2.49), self.start).pump_enabled)

    def test_reused_pre_pump_flow_cannot_prove_delivery(self):
        self.begin()
        out = self.c.step(.25, replace(self.lower, timestamp_s=.20), self.start)
        self.assertTrue(out.pump_enabled)  # Still in the startup grace window.
        no_flow = replace(self.lower, flow_m3_s=0)
        for t in (.30, .45, .55):
            self.assertTrue(self.step(t, no_flow).pump_enabled)
        self.assertEqual(self.step(.61, no_flow).reason, "required_pressure_or_flow_not_proven")

    def test_changed_feedback_with_same_timestamp_faults(self):
        self.step(.10, request=self.armed)
        self.step(.20)
        out = self.c.step(.30, replace(self.lower, timestamp_s=.20), self.start)
        self.assertEqual(out.reason, "conflicting_telemetry_timestamp")
        self.assertFalse(out.pump_enabled)

    def test_dwell_requires_closure_feedback_newer_than_the_close_command(self):
        self.c = UpliftController(UpliftConfig(hardware_commissioned=True, valve_timeout_s=.15))
        self.begin()
        for i in range(3, 22):
            self.step(i / 10, self.lower)
        self.assertEqual(self.step(2.3, self.lower).phase, UpliftPhase.UPPER_PREOPEN)
        no_upper = replace(self.start, allow_upper=False)
        closed = replace(self.off, timestamp_s=2.39)
        self.assertEqual(self.c.step(2.4, closed, no_upper).phase, UpliftPhase.DWELL)
        out = self.c.step(2.56, closed, no_upper)
        self.assertEqual(out.reason, "valve_closure_not_confirmed_after_command")
        self.assertFalse(out.pump_enabled)

    def test_pressure_preflight(self):
        self.step(0, request=self.armed)
        out = self.step(.1, replace(self.off, lower_depth_m=4))
        self.assertEqual(out.reason, "lower_head_exceeds_pressure_limit")
        self.assertFalse(out.pump_enabled or out.lower_valve_open or out.upper_valve_open)

    def test_flow_lost_after_being_proven(self):
        self.begin()
        self.step(.3, self.lower)
        out = self.step(.4, replace(self.lower, flow_m3_s=0))
        self.assertEqual(out.reason, "required_pressure_or_flow_not_proven")
        self.assertFalse(out.pump_enabled)

    def test_lease_timeout_is_latched(self):
        self.begin()
        out = self.step(.5, self.lower)
        self.assertEqual(out.reason, "command_lease_expired")
        self.assertTrue(self.step(.6, self.lower).fault)

    def test_estop_and_bad_timestamp_stop(self):
        self.begin()
        out = self.c.step(.3, replace(self.lower, timestamp_s=0), self.start)
        self.assertTrue(out.fault)
        self.assertFalse(out.pump_enabled)
        other = UpliftController()
        self.assertTrue(other.step(0, self.off, UpliftRequest(estop=True)).fault)

    def test_no_upper_without_surface_evidence(self):
        self.begin()
        for i in range(3,22):
            self.step(i / 10, self.lower)
        out = self.step(2.3, replace(self.lower, surface_present=False))
        self.assertEqual(out.phase, UpliftPhase.DWELL)
        self.assertFalse(out.pump_enabled or out.upper_valve_open)

    def test_no_delivery_within_startup_window_faults(self):
        self.begin()
        low_flow = replace(self.lower, flow_m3_s=0)
        for t in (.3, .4, .5):
            self.assertTrue(self.step(t, low_flow).pump_enabled)
        self.assertEqual(self.step(.61, low_flow).reason, "required_pressure_or_flow_not_proven")

    def test_dwell_detects_failed_valve_closure(self):
        self.begin()
        low = replace(self.lower, surface_present=False)
        for i in range(3, 22):
            self.step(i / 10, low)
        self.assertEqual(self.step(2.3, low).phase, UpliftPhase.DWELL)
        for i in range(24, 28):
            self.step(i / 10, low)
        self.assertEqual(self.step(2.81, low).reason, "valve_failed_to_close")

    def test_pressure_or_wrong_valve_trips_running_stage(self):
        self.begin()
        out = self.step(.3, replace(self.lower, pressure_pa_gauge=35000))
        self.assertEqual(out.reason, "pressure_outside_envelope")
        self.c = UpliftController(UpliftConfig(hardware_commissioned=True))
        self.begin()
        out = self.step(.3, replace(self.lower, upper_valve_open=True))
        self.assertEqual(out.reason, "valve_position_lost")
        self.assertFalse(out.pump_enabled)


if __name__ == "__main__":
    unittest.main()
