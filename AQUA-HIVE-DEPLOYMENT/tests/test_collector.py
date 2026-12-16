import unittest

from aquahive.collector import (
    CollectorConfig, CollectorController, CollectorEvent, CollectorSensors,
)


def telemetry(t, **kw):
    return CollectorSensors(**dict(stamp_s=t, flow_m3_s=0., intake_wet=True,
                                   bin_mass_kg=0., jammed=False, estop=False,
                                   interlock_ok=True, gate_open=False) | kw)


def arm(c):
    first = c.step(0., telemetry(0.), enable=True)
    opening = c.step(.1, telemetry(.1, flow_m3_s=.026), enable=True)
    ready = c.step(.2, telemetry(.2, flow_m3_s=.026, gate_open=True), enable=True)
    return first, opening, ready


class CollectorTests(unittest.TestCase):
    def test_measured_flow_and_open_feedback(self):
        c = CollectorController()
        start, opening, ready = arm(c)
        self.assertEqual((start.pump_on, start.gate_open, start.ready), (True, False, False))
        self.assertEqual((opening.pump_on, opening.gate_open, opening.ready), (True, True, False))
        self.assertEqual(ready.state, "ready")
        self.assertTrue(ready.ready)
        self.assertFalse(c.step(.3, telemetry(.3, flow_m3_s=.026, gate_open=True)).pump_on)

    def test_direction_and_unique_verified_capture(self):
        c = CollectorController()
        arm(c)

        def send(t, s, kind, item="track1"):
            return c.step(t, telemetry(t, flow_m3_s=.026, gate_open=True), enable=True,
                          event=CollectorEvent(s, item, kind))

        self.assertEqual(send(.3, .3, "inner").entries, 0)
        self.assertEqual(send(.4, .4, "retained").captures, 0)
        self.assertEqual(send(.5, .5, "outer").entries, 0)
        self.assertEqual(send(.6, .5, "inner").entries, 0)
        self.assertEqual(send(.7, .7, "inner").entries, 1)
        self.assertEqual(send(.8, .8, "inner").captures, 0)
        self.assertEqual(send(.9, .9, "retained").captures, 1)
        final = send(1., 1., "retained")
        self.assertEqual((final.entries, final.captures), (1, 1))

    def test_stale_fault_no_restart_or_unsafe_reset(self):
        c = CollectorController()
        arm(c)
        c.step(.35, telemetry(.2, flow_m3_s=.026, gate_open=True), enable=True)
        failed = c.step(.51, telemetry(.2, flow_m3_s=.026, gate_open=True), enable=True)
        self.assertEqual(failed.fault, "invalid_or_stale_telemetry")
        self.assertFalse(failed.pump_on or failed.gate_open or failed.ready)
        self.assertFalse(c.step(.9, telemetry(.9), enable=True).pump_on)
        self.assertFalse(c.step(1., telemetry(1.), enable=True, reset=True).pump_on)
        self.assertEqual(c.step(1.1, telemetry(1.1), reset=True).state, "disarmed")
        self.assertTrue(c.step(1.2, telemetry(1.2), enable=True).pump_on)

    def test_fault_inputs(self):
        cases = (("estop", {"estop": True}), ("jam", {"jammed": True}),
                 ("dry_intake", {"intake_wet": False}), ("full", {"bin_mass_kg": 4.}),
                 ("interlock", {"interlock_ok": False}), ("reverse_flow", {"flow_m3_s": -.01}),
                 ("excess_flow", {"flow_m3_s": .04}), ("flow_lost", {"flow_m3_s": .01}),
                 ("gate_feedback_lost", {"gate_open": False}))
        for expected, changes in cases:
            with self.subTest(fault=expected):
                c = CollectorController()
                arm(c)
                kw = {"flow_m3_s": .026, "gate_open": True} | changes
                out = c.step(.3, telemetry(.3, **kw), enable=True)
                self.assertEqual(out.fault, expected)
                self.assertFalse(out.ready or out.pump_on or out.gate_open)

    def test_timeouts(self):
        c = CollectorController(CollectorConfig(max_age_s=.8, prime_timeout_s=.5, gate_timeout_s=.5))
        c.step(0., telemetry(0.), enable=True)
        self.assertEqual(c.step(.5, telemetry(.5), enable=True).fault, "prime_timeout")
        c = CollectorController(CollectorConfig(max_age_s=.8, gate_timeout_s=.5))
        c.step(0., telemetry(0.), enable=True)
        c.step(.1, telemetry(.1, flow_m3_s=.026), enable=True)
        self.assertEqual(c.step(.7, telemetry(.7, flow_m3_s=.026), enable=True).fault, "gate_did_not_open")

    def test_control_gap_latches_even_with_fresh_telemetry(self):
        c = CollectorController()
        arm(c)
        out = c.step(1.0, telemetry(1.0, flow_m3_s=.026, gate_open=True), enable=True)
        self.assertEqual(out.fault, "control_gap")
        self.assertFalse(out.ready or out.pump_on or out.gate_open)

    def test_old_event_and_disarm_clear_pending(self):
        c = CollectorController()
        arm(c)
        for t, kind in ((.3, "outer"), (.4, "inner")):
            c.step(t, telemetry(t, flow_m3_s=.026, gate_open=True), enable=True,
                   event=CollectorEvent(t, "a", kind))
        self.assertEqual(c.step(.5, telemetry(.5)).entries, 1)
        c.step(.6, telemetry(.6), enable=True)
        c.step(.7, telemetry(.7, flow_m3_s=.026), enable=True)
        c.step(.8, telemetry(.8, flow_m3_s=.026, gate_open=True), enable=True)
        out = c.step(.9, telemetry(.9, flow_m3_s=.026, gate_open=True), enable=True,
                     event=CollectorEvent(.9, "a", "retained"))
        self.assertEqual((out.entries, out.captures), (1, 0))
