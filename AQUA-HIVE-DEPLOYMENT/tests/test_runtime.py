from copy import deepcopy
import json
from pathlib import Path
import runpy
import subprocess
import sys
import unittest

from aquahive.lease import LeaseGuard, Permit
from aquahive.runtime import ShadowRuntime, Settings
from aquahive.uplift import UpliftConfig
from aquahive.wire import reads

ROOT = Path(__file__).resolve().parents[1]
frames = runpy.run_path(str(ROOT / "examples/demo_frames.py"))["frames"]


def runtime(fleet=("usv-01",)):
    return ShadowRuntime(Settings(fleet_ids=fleet, uplift_center_m=(34, 12)),
        uplift=UpliftConfig(hardware_commissioned=True, lower_pulse_s=.6, upper_pulse_s=.5, dwell_s=.5))


class RuntimeTests(unittest.TestCase):
    def test_complete_cli_demo_collects_and_interlocks_without_actuating(self):
        output = subprocess.run([sys.executable, "-B", "-m", "aquahive.runtime", "--config",
                                 "examples/shadow_config.json"],
                               input="".join(json.dumps(x)+"\n" for x in frames()), text=True,
                               capture_output=True, check=True, cwd=ROOT)
        rows = [json.loads(x) for x in output.stdout.splitlines()]
        self.assertEqual(len(rows), 24)
        self.assertTrue(all(x["status"]=="shadow" and x["actuate"] is False for x in rows))
        self.assertFalse(rows[0]["eligible_tracks"])
        self.assertEqual(rows[1]["assignments"][0]["role"], "isolate")
        self.assertEqual(rows[1]["usvs"]["usv-01"]["jet_flow_m3_s"], .003)
        self.assertTrue(rows[2]["collector"]["ready"])
        self.assertEqual(rows[5]["collector"]["entries"], 1)
        self.assertEqual(rows[5]["collector"]["captures"], 0)
        self.assertEqual(rows[8]["collector"]["captures"], 1)
        self.assertTrue(any(x["uplift"]["phase"]=="upper" and x["uplift"]["pump_enabled"] for x in rows))
        self.assertTrue(any(x["uplift"]["phase"]=="complete" for x in rows))
        self.assertFalse(rows[-1]["uplift"]["pump_enabled"])
        self.assertFalse(rows[-1]["collector"]["pump_on"])
        self.assertFalse(rows[-1]["usvs"]["usv-01"]["enabled"])

    def test_bad_fields_or_reordered_tick_emit_latched_safe(self):
        stream = iter(frames())
        x = next(stream)
        rt = runtime()
        self.assertEqual(rt.step(x)["status"], "shadow")
        self.assertEqual(rt.step(x)["status"], "fault")
        self.assertEqual(rt.step(next(stream))["reason"], "session_latched_off")
        y = deepcopy(x)
        y["permit"]["enabled"] = 1
        self.assertEqual(runtime().step(y)["status"], "fault")
        with self.assertRaises(ValueError):
            reads('{"a":1,"a":2}')
        with self.assertRaises(ValueError):
            reads('{"a":NaN}')

    def test_missing_station_does_not_resume_old_state(self):
        stream = iter(frames())
        rt = runtime()
        self.assertTrue(rt.step(next(stream))["collector"]["pump_on"])
        x = next(stream)
        del x["collector"]
        out = rt.step(x)
        self.assertEqual(out["status"], "fault")
        self.assertFalse(out["collector"]["pump_on"])
        self.assertFalse(out["uplift"]["pump_enabled"])

    def test_unpositioned_or_blocked_uplift_zone_inhibits_air(self):
        for center in (None, (14, 17)):
            rt = ShadowRuntime(Settings(uplift_center_m=center),
                  uplift=UpliftConfig(hardware_commissioned=True))
            rows = [rt.step(x) for x in list(frames())[:4]]
            self.assertTrue(all(not row["uplift"]["pump_enabled"] for row in rows))
            self.assertNotEqual(rows[1]["uplift"]["phase"], "lower")
            self.assertFalse(rows[1]["uplift"]["lower_valve_open"])

    def test_rgb_wire_requires_provisioning_and_projects_contact(self):
        x = list(frames())[0]
        x["observations"], x["sonar"] = [], []
        x["rgb"] = [{"detection": {"sensor_id": "r", "detection_id": "1", "timestamp_s": 0.,
                                 "left_px": 620., "right_px": 660., "top_px": 390.,
                                 "bottom_px": 420., "material": "plastic", "confidence": .95},
                     "pose": {"east_m": 14., "north_m": 17., "yaw_rad": 0., "timestamp_s": 0.}}]
        self.assertEqual(ShadowRuntime().step(x)["status"], "fault")
        rt = ShadowRuntime(cameras={"r": {}})
        self.assertEqual(rt.step(x)["status"], "shadow")
        self.assertEqual(len(rt.tracker.tracks), 1)
        self.assertGreater(next(iter(rt.tracker.tracks.values())).east_m, 14)

    def test_unknown_never_dispatches_and_stale_permit_cuts_outputs(self):
        rt = runtime()
        seq = list(frames())
        for frame in seq[:3]:
            frame["observations"][0]["material"] = "unknown"
            self.assertFalse(rt.step(frame)["eligible_tracks"])
        x = seq[3]
        x["permit"]["stamp_s"] = 0.
        out = rt.step(x)
        self.assertFalse(out["demo_enabled"])
        self.assertFalse(out["collector"]["pump_on"])
        self.assertFalse(out["uplift"]["pump_enabled"])
        self.assertFalse(out["usvs"]["usv-01"]["enabled"])

    def test_verified_station_retention_can_retire_an_explicit_handoff_track(self):
        rt = runtime()
        out = None
        for x in list(frames())[:9]:
            x["observations"][0]["east_m"] = 45.
            if x["now_s"] == .3:
                self.assertEqual(out["handoff_track_ids"], ["1"])
                x["collector"]["handoff_track_id"] = 1
            out = rt.step(x)
        self.assertEqual(out["collector"]["captures"], 1)
        self.assertEqual(out["retired_capture_track_id"], 1)
        self.assertFalse(out["eligible_tracks"])
        self.assertEqual(out["handoff_track_ids"], [])

    def test_roster_absence_is_protocol_fault(self):
        rt = runtime(("usv-01", "usv-02"))
        out = rt.step(next(frames()))
        self.assertEqual(out["status"], "fault")
        self.assertFalse(out["usvs"]["usv-02"]["enabled"])


class LeaseTests(unittest.TestCase):
    def test_pause_requires_local_new_session(self):
        good = Permit(True, True, False)
        g = LeaseGuard("vessel")
        self.assertFalse(g.arm("s1", 0., Permit()))
        self.assertTrue(g.arm("s1", 0., good))
        self.assertTrue(g.accept(recipient="vessel", session="s1", sequence=0,
                                 issued_s=0., expires_s=.2, now_s=.01, permit=good))
        self.assertTrue(g.active(.199, good))
        self.assertFalse(g.active(.2, good))
        self.assertFalse(g.arm("s1", .2, good))
        self.assertTrue(g.arm("s2", .3, good))
        self.assertFalse(g.accept(recipient="vessel", session="s1", sequence=1,
                                  issued_s=.3, expires_s=.5, now_s=.31, permit=good))

    def test_oversize_wrong_recipient_and_replay_are_rejected(self):
        good = Permit(True, True, False)
        def send(g, **kw):
            values = dict(recipient="vessel", session="s1", sequence=0, issued_s=1.,
                          expires_s=1.2, now_s=1.01, permit=good)
            values.update(kw)
            return g.accept(**values)
        for fault in [{"recipient": "other"}, {"expires_s": 1.4}, {"sequence": True}, {"issued_s": 1.1}]:
            g = LeaseGuard("vessel")
            self.assertTrue(g.arm("s1", 1., good))
            self.assertFalse(send(g, **fault))
        g = LeaseGuard("vessel")
        self.assertTrue(g.arm("s1", 1., good))
        self.assertTrue(send(g))
        self.assertFalse(send(g))
        self.assertFalse(g.active(1.02, good))


if __name__ == "__main__":
    unittest.main()
