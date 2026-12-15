"""Synthetic USV controller regressions; no actuators or sockets."""
from dataclasses import replace
from math import pi
import unittest

from aquahive.usv import (CurrentSample, Peer, UsvAssignment, UsvConfig,
                          UsvController, UsvPose, UsvSafety)


class UsvTests(unittest.TestCase):
    def setUp(self):
        self.c = UsvController()
        self.pose = UsvPose(10.0, (27.0, 17.0), (0.0, 0.0), 0.0, 0.0)
        self.assignment = UsvAssignment(10.0, (27.0, 17.0), (31.0, 17.0), True, 11.0)
        self.good = UsvSafety(10.0, True, False, False, 24.0, True, True)
        self.current = CurrentSample(10.0, (0.0, 0.0))

    def get(self, pose=None, assignment=None, safety=None, current=None, peers=()):
        return self.c.step(10.0, pose or self.pose, assignment or self.assignment,
                           safety or self.good, current=current, peers=peers)

    def check_stop(self, output, reason):
        self.assertFalse(output.enabled)
        self.assertEqual(output.reason, reason)
        self.assertEqual((output.port_n, output.starboard_n, output.nozzle_rad,
                          output.jet_flow_m3_s), (0., 0., 0., 0.))

    def test_jet_reaction_balanced_along_heading_in_still_water(self):
        out = self.get(current=self.current)
        self.assertTrue(out.enabled)
        self.assertEqual(out.jet_flow_m3_s, .003)
        self.assertAlmostEqual(out.port_n + out.starboard_n, 4.575411769, places=8)
        self.assertEqual(out.port_n, out.starboard_n)

    def test_safety_default_and_faults(self):
        self.check_stop(self.get(safety=UsvSafety(10.0)), "estop_or_flood")
        self.check_stop(self.get(safety=replace(self.good, flooded=True)), "estop_or_flood")
        self.check_stop(self.get(safety=replace(self.good, armed=False)), "not_armed_or_navigation_blocked")
        self.check_stop(self.get(safety=replace(self.good, obstacle_clear=False)), "not_armed_or_navigation_blocked")
        self.check_stop(self.get(safety=replace(self.good, battery_v=20.9)), "low_or_invalid_battery")
        self.check_stop(self.get(safety=replace(self.good, stamp_s=9.5)), "stale_safety")

    def test_time_limits_and_invalid_pose(self):
        self.check_stop(self.get(pose=replace(self.pose, stamp_s=10.1)), "stale_or_invalid_pose")
        self.check_stop(self.get(pose=replace(self.pose, yaw_rad=float("nan"))), "stale_or_invalid_pose")
        self.check_stop(self.get(assignment=replace(self.assignment, stamp_s=8.49)), "missing_or_stale_assignment")
        self.check_stop(self.get(assignment=replace(self.assignment, valid_until_s=10.0)), "expired_assignment")
        self.check_stop(self.c.step(10., self.pose, None, self.good), "missing_or_stale_assignment")

    def test_geofence_priority_and_invalid_destination(self):
        pose = replace(self.pose, xy_m=(4., 17.), velocity_m_s=(-1., 0.))
        self.check_stop(self.get(pose=pose, current=self.current), "geofence")
        self.check_stop(self.get(assignment=replace(self.assignment, station_m=(51., 17.))),
                        "invalid_or_outside_station")

    def test_closing_peer_priority_at_station_overrides_jet(self):
        peer = Peer(10., (33., 17.), (-1., 0.))
        self.check_stop(self.get(current=self.current, peers=(peer,)), "peer_clearance")
        away = replace(peer, velocity_m_s=(1., 0.))
        self.assertEqual(self.get(current=self.current, peers=(away,)).jet_flow_m3_s, .003)
        stale = replace(away, stamp_s=9.)
        self.check_stop(self.get(current=self.current, peers=(stale,)), "stale_or_invalid_peer")

    def test_current_validity_and_nozzle_limits(self):
        self.assertEqual(self.get().jet_flow_m3_s, 0.)
        self.assertEqual(self.get(current=CurrentSample(8., (0., 0.))).reason, "current_unavailable")
        self.assertEqual(self.get(current=CurrentSample(10., (.0, .25))).jet_flow_m3_s, .003)
        side = replace(self.assignment, aim_m=(27., 21.))
        self.assertEqual(self.get(assignment=side, current=self.current).jet_flow_m3_s, 0.)
        self.check_stop(self.get(current=CurrentSample(10., (0., .61))), "current_outside_operating_envelope")

    def test_turn_and_surge_mix_respects_asymmetric_limits(self):
        pose = replace(self.pose, yaw_rad=pi, yaw_rate_rad_s=1.0, velocity_m_s=(-2., 0.))
        out = self.get(pose=pose, assignment=UsvAssignment(10., (31., 17.)), current=self.current)
        self.assertTrue(out.enabled)
        self.assertNotEqual(out.port_n, out.starboard_n)
        for thrust in (out.port_n, out.starboard_n):
            self.assertGreaterEqual(thrust, -35.)
            self.assertLessEqual(thrust, 50.)

    def test_unusable_configuration_cannot_arm(self):
        with self.assertRaises(ValueError):
            UsvConfig(nozzle_margin_rad=1.2)
        with self.assertRaises(ValueError):
            UsvConfig(bounds_m=(0, 0, 2, 2))


if __name__ == "__main__":
    unittest.main()
