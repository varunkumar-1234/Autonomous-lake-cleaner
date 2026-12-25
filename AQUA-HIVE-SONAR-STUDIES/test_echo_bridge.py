"""Synthetic controls: a weak bridge can change geometry, not material."""
import unittest

from motion_adapter import (
    Gate, Pose, PoseSeries, RasterCalibration, RgbFix, RgbFrame,
    compare_raster, corroborate,
)


class EchoBridgeTests(unittest.TestCase):
    def contacts(self, bridge):
        poses = PoseSeries((Pose(0, 0, 0, 1.0), Pose(0, 0, 0, 1.5)), max_gap_s=0.6)
        pairs = compare_raster(
            [[1.0, 1.0, bridge, 1.0, 1.0]], sensor_id="synthetic-sonar",
            scan_timestamp_s=1.2, ray_timestamps_s=(1.0, 1.1, 1.2, 1.3, 1.4),
            poses=poses, calibration=RasterCalibration(2.0, .05, -.2, .1, .4),
        )
        return tuple(p.contact for p in pairs)

    def test_weak_above_threshold_bridge_merges_two_returns(self):
        self.assertEqual(len(self.contacts(.39)), 2)
        merged, = self.contacts(.41)
        left, right = self.contacts(.39)
        self.assertEqual(merged.cell_count, 5)
        self.assertLess(left.north_m, merged.north_m)
        self.assertLess(merged.north_m, right.north_m)
        self.assertAlmostEqual(merged.north_m, 0.)
        self.assertEqual((merged.material, merged.confidence), ("unknown", 0.))

    def test_merged_centroid_cannot_relabel_acoustic_contact(self):
        merged, = self.contacts(.41)
        fix = RgbFix("synthetic-rgb", merged.east_m, merged.north_m, .04, "plastic", .99)
        frame = RgbFrame("rgb", 1.2, (fix,))
        outcome, = corroborate((merged,), (frame,), Gate(.25, .2, 0.))
        self.assertEqual(outcome.status, "rgb_corroborated")
        self.assertEqual(outcome.rgb_fix, fix)
        self.assertEqual((outcome.contact.material, outcome.contact.confidence), ("unknown", 0.))

    def test_fresh_centroid_is_not_enough_when_ray_support_is_stale(self):
        merged, = self.contacts(.41)
        fix = RgbFix("synthetic-rgb", merged.east_m, merged.north_m, .04, "plastic", .99)
        frame = RgbFrame("rgb", 1.2, (fix,))
        outcome, = corroborate((merged,), (frame,), Gate(.1, .2, 0.))
        self.assertEqual(outcome.status, "outside_time_gate")
        self.assertIsNone(outcome.rgb_fix)
