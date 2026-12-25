import unittest

import numpy as np

from motion_adapter import Pose, PoseSeries
from simulate import EPOCH_S, NOISE, POSE_S, SCAN_S, errors, interpolate, paired_draws, vessel


class SweepTests(unittest.TestCase):
    def test_frozen_start_mid_and_end_bounds_at_both_scan_edges(self):
        draws = paired_draws(2, 12)
        draws["t"][:] = (0., SCAN_S)
        stats = errors(draws, .30, 0., 0., NOISE["ideal"])
        np.testing.assert_allclose(stats["start_at_ray"], [[0., 0.], [-1.026, 0.]], atol=1e-12)
        np.testing.assert_allclose(stats["mid_at_ray"], [[.513, 0.], [-.513, 0.]], atol=1e-12)
        np.testing.assert_allclose(stats["end_at_ray"], [[1.026, 0.], [0., 0.]], atol=1e-12)
        np.testing.assert_allclose(stats["timed_at_ray"], 0., atol=1e-12)

    def test_sweep_interpolation_matches_adapter_on_noisy_pose_history(self):
        d = paired_draws(20, 18)
        track = vessel(POSE_S, .30, 15.) + d["pose"] * (0.08, .08, .02)
        track[:, :, 2] += 3.
        track[:, :, 2] = (track[:, :, 2] + np.pi) % (2 * np.pi) - np.pi
        actual = interpolate(track, d["t"])
        for row, t, poses in zip(actual, d["t"], track):
            history = PoseSeries(tuple(Pose(*p, EPOCH_S + stamp) for p, stamp in zip(poses, POSE_S)),
                                 max_gap_s=.12)
            expected = history.at(EPOCH_S + t)
            np.testing.assert_allclose(row[:2], [expected.east_m, expected.north_m], atol=1e-12)
            np.testing.assert_allclose(np.cos(row[2]), np.cos(expected.yaw_rad), atol=1e-12)
            np.testing.assert_allclose(np.sin(row[2]), np.sin(expected.yaw_rad), atol=1e-12)

    def test_drift_changes_snapshot_error_without_changing_acquisition_error(self):
        draws = paired_draws(100, 18)
        static = errors(draws, .30, 15., 0., NOISE["ideal"])
        moving = errors(draws, .30, 15., .60, NOISE["ideal"])
        np.testing.assert_array_equal(moving["timed_at_ray"], static["timed_at_ray"])
        self.assertGreater(np.linalg.norm(moving["timed_at_mid_hold"], axis=1).max(), 1.)
        np.testing.assert_allclose(moving["timed_at_mid_known_drift"], static["timed_at_ray"],
                                   atol=1e-12)


if __name__ == "__main__":
    unittest.main()
