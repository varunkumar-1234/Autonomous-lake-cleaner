from dataclasses import replace
from math import atan, pi, tan
import unittest

from aquahive.detection import (CameraCalibration, DetectionTracker, Observation, Pose,
                                RgbDetection, SonarDetection, camera_observation,
                                sonar_observation)


class DetectionTests(unittest.TestCase):
    def test_camera_waterline_and_rotated_pose(self):
        pose = Pose(20, 30, pi / 2, 2)
        c = CameraCalibration()
        row = c.cy_px + c.fy_px * tan(atan(1.45 / 5) - .28)
        box = RgbDetection("cam", "box", 2, 630, row - 10, 649, row, "plastic", .95)
        out = camera_observation(box, pose)
        self.assertIsNotNone(out)
        self.assertAlmostEqual(out.east_m, 20)
        self.assertAlmostEqual(out.north_m, 35.1)
        self.assertGreater(out.sigma_m, 0.1)
        self.assertIsNone(camera_observation(box, replace(pose, timestamp_s=2.1)))
        self.assertIsNone(camera_observation(replace(box, bottom_px=719), pose))
        self.assertIsNone(camera_observation(replace(box, top_px=100, bottom_px=120), pose))

    def test_sonar_position_and_no_material_authority(self):
        pose = Pose(0, 0, pi / 2, 5)
        ping = SonarDetection("sonar", "ping", 5, 4., pi / 2, .2, .03)
        obs = sonar_observation(ping, pose)
        self.assertAlmostEqual(obs.east_m, -4)
        self.assertAlmostEqual(obs.north_m, 0)
        self.assertEqual(obs.material, "unknown")
        t = DetectionTracker()
        self.assertEqual(t.update([replace(obs, material="plastic", confidence=.99)], 5), ())
        self.assertEqual(t.update([replace(obs, timestamp_s=5.1, confidence=.99,
                                          material="plastic")], 5.1), ())
        self.assertIsNone(sonar_observation(replace(ping, horizontal_range_m=20.), pose))

    @staticmethod
    def row(t, key, x=2., material="plastic", sigma=.2, confidence=.9):
        return Observation("camera", key, t, x, 1., sigma, material, confidence)

    def test_chronology_duplicate_best_estimate_and_aging(self):
        t = DetectionTracker()
        original = self.row(.1, "a")
        self.assertEqual(t.update([original, original], .3), ())
        better = self.row(.4, "b", x=2.1, sigma=.1)
        worse = self.row(.4, "c", x=2.4, sigma=.4)
        tracks = t.update([worse, better], .5)
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracks[0].hits, 2)
        self.assertAlmostEqual(tracks[0].east_m, 2.1)
        self.assertEqual(t.update([self.row(.4, "d", x=2.2, sigma=.05)], .6), tracks)
        self.assertEqual(t.update([], 2.), ())
        self.assertEqual(t.update([], 4.), ())
        self.assertFalse(t.tracks)

    def test_not_plastic_not_dispatchable_and_bad_samples_rejected(self):
        for material, confidence in (("fish", .99), ("wood", .99), ("mixed", .99),
                                    ("unknown", .99), ("plastic", .3)):
            t = DetectionTracker()
            rows = [self.row(x, str(x), material=material, confidence=confidence) for x in [0., .2]]
            self.assertEqual(t.update(rows, .2), ())
        t = DetectionTracker()
        rows = [self.row(0, "old"), self.row(3, "future"),
                self.row(2, "nan", x=float("nan")), self.row(2., "uncertain", sigma=5.)]
        self.assertEqual(t.update(rows, 2.), ())
        self.assertEqual(t.rejected, 4)

    def test_same_frame_does_not_confirm(self):
        t = DetectionTracker()
        self.assertEqual(t.update([self.row(.2, "a"), self.row(.2, "b")], .2), ())
        self.assertEqual(t.update([self.row(.24, "c")], .24), ())
        self.assertEqual(len(t.update([self.row(.4, "d")], .4)), 1)


if __name__ == "__main__":
    unittest.main()
