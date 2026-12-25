from dataclasses import replace
import math
import random
import unittest

from motion_adapter import (
    Contact, Drift, Gate, Pose, PoseSeries, RasterCalibration, RgbFix, RgbFrame, SonarMount,
    compare_raster, corroborate, deployment_rgb_frame, project,
)

try:
    from aquahive.detection import CameraCalibration, RgbDetection, sonar_observation
    from aquahive.inference import sonar_raster_contacts
except ModuleNotFoundError as exc:
    if exc.name != "aquahive":
        raise
    HAVE_DEPLOYMENT = False
else:
    HAVE_DEPLOYMENT = True


def contact(**kw):
    fields = dict(sensor_id="sonar", detection_id="contact", timestamp_s=3.,
                  first_ray_s=2.96, last_ray_s=3.04, east_m=2., north_m=1.,
                  sigma_m=.04, cell_count=3)
    return Contact(**(fields | kw))


def fix(**kw):
    fields = dict(detection_id="rgb", east_m=2., north_m=1., sigma_m=.04,
                  material="plastic", confidence=.91)
    return RgbFix(**(fields | kw))


class PoseTests(unittest.TestCase):
    def test_interpolates_position_and_shortest_wrapped_yaw(self):
        poses = PoseSeries((Pose(0, 0, math.radians(179), 1., .02),
                            Pose(2, 6, math.radians(-179), 3., .04)), max_gap_s=2.)
        pose = poses.at(2.)
        self.assertEqual((pose.east_m, pose.north_m, pose.timestamp_s), (1., 3., 2.))
        self.assertAlmostEqual(abs(pose.yaw_rad), math.pi)
        self.assertEqual(pose.position_sigma_m, .04)
        self.assertEqual(poses.at(3.).north_m, 6.)

    def test_rejects_missing_duplicate_and_invalid_pose(self):
        left, right = Pose(0, 0, 0, 1.), Pose(1, 0, 0, 2.)
        poses = PoseSeries((left, right), max_gap_s=.2)
        for stamp in (0., 1.5, 3., float("nan")):
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                poses.at(stamp)
        with self.assertRaises(ValueError):
            PoseSeries((left, left), max_gap_s=1.)
        with self.assertRaises(ValueError):
            PoseSeries((replace(right, yaw_sigma_rad=-1),), max_gap_s=1.)

    def test_applies_mount_then_vessel_rotation(self):
        east, north = project(Pose(4, 5, math.pi / 2, 1), 2., 0.,
                              SonarMount(1., .5, math.pi / 2))
        self.assertAlmostEqual(east, 1.5)
        self.assertAlmostEqual(north, 6.)


class RasterTests(unittest.TestCase):
    def setUp(self):
        self.poses = PoseSeries((Pose(0, 0, 0, 1.), Pose(1.026, 0, 0, 4.42)), max_gap_s=4.)
        self.c = RasterCalibration(2., .05, -.02, .02, .4)

    def test_end_ray_misplaced_by_full_travel_with_start_timestamp(self):
        result, = compare_raster(
            [[0., 1., 0.], [0., .8, 0.]], sensor_id="s", scan_timestamp_s=1.,
            ray_timestamps_s=(2.71, 4.42, 1.), poses=self.poses, calibration=self.c)
        self.assertAlmostEqual(result.contact.east_m - result.frozen_east_m, 1.026)
        self.assertEqual(result.contact.timestamp_s, 4.42)
        self.assertEqual((result.contact.material, result.contact.confidence), ("unknown", 0.))

    def test_weighted_support_and_cartesian_centroid(self):
        result, = compare_raster(
            [[1., .5, 0.]], sensor_id="s", scan_timestamp_s=2.71,
            ray_timestamps_s=(1., 4.42, 2.71), poses=self.poses, calibration=self.c)
        c = result.contact
        self.assertEqual((c.first_ray_s, c.last_ray_s), (1., 4.42))
        self.assertAlmostEqual(c.timestamp_s, 1. + 3.42 / 3)
        expect_e = (2 * math.cos(-.02) + .5 * (1.026 + 2)) / 1.5
        self.assertAlmostEqual(c.east_m, expect_e)
        self.assertGreater(c.sigma_m, 0.)

    def test_no_sector_wrap_and_nonfinite_intensity_ignored(self):
        result = compare_raster(
            [[1., float("nan"), 1.]], sensor_id="s", scan_timestamp_s=2.71,
            ray_timestamps_s=(1., 2.71, 4.42), poses=self.poses, calibration=self.c)
        self.assertEqual(result, ())

    def test_rejects_ragged_raster_duplicate_times_and_pose_dropout(self):
        kwargs = dict(sensor_id="s", scan_timestamp_s=2.71, poses=self.poses, calibration=self.c)
        for data, times in (([[1., 1.], [1.]], (1., 2.71)),
                            ([[1., 1.]], (1., 1.)), ([[1., 1.]], (1., 4.43))):
            with self.subTest(data=data, times=times), self.assertRaises(ValueError):
                compare_raster(data, ray_timestamps_s=times, **kwargs)


class RgbTests(unittest.TestCase):
    gate = Gate(.10, .45, .30)

    def test_positive_match_keeps_sonar_unknown_and_rgb_evidence_separate(self):
        c = contact()
        frame = RgbFrame("good", 3.02, (fix(),))
        match, = corroborate([c], [RgbFrame("late", 3.4, (fix(),)), frame], self.gate)
        self.assertEqual(match.status, "rgb_corroborated")
        self.assertEqual((match.frame_id, match.rgb_fix.material, match.distance_m), ("good", "plastic", 0.))
        self.assertAlmostEqual(match.signed_dt_s, .02)
        self.assertEqual((match.contact.material, match.contact.source), ("unknown", "sonar"))

    def test_stationary_assumption_and_explicit_signed_drift(self):
        c = contact(first_ray_s=3., last_ray_s=3., sigma_m=.01)
        drift = {("sonar", "contact"): Drift(2., 0., .01)}
        for dt in (-.08, .08):
            with self.subTest(dt=dt):
                frame = RgbFrame("f", 3. + dt, (fix(east_m=2. + 2. * dt, sigma_m=.01),))
                self.assertEqual(corroborate([c], [frame], self.gate)[0].status, "no_spatial_match")
                match, = corroborate([c], [frame], self.gate, drift)
                self.assertEqual(match.status, "rgb_corroborated")
                self.assertAlmostEqual(match.distance_m, 0.)

    def test_time_gate_covers_entire_ray_span(self):
        c = contact(first_ray_s=2.70)
        result, = corroborate([c], [RgbFrame("f", 3., (fix(),))], self.gate)
        self.assertEqual(result.status, "outside_time_gate")
        self.assertIsNone(result.rgb_fix)

    def test_chooses_nearest_frame_within_full_span_gate(self):
        c = contact(first_ray_s=2.88, last_ray_s=3.0)
        frames = [RgbFrame("nearest", 3., (fix(),)), RgbFrame("bracketed", 2.96, (fix(),))]
        match, = corroborate([c], frames, self.gate)
        self.assertEqual((match.status, match.frame_id), ("rgb_corroborated", "bracketed"))

    def test_temporal_alignment_alone_cannot_match(self):
        match, = corroborate([contact()], [RgbFrame("f", 3., (fix(east_m=3., sigma_m=10.),))],
                             self.gate)
        self.assertEqual(match.status, "no_spatial_match")

    def test_missing_rgb_unknown_and_low_confidence_keep_sonar_unknown(self):
        cases = [
            ([], "no_rgb_frame"),
            ([RgbFrame("f", 3., ())], "no_spatial_match"),
            ([RgbFrame("f", 3., (fix(material="UNKNOWN"),))], "no_rgb_label"),
            ([RgbFrame("f", 3., (fix(confidence=.6),))], "no_rgb_label"),
        ]
        for frames, status in cases:
            with self.subTest(status=status):
                match, = corroborate([contact()], frames, self.gate)
                self.assertEqual((match.status, match.contact.material), (status, "unknown"))
                self.assertIsNone(match.rgb_fix)

    def test_rejects_ambiguity_within_frame_and_across_contacts(self):
        c = contact()
        other = contact(detection_id="other", east_m=2.14)
        f = RgbFrame("f", 3., (fix(), fix(detection_id="other", east_m=2.26)))
        match, = corroborate([other], [f], self.gate)
        self.assertEqual(match.status, "ambiguous_rgb")
        # The first contact can only claim the first fix. The competing contact
        # can see both fixes, so neither contact has uniquely supported evidence.
        matches = corroborate([c, other], [f], self.gate)
        self.assertEqual([m.status for m in matches], ["ambiguous_rgb", "ambiguous_rgb"])

    def test_rejects_duplicate_frame_timestamps(self):
        with self.assertRaises(ValueError):
            corroborate([contact()], [RgbFrame("a", 3., ()), RgbFrame("b", 3., ())], self.gate)


@unittest.skipUnless(HAVE_DEPLOYMENT, "put AQUA-HIVE-DEPLOYMENT on PYTHONPATH for upstream integration")
class DeploymentTests(unittest.TestCase):
    def test_frozen_outputs_match_real_raster_and_sonar_observation(self):
        rng = random.Random(1209)
        poses = PoseSeries((Pose(-.5, .1, -.1, 1.), Pose(3., 2., .7, 2.)), max_gap_s=1.)
        mount = SonarMount(.2, -.3, .04)
        for _ in range(35):
            raster = [[rng.choice([0., 0., .8, 1.]) for _ in range(14)] for _ in range(11)]
            c = RasterCalibration(.5, .08, -.3, .05, .65, 2, 7)
            ours = compare_raster(raster, sensor_id="s", scan_timestamp_s=1.5,
                                  ray_timestamps_s=tuple(1. + j / 14 for j in range(14)),
                                  poses=poses, calibration=c, mount=mount)
            actual = sonar_raster_contacts(
                raster, sensor_id="s", timestamp_s=1.5, first_range_m=c.first_range_m,
                range_step_m=c.range_step_m, first_bearing_rad=c.first_bearing_rad,
                bearing_step_rad=c.bearing_step_rad, threshold=c.threshold,
                min_cells=c.min_cells, max_contacts=c.max_contacts)
            self.assertEqual([row.contact.detection_id for row in ours], [row.detection_id for row in actual])
            for row, detection in zip(ours, actual):
                upstream = sonar_observation(replace(detection, mount_forward_m=mount.forward_m,
                                                       mount_left_m=mount.left_m, mount_yaw_rad=mount.yaw_rad),
                                             poses.at(1.5))
                self.assertAlmostEqual(row.frozen_east_m, upstream.east_m, places=12)
                self.assertAlmostEqual(row.frozen_north_m, upstream.north_m, places=12)
                self.assertEqual(row.contact.material, upstream.material)

    def test_timestamped_raster_to_real_camera_water_plane_and_optical_match(self):
        poses = PoseSeries((Pose(0., 0., 0., 2.95), Pose(.03, 0., 0., 3.05)), max_gap_s=.11)
        camera = CameraCalibration()
        rgb = RgbDetection("cam", "box", 3.02, 625., 375., 654., 400., "plastic", .93)
        frame = deployment_rgb_frame("f", 3.02, [rgb], poses, camera)
        self.assertEqual(len(frame.fixes), 1)
        echo = frame.fixes[0]
        self.assertAlmostEqual(echo.north_m, 0.)
        measured = echo.east_m - poses.at(3.).east_m
        calibration = RasterCalibration(measured, .04, -.004, .004, .6)
        pair, = compare_raster([[0., 1., 0.], [0., .8, 0.]], sensor_id="sonar",
                               scan_timestamp_s=3.0, ray_timestamps_s=(2.96, 3., 3.04),
                               poses=poses, calibration=calibration)
        match, = corroborate([pair.contact], [frame], Gate(.1, .25, .30))
        self.assertEqual((match.status, match.contact.material, match.rgb_fix.material),
                         ("rgb_corroborated", "unknown", "plastic"))
        with self.assertRaises(ValueError):
            deployment_rgb_frame("wrong", 3.01, [rgb], poses, camera)


if __name__ == "__main__":
    unittest.main()
