import unittest

from aquahive.detection import Pose, sonar_observation
from aquahive.inference import (DetectorConfig, Letterbox, decode_predictions,
                                sonar_raster_contacts)


class DetectorTests(unittest.TestCase):
    def test_letterbox_and_nms_with_material_aliases(self):
        geom = Letterbox.from_size(1280, 720)
        self.assertEqual((geom.resized_w, geom.resized_h, geom.pad_top), (640, 360, 140))
        out = decode_predictions(
            [(100, 200, 180, 240, .96, 1), (101, 201, 181, 241, .95, 2),
             (200, 230, 220, 250, .90, 3), (170, 30, 210, 40, .99, 2)],
            geom, {1: "plastic", 2: "plastic", 3: "wood"}, sensor_id="cam0", timestamp_s=2.)
        self.assertEqual([(p.material, p.left_px, p.top_px, p.right_px, p.bottom_px) for p in out],
                         [("plastic", 200., 120., 360., 200.), ("wood", 400., 180., 440., 220.)])

    def test_normalization_and_unknown_quality(self):
        geom = Letterbox.from_size(100, 100, DetectorConfig(normalized_xyxy=True))
        out = decode_predictions(
            [(0.2, 0.25, 0.4, 0.5, .95, 5), (.1, .2, .3, .4, .2, 2),
             (0, 0, 1, 1, float("nan"), 1), (0, 0, 1, 1, .9, 1.5)],
            geom, {1: "plastic", 2: "wood"}, sensor_id="camera", timestamp_s=1)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0].material, "unknown")
        self.assertEqual((out[0].left_px, out[0].top_px, out[0].right_px, out[0].bottom_px),
                         (20, 25, 40, 50))

    def test_reject_incompatible_shape_and_unbounded_output(self):
        geom = Letterbox.from_size(100, 100, DetectorConfig(max_proposals=1, max_detections=1))
        with self.assertRaises(ValueError):
            decode_predictions([(1, 2, 3, 4, 5)], geom, {}, sensor_id="s", timestamp_s=0)
        with self.assertRaises(ValueError):
            decode_predictions([(0, 0, 1, 1, .9, 0)] * 2, geom, {}, sensor_id="s", timestamp_s=0)

    def test_sonar_connected_clusters_and_no_material(self):
        options = dict(sensor_id="acoustic", timestamp_s=1., first_range_m=1.,
                       range_step_m=.5, first_bearing_rad=-.3, bearing_step_rad=.2,
                       threshold=2.5)
        contacts = sonar_raster_contacts([[0, 4, 2, 9], [0, 6, 3, 0], [0, 0, 0, 0]], **options)
        self.assertEqual(len(contacts), 1)
        self.assertAlmostEqual(contacts[0].horizontal_range_m, 1. + .5 * 9./13)
        self.assertAlmostEqual(contacts[0].bearing_rad, -.3 + .2 * 16./13)
        self.assertEqual(sonar_observation(contacts[0], Pose(0., 0., 0., 1.)).material, "unknown")
        with self.assertRaises(ValueError):
            sonar_raster_contacts([[0, 5], [5]], **options)


if __name__ == "__main__":
    unittest.main()
