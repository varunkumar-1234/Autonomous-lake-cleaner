"""Optional real ONNX execution with a generated constant box, not a detector benchmark."""
from pathlib import Path
import tempfile
import unittest

try:
    import onnx
    import onnxruntime
except ImportError:
    onnx = None

from aquahive.inference import DetectorConfig, OnnxRgbDetector


@unittest.skipIf(onnx is None, "optional smoke needs onnx and onnxruntime")
class OnnxSmoke(unittest.TestCase):
    def test_generated_compatible_export_runs(self):
        h = onnx.helper
        float32 = onnx.TensorProto.FLOAT
        box = h.make_tensor("box", float32, (1, 1, 6), [1., 1., 3., 3., .95, 0.])
        graph = h.make_graph([h.make_node("Constant", [], ["detections"], value=box)], "fixture",
            [h.make_tensor_value_info("images", float32, [1, 3, 4, 4])],
            [h.make_tensor_value_info("detections", float32, [1, 1, 6])])
        model = h.make_model(graph, opset_imports=[h.make_operatorsetid("", 13)], ir_version=10)
        onnx.checker.check_model(model)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d, "test-only.onnx")
            onnx.save(model, path)
            detector = OnnxRgbDetector(path, {0: "plastic"}, DetectorConfig(input_width_px=4, input_height_px=4))
            found = detector.infer(bytes(48), 4, 4, sensor_id="bench", timestamp_s=0.)
        self.assertEqual(len(found), 1)
        self.assertEqual((found[0].left_px, found[0].bottom_px, found[0].material), (1., 3., "plastic"))


if __name__ == "__main__":
    unittest.main()
