"""Optional hardware-independent detector adapters; no weights bundled."""
from dataclasses import dataclass
from math import isfinite
from os import PathLike
from typing import Iterable, Mapping, Sequence

from .detection import RgbDetection, SonarDetection


@dataclass(frozen=True)
class DetectorConfig:
    input_width_px: int = 640
    input_height_px: int = 640
    input_name: str = "images"
    output_name: str = "detections"
    normalized_xyxy: bool = False
    score_min: float = .50
    iou_max: float = .45
    max_proposals: int = 512
    max_detections: int = 64
    pad_value: int = 114

    def __post_init__(self) -> None:
        if (not 1 <= self.input_width_px <= 4096 or not 1 <= self.input_height_px <= 4096
                or not self.input_name or not self.output_name
                or not 0 <= self.score_min <= 1 or not 0 <= self.iou_max <= 1
                or not 1 <= self.max_detections <= self.max_proposals <= 4096
                or not 0 <= self.pad_value <= 255):
            raise ValueError("invalid RGB detector configuration")


@dataclass(frozen=True)
class Letterbox:
    width_px: int
    height_px: int
    resized_w: int
    resized_h: int
    pad_left: int
    pad_top: int
    config: DetectorConfig

    @classmethod
    def from_size(cls, width_px: int, height_px: int,
                  config: DetectorConfig = DetectorConfig()) -> "Letterbox":
        if not 2 <= width_px <= 8192 or not 2 <= height_px <= 8192:
            raise ValueError("invalid RGB image dimensions")
        scale = min(config.input_width_px / width_px, config.input_height_px / height_px)
        w, h = max(1, round(width_px * scale)), max(1, round(height_px * scale))
        return cls(width_px, height_px, w, h, (config.input_width_px - w) // 2,
                   (config.input_height_px - h) // 2, config)

    def unproject(self, xyxy: Sequence[float]) -> tuple[float, float, float, float]:
        x0, y0, x1, y1 = xyxy
        if self.config.normalized_xyxy:
            x0, x1 = x0 * self.config.input_width_px, x1 * self.config.input_width_px
            y0, y1 = y0 * self.config.input_height_px, y1 * self.config.input_height_px
        def px(x: float) -> float:
            return min(self.width_px - 1., max(0., (x - self.pad_left) * self.width_px / self.resized_w))

        def py(y: float) -> float:
            return min(self.height_px - 1., max(0., (y - self.pad_top) * self.height_px / self.resized_h))

        return px(x0), py(y0), px(x1), py(y1)


def _iou(a: Sequence[float], b: Sequence[float]) -> float:
    x0, y0, x1, y1 = a
    u0, v0, u1, v1 = b
    overlap = max(0., min(x1, u1) - max(x0, u0)) * max(0., min(y1, v1) - max(y0, v0))
    union = (x1 - x0) * (y1 - y0) + (u1 - u0) * (v1 - v0) - overlap
    return overlap / union if union > 0 else 0.


def decode_predictions(rows: Iterable[Sequence[float]], letterbox: Letterbox,
                       class_map: Mapping[int, str], *, sensor_id: str,
                       timestamp_s: float) -> tuple[RgbDetection, ...]:
    """Decode bounded xyxy/score/class-index rows and suppress same-material duplicates."""
    if not sensor_id or not isfinite(timestamp_s) or timestamp_s < 0:
        raise ValueError("invalid RGB frame metadata")
    c = letterbox.config
    candidates: list[tuple[str, float, int, tuple[float, float, float, float]]] = []
    for i, row in enumerate(rows):
        if i >= c.max_proposals:
            raise ValueError("RGB detector exceeded max_proposals; reject the frame")
        if len(row) != 6:
            raise ValueError("RGB output must contain six columns: x0,y0,x1,y1,score,class")
        x0, y0, x1, y1, score, class_index = map(float, row)
        if not all(map(isfinite, (x0, y0, x1, y1, score, class_index))):
            continue
        if (not 0 <= score <= 1 or score < c.score_min or class_index < 0
                or not class_index.is_integer() or not x0 < x1 or not y0 < y1):
            continue
        box = letterbox.unproject((x0, y0, x1, y1))
        if box[0] >= box[2] or box[1] >= box[3]:
            continue
        candidates.append((class_map.get(int(class_index), "unknown"), score, i, box))
    candidates.sort(key=lambda x: (-x[1], x[2]))
    kept: list[tuple[str, tuple[float, float, float, float]]] = []
    result = []
    for material, score, i, box in candidates:
        if any(label == material and _iou(box, other) > c.iou_max for label, other in kept):
            continue
        kept.append((material, box))
        result.append(RgbDetection(sensor_id, f"onnx:{i}", timestamp_s, *box, material, score))
        if len(result) == c.max_detections:
            break
    return tuple(result)


class OnnxRgbDetector:
    """CPU adapter for an explicitly supplied, compatible local ONNX export."""

    def __init__(self, model_path: str | PathLike[str], class_map: Mapping[int, str],
                 config: DetectorConfig = DetectorConfig()):
        if not class_map or any(not isinstance(i, int) or i < 0 or not isinstance(label, str)
                                or not label or label != label.lower()
                                for i, label in class_map.items()):
            raise ValueError("supply explicit integer-to-mission-material mappings")
        try:
            import numpy as np
            import onnxruntime as ort
        except ImportError as exc:
            raise RuntimeError("optional RGB inference requires numpy and onnxruntime") from exc
        self.config = config
        self.class_map = dict(class_map)
        self._np = np
        self._session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        inputs = self._session.get_inputs()
        if (len(inputs) != 1 or inputs[0].name != config.input_name or
                inputs[0].type != "tensor(float)" or len(inputs[0].shape) != 4):
            raise ValueError("model must have one named float32 NCHW RGB input")
        expected = (1, 3, config.input_height_px, config.input_width_px)
        if any(isinstance(actual, int) and actual != want
               for actual, want in zip(inputs[0].shape, expected)):
            raise ValueError("model input dimensions do not match detector config")
        if config.output_name not in {item.name for item in self._session.get_outputs()}:
            raise ValueError("model does not define the configured detection output")

    def infer(self, rgb_bytes: bytes, width_px: int, height_px: int, *, sensor_id: str,
              timestamp_s: float) -> tuple[RgbDetection, ...]:
        """Packed rectified RGB8 to original-image detection boxes."""
        c, np = self.config, self._np
        geometry = Letterbox.from_size(width_px, height_px, c)
        if len(rgb_bytes) != 3 * width_px * height_px:
            raise ValueError("expected tightly packed RGB8 bytes")
        raw = np.frombuffer(rgb_bytes, dtype=np.uint8).reshape((height_px, width_px, 3))
        # Pixel-center nearest-neighbor resizing; offsets follow the declared letterbox.
        ys = np.minimum(height_px - 1, ((np.arange(geometry.resized_h) + .5)
                                      * height_px / geometry.resized_h).astype(int))
        xs = np.minimum(width_px - 1, ((np.arange(geometry.resized_w) + .5)
                                     * width_px / geometry.resized_w).astype(int))
        img = np.full((c.input_height_px, c.input_width_px, 3), c.pad_value, dtype=np.uint8)
        top, left = geometry.pad_top, geometry.pad_left
        img[top:top + geometry.resized_h, left:left + geometry.resized_w] = raw[ys[:, None], xs]
        tensor = np.ascontiguousarray(img.transpose(2, 0, 1)[None], dtype=np.float32) / 255.
        out, = self._session.run([c.output_name], {c.input_name: tensor})
        if out.ndim == 3 and out.shape[0] == 1:
            out = out[0]
        if out.ndim != 2 or out.shape[1] != 6 or out.shape[0] > c.max_proposals:
            raise ValueError("expected bounded Nx6 or 1xNx6 output")
        return decode_predictions(out, geometry, self.class_map, sensor_id=sensor_id,
                                  timestamp_s=timestamp_s)


def sonar_raster_contacts(intensity: Sequence[Sequence[float]], *, sensor_id: str,
                          timestamp_s: float, first_range_m: float, range_step_m: float,
                          first_bearing_rad: float, bearing_step_rad: float,
                          threshold: float, min_cells: int = 2,
                          max_contacts: int = 32) -> tuple[SonarDetection, ...]:
    """Extract connected above-threshold regions from a calibrated horizontal polar raster."""
    if (not sensor_id or min(timestamp_s, first_range_m) < 0
            or min(range_step_m, bearing_step_rad, threshold, min_cells, max_contacts) <= 0
            or not all(map(isfinite, (timestamp_s, first_range_m, range_step_m, first_bearing_rad,
                                      bearing_step_rad, threshold)))
            or not intensity or not intensity[0]):
        raise ValueError("invalid sonar raster metadata")
    nr, nb = len(intensity), len(intensity[0])
    if nr * nb > 65536 or any(len(row) != nb for row in intensity):
        raise ValueError("invalid or oversized sonar raster")
    if first_bearing_rad < -3.141592653589793 or first_bearing_rad + (nb-1)*bearing_step_rad > 3.141592653589793:
        raise ValueError("provide one non-wrapping calibrated bearing sector")
    valid = {(i, j) for i, row in enumerate(intensity) for j, val in enumerate(row)
             if isfinite(val) and val >= threshold}
    blobs = []
    # No wrap across the bearing edges: they are the edges of a measured sector.
    for ij in sorted(valid):
        if ij not in valid:
            continue
        stack, region = [ij], [ij]
        valid.remove(ij)
        while stack:
            i, j = stack.pop()
            for p in ((i-1, j), (i+1, j), (i, j-1), (i, j+1)):
                if p in valid:
                    valid.remove(p)
                    stack.append(p)
                    region.append(p)
        if len(region) < min_cells:
            continue
        peak = max(intensity[i][j] for i, j in region)
        weights = [intensity[i][j] / peak for i, j in region]
        total = sum(weights)
        ri = sum(i * w for (i, _), w in zip(region, weights)) / total
        bi = sum(j * w for (_, j), w in zip(region, weights)) / total
        r_sigma = (sum((i-ri)**2 * w for (i, _), w in zip(region, weights))/total + .25)**.5
        b_sigma = (sum((j-bi)**2 * w for (_, j), w in zip(region, weights))/total + .25)**.5
        blobs.append((peak, ij, first_range_m + ri * range_step_m,
                      first_bearing_rad + bi * bearing_step_rad,
                      r_sigma * range_step_m, b_sigma * bearing_step_rad))
    blobs.sort(key=lambda blob: (-blob[0], blob[1]))
    return tuple(SonarDetection(sensor_id, f"raster:{i}:{j}", timestamp_s, radius, angle, sr, sb)
                 for _, (i, j), radius, angle, sr, sb in blobs[:max_contacts] if radius > 0.)
