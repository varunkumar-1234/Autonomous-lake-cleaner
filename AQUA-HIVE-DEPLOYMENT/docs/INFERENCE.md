# Optional image and sonar inference adapters

`aquahive.inference` keeps model inference separate from physical localization. The standard-library runtime does not acquire images, ship weight files, invent a plastic class, or treat sonar intensity as material evidence. The optional CPU adapter runs a supplied ONNX detector against packed RGB bytes; the sonar adapter extracts contacts from a supplied raster. Both feed the adapters in [DETECTION.md](DETECTION.md).

## RGB detector contract

Install NumPy and ONNX Runtime in your own virtual environment on a supported host. Provide a **trusted local** model export and an explicit integer class map to `OnnxRgbDetector(path, class_map, DetectorConfig(...))`. The exact export contract is:

- One named `float32` tensor shaped `[1,3,H,W]` (RGB, NCHW), scaled to `[0,1]`. The adapter letterboxes using pixel-center nearest-neighbor resizing, pad byte 114 by default, with configured width and height. Match this preprocessing to the reviewed model export.
- One selected output with shape `[N,6]` or `[1,N,6]`: `[left, top, right, bottom, score, class_index]`. Boxes are in the letterboxed input image using outside-edge coordinates; use `normalized_xyxy=True` only for coordinates normalized to the full detector input bounds. Scores must be probabilities or explicitly validated probability-like scores with values in `[0,1]`. This is **not** the raw head of every YOLO/SSD model; export a compatible postprocessor if necessary.
- `detector.infer(rgb_bytes, width_px, height_px, sensor_id=..., timestamp_s=...)` returns `RgbDetection` boxes in the original camera frame, after thresholding and deterministic same-material suppression (default score threshold 0.50, IoU threshold 0.45). The default detection threshold is lower than the planner's eligibility threshold. Default tensor bounds are 512 proposals and 64 kept rows; a frame exceeding the proposal contract is rejected.
- Map only a validated material-specific output to lowercase `plastic`. For example, a model's combined Bottles/Cans class must be mapped to `unknown`, not `plastic`. Unmapped outputs default to unknown. Score validation, localization calibration, ambiguous class overlaps and difficult image conditions need independent review; this next-to-sensor layer does not certify safe dispatch.

Capture hardware must provide a rectified RGB8 buffer with no row padding, image dimensions and a synchronized acquisition timestamp. Follow each box with `camera_observation(box, pose, calibration)`, then send accepted observations to the tracker. Validate false dispatch on independent camera sessions rather than judging a part from this interface test.

## Sonar rasters

`sonar_raster_contacts(matrix, sensor_id=..., timestamp_s=..., first_range_m=..., range_step_m=..., first_bearing_rad=..., bearing_step_rad=..., threshold=...)` expects each row to be a horizontal range bin and each column a bearing bin, ordered from the stated starting **bin center**. Bearing increases toward port; the raster is a non-wrapping sector. Use a documented positive intensity threshold on gain-corrected linear intensity; the adapter is not beamforming, time-varying gain, CFAR, matched filtering, or raw sonar waveform processing. A region is a four-connected group above threshold, with a default two-cell minimum. Its weighted centroid and approximate spread (minimum half a bin on each axis) yield a `SonarDetection`. The spread is a geometry-based scale, not an empirically calibrated sonar error. Apply physical calibration and mount offsets before calling `sonar_observation`.

The input adapter must remove invalid bottom, bubble, wake and out-of-layer returns; a horizontal range and bearing alone do not tell elevation or material. Keep raw intensity and separately log why contacts were dropped or treated as unknown. Choose a verified no-dispatch rule if a false positive could approach wildlife or people.

## Tests and limitations

```bash
python -B -m unittest discover -s tests -p test_inference.py -v
```

The core tests need no model, NumPy or ONNX Runtime. They verify reversible letterbox projection, normalized-output handling, NMS through aliases, invalid data rejection and connected regions. Real ONNX export compatibility, model inference performance, actual sonar calibration, and physical deployment are not verified by these tests.

## Optional interface smoke

In a disposable environment with this package, NumPy, ONNX Runtime and ONNX installed, run:

    python -B -m unittest discover -s tests -p test_onnx_smoke.py -v

The test constructs a compatible constant-box graph in a temporary directory, loads it with the real CPU runtime, and checks decoded coordinates. It verifies wiring and the declared output format only. The graph has no detection capability and is not part of a physical setup or deployed artifact.
