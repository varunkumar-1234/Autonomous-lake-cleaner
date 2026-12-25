# AQUA-HIVE sonar motion study

For straight travel at 0.30 m/s, the vessel covers 1.026 m in the study's 3.42 s scan. Under ideal measurements, applying the start or end pose to the whole scan can misplace an echo by 1.026 m. Using the midpoint pose caps this particular translation error at 0.513 m. Heading changes can push errors much higher because rotation also moves the projected position of a distant return.

## Results

The table reports horizontal localization error against truth **at each ray's acquisition time**, in metres. The single-pose method uses the scan midpoint. The sweep also includes the start and end choices.

| Vessel speed | Yaw rate | Assumed measurement noise | Midpoint pose RMSE | Per-ray pose RMSE | Midpoint pose P95 | Per-ray pose P95 |
|---:|---:|:---|---:|---:|---:|---:|
| 0.30 m/s | 0°/s | Medium | 0.329 | 0.138 | 0.551 | 0.246 |
| 0.30 m/s | +15°/s | Medium | 1.031 | 0.140 | 2.106 | 0.253 |
| 0.30 m/s | +15°/s | High | 1.064 | 0.303 | 2.117 | 0.554 |
| 1.00 m/s | +30°/s | Medium | 2.182 | 0.152 | 4.675 | 0.271 |

In the paired synthetic raster scene, eight static contacts registered **1.001 m versus 0.0024 m centroid RMSE** at 0.30 m/s and +15°/s, with no injected noise. The very small corrected value is a discretization result in this constructed scene.

Target drift matters when positions are displayed or matched at a different time. At 0.30 m/s vessel speed, +15°/s yaw and medium noise, per-ray P95 measured at each acquisition is **0.253 m**. With target drift of 0.60 m/s, assigning those same positions to the scan midpoint without propagation raises midpoint P95 to **1.006 m**. Propagation with the true simulated velocity gives **0.258 m**. True velocity is an oracle benchmark. The adapter requires an independent velocity estimate if propagation is enabled.

## Simulation design

- The simulated scan has 201 uniformly timed rays across a non-wrapping −100° to +100° sector, with 1° column spacing. The 3.42 s span comes from the study. Sector width, cadence, range bins, pose sampling at 10 Hz, and uncertainty inputs are simulation choices.
- Vessel motion follows constant body-forward speed and constant yaw rate. Sweeps use speeds of 0, 0.15, 0.30, 0.60 and 1.00 m/s, yaw rates of −30, −15, 0, +15 and +30°/s, and targets drifting at 0, 0.10, 0.30 or 0.60 m/s, in randomly drawn world directions.
- For each of the 400 configurations, 1,024 paired trials draw a ray and a horizontal range uniformly between 1.5 and 5.5 m. A point is placed on that ray at acquisition and a constant-velocity trajectory is defined through it. Every trial assumes an echo is already available. Input draws are reused between methods and across configurations. Bias, median, RMSE, P95 and sample maximum describe the simulated distribution, with no estimated field confidence intervals.
- The raster experiment builds one synthetic intensity array around eight fixed targets. Its Gaussian angular envelope uses the report's nominal 2° beam width as a simulation parameter, combined with an assumed target width. The range envelope, threshold and bin spacing are synthetic. The baseline applies the deployment's intensity-weighted polar centroid at the scan midpoint. Per-ray projection uses exactly the same contributing cells. The eight known synthetic targets are matched to the closest timed centroids with a checked one-to-one mapping, which is then reused for the baseline.
- Interpolation is linear in world position and along the shortest yaw arc. The vectorized sweep uses the same interpolation as the Python adapter. Independent Gaussian perturbations are applied to range, bearing and ray time, and to position and yaw at each logged pose. The pose noise is independent across 10 Hz log samples, which makes interpolation partially average it. Biases, correlated errors, attitude changes in roll/pitch, calibration error and irregular scan timing are absent from the sweep.

| Level | Range σ (m) | Bearing σ (°) | Pose σ per axis (m) | Pose yaw σ (°) | Ray timestamp σ (s) |
|:---|---:|---:|---:|---:|---:|
| Ideal | 0 | 0 | 0 | 0 | 0 |
| Low | 0.025 | 0.30 | 0.025 | 0.35 | 0.010 |
| Medium | 0.075 | 1.00 | 0.075 | 0.80 | 0.030 |
| High | 0.150 | 2.50 | 0.150 | 2.00 | 0.075 |

The sweep CSV has one row per configuration and method. Methods ending in `_at_ray` score against the target at acquisition. Methods ending in `_at_mid`, `_at_mid_hold` or `_at_mid_known_drift` score against truth at the scan midpoint. The hold method uses the corrected locations as-is. Distances are horizontal metres, signed biases are east and north, and sample maxima depend on the realized trials.

## Run and integrate the adapter

Python 3.10 or later is required. The adapter itself uses only the standard library. The simulator and its tests also use NumPy and Matplotlib.

```bash
python3 -m pip install -r requirements.txt
python3 -m unittest -v
python3 simulate.py --out results --trials 1024 --seed 18122026
PYTHONPATH=/path/to/AQUA-HIVE-DEPLOYMENT python3 -m unittest -v
```

The last command enables the two upstream integration tests. The completed run passed all 20 tests, including 35 randomized frozen-raster comparisons against the actual `sonar_raster_contacts` and `sonar_observation` functions and a synthetic timed raster-to-RGB replay using the actual `camera_observation` function.

Feed the raster as range rows by bearing columns, with a timestamp for each column. Bearings are in radians, positive to vessel left. Vessel yaw is counterclockwise from east. Pass a local east/north pose history that brackets each used sensor timestamp and whose adjacent heading change is below 180°. Trace timing to sensor acquisition on a synchronized monotonic clock, with offsets and latency calibrated consistently across sonar, poses and camera exposure. Ordered or reversed scan timestamps both work. A missing ray stamp, invalid raster or uncovered pose query fails the scan explicitly. A non-wrapping sector is required.

```python
from motion_adapter import (
    Gate, PoseSeries, compare_raster, corroborate, deployment_rgb_frame,
)

history = PoseSeries(logged_poses, max_gap_s=0.20)
pairs = compare_raster(
    intensity,
    sensor_id="ping360",
    scan_timestamp_s=legacy_scan_stamp_s,
    ray_timestamps_s=column_capture_times_s,
    poses=history,
    calibration=raster_calibration,
    mount=sonar_mount,
)
camera_frames = [
    deployment_rgb_frame(frame_id, exposure_s, detections, history, camera_calibration)
    for frame_id, exposure_s, detections in recent_frames
]
evidence = corroborate(
    [pair.contact for pair in pairs],
    camera_frames,
    Gate(max_time_s=0.12, max_distance_m=0.45, max_unmodeled_drift_mps=0.30),
)
```

Here `logged_poses` can use deployment Pose objects. `raster_calibration` is a `RasterCalibration` and `sonar_mount` is a `SonarMount`. RGB detections are from the selected camera on the same clock, with unique frame IDs and exposure timestamps. If the RGB pipeline already provides water-plane locations, construct `RgbFrame` and `RgbFix` directly. The code uses the nearest exposure that satisfies the gate over **the entire contributing ray span**, a spatial gate with a hard cap, and one unambiguous candidate within the batch. The contact uncertainty is a gating heuristic derived from cell spread, bin size and supplied pose uncertainty. The example gate values are illustrative tuning inputs.

Every acoustic contact retains `material="unknown"` and zero classification confidence. A match carries separate RGB evidence. Optional `Drift` entries keyed by `(sensor_id, detection_id)` propagate the contact to camera time using independently supplied east/north velocity and a residual speed bound. Associations are per batch. Frame reuse across batches, tracking, buffering until the next frame arrives, synchronization calibration and dispatch are outside this adapter. Replay callers should buffer pose history for at least the scan duration and use actual capture timestamps so earlier contacts are not silently retimestamped.

## Evidence boundary

These are simulated horizontal registration errors, conditional on the given echoes and assumed measurement uncertainties. The study was an analytical screen conducted without operating the sonar, camera or vessel. Neither this sweep nor the synthetic raster establishes acoustic detection probability, effective range, material recognition, depth or performance in water. Camera corroboration uses a flat water-plane intersection and supports only a geometrically compatible RGB observation. A submerged echo can share a horizontal location with an unrelated surface object. Acoustic reflectivity, vertical beam response, attenuation, reverberation, target extent, association performance on real clutter, and calibration under field conditions remain unvalidated. Polar clustering precedes compensation, so severe distortion can still split or merge blobs.

## Inputs

- [December 18 results report](https://github.com/varunkumar-1234/Autonomous-lake-cleaner/blob/aqua-hive-plastic-detection-hardware/AQUA-HIVE-PLASTIC-DETECTION/RESULTS-REPORT.txt), lines 41–51, Git blob `5f10ae3c0959c1dbf589f724cc2c601980e27461`.
- [Deployment raster inference](https://github.com/varunkumar-1234/Autonomous-lake-cleaner/blob/aqua-hive-deployment-v0-1/AQUA-HIVE-DEPLOYMENT/aquahive/inference.py#L165-L212), Git blob `6bdf606d6e765629d738b3ea3af94ffff1bddc9e`.
- [Deployment sonar and RGB localization](https://github.com/varunkumar-1234/Autonomous-lake-cleaner/blob/aqua-hive-deployment-v0-1/AQUA-HIVE-DEPLOYMENT/aquahive/detection.py), Git blob `7c27326c6b70b678f19e14ae392d2151249ad30e`.

## Next study: detecting and labeling plastic

Start with the [multimodal evaluation plan](MULTIMODAL-PLASTIC-LABELING.md)
and the [sonar preflight](SONAR-PREFLIGHT.md). This branch preserves the original
motion-study files and results. It does not add a trained detector, auto-dispatch,
or claims of material identification from sonar.
