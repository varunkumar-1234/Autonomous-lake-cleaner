# AQUA-HIVE Deployment Software

Python 3.11+ reference implementation for a companion computer or a station controller. The five blocks are independently importable; the shadow supervisor runs them together. This package does not modify V0.1–V0.3, their solver gates or the frozen GitHub release.

## Run without a boat, camera, simulator or pump

From this directory:

    python -B -m unittest discover -s tests -v
    python examples/demo_frames.py | python -m aquahive.runtime --config examples/shadow_config.json

The example uses deliberately fabricated telemetry. You should see a confirmed track, a boat assigned to herd an isolated target, lower and upper air stages followed by dwell, and directional basket entry followed by one retention event. The stop at the end disables all commands. All frames are **shadow intents**, marked actuate=false. The synthetic collector event and observed target in the demo are independent. A separate test exercises an explicit handoff association. No new CFD result is produced.

## Blocks and electrical/mechanical inputs

| Block | Code and guide | Physical inputs required | Output |
|---|---|---|---|
| Detection and tracking | [detection.py](aquahive/detection.py), [inference.py](aquahive/inference.py), [detection guide](docs/DETECTION.md), [inference guide](docs/INFERENCE.md) | Calibrated RGB pixels and semantic model output, timestamped boat pose and effective water height; or calibrated acoustic horizontal range/bearing/intensity | Eligible plastic tracks in ENU metres, age and uncertainty. Sonar and unknowns cannot authorize collection. |
| Fleet herding | [swarm.py](aquahive/swarm.py), [guide](docs/SWARM.md) | Confirmed tracks, fresh boat positions, surveyed water/geofence/obstacles, collector entrance pose and measured readiness | Isolate/herd/standby/hold, steering station and aim, expiring assignment, timed handoff |
| Individual boat | [usv.py](aquahive/usv.py), [guide](docs/USV.md) | GNSS/IMU pose and velocity, peer poses/velocities, local water current, battery, flood, E-stop and obstacle-clearance signals | Bounded signed port/starboard thrust in N, nozzle radians, jet flow in m³/s; neutral on unsafe inputs |
| Air generation / uplift | [uplift.py](aquahive/uplift.py), [guide](docs/UPLIFT.md) | Gauge pressure in Pa, branch depth in m, measured line flow in m³/s, motor temperature in °C, valve position measured after the current valve request and pressure/flow proof measured after pump enable, plus interlocks and independent surface-presence feedback | Lower-stage compressor/valve sequence, optional upper sustain, pump-off dwell, fault status |
| Collection and retention | [collector.py](aquahive/collector.py), [guide](docs/COLLECTOR.md) | Signed water flow in m³/s, wet intake, gate feedback, jam/guard/E-stop and basket mass in kg; ordered entry sensors plus independent retention confirmation | Gate and circulation-pump intents, ready bit, separate directional-entry and verified-capture counts |

Read [PHYSICAL-ASSUMPTIONS.md](PHYSICAL-ASSUMPTIONS.md) before adapting any block. See [wire and hardware integration](docs/INTEGRATION.md) for the JSON interface, commissioning order, watchdog expectations and field-verification checklist.

**Prototype defaults, not site measurements or equipment ratings.** Local East/North metres, yaw counterclockwise from east, monotonic seconds on a common time base. Starting assumptions include a 52 × 34 m model basin, a 24 V nominal USV profile (software cuts commands below 21 V), a 3 L/s steering jet, 0–0.60 m/s allowed measured local current envelope, ±60° mechanical nozzle envelope with software margin, 18–35 L/s accepted collector flow and 35 kPa example *maximum software pressure limit* for the air branch. Apply neither pressure nor flow value to real equipment without sizing, calibration, independent limit protection and commissioning. The uplift controller is uncommissioned by default; the demo config overrides it only to exercise mock telemetry.

**What still needs hardware integration.** No verified plastic-recognition weights, vendor SDKs, pin maps, calibrated thrust-to-PWM tables, or field tests are bundled. The RGB adapter runs a compatible supplied ONNX model; an ordinary bottle classifier is not a plastic classifier. The acoustic adapter does not prove submerged material. A calibrated platform adapter on each boat/station must implement zero-output watchdogs, interlocks, device limits and authentication. Neutral thrust is not vessel braking or anchoring. The software does not establish bed-to-surface uplift, station-keeping in real water, actual capture rates, or 180-second 3D qualification.

Collaborators can own any one block by using its public typed input/output contract and tests. Develop changes on a feature branch; keep physical-input assumptions and validation evidence with the block.
