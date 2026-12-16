# Per-vessel controller

`aquahive/usv.py` is a hardware-independent control kernel. Run it on each boat's companion computer, typically at 10 Hz, with a separately validated thrust/nozzle driver. Importing it does not open a device, start a timer, or apply power. The JSON/runtime layer or hardware adapter is responsible for unit conversion, schema checks, complete peer rosters, actuator watchdogs and independently enforced drive disable.

## Input contract

All `stamp_s` and `now_s` use one synchronized monotonic time basis at the controller boundary. Convert source clocks when ingesting messages, **not** by overwriting a measurement timestamp with receive time. Future timestamps are invalid. World position and ground velocity use a site-fixed East–North frame. Set yaw in radians, wrapped to [−π, +π], positive counterclockwise from East. Yaw rate uses the same sign.

| Input | What supplies it | Why it matters |
|---|---|---|
| `UsvPose`: timestamp, XY in m, ground velocity in m/s, yaw in rad, yaw rate in rad/s | Fused RTK/GNSS or local pose and IMU/heading adapter, with sensor health | A boat may face differently from its motion; compass heading, magnetic declination and ENU yaw are not interchangeable. Reject malformed, future, or stale pose. |
| `UsvAssignment`: issue time, station XY in m, optional aim XY in m, jet permission, optional absolute `valid_until_s` | Swarm coordinator | Reach a station behind debris; an aim is not a direct motion destination. The first of packet lifetime or absolute deadline wins. Deadline equality is expired. An assignment is no permission to bypass local safety. |
| `UsvSafety`: timestamp, arm, e-stop, wet/enclosure fault, battery V, healthy navigation, clear obstacle path | Supervisory heartbeat, physical e-stop, leak input, battery monitor, supervised obstacle sensing | Unknown or non-fresh data is not consent. The live adapter also needs independent emergency power/drive-disable and a watchdog. `obstacle_clear` must reflect a validated clearance policy, not simply “sensor driver responded.” |
| `CurrentSample`: timestamp and local ENU water velocity in m/s | Surveyed or estimated local current at the vessel, not a demanded flow rate | Ground-station control uses water-relative velocity. Unknown current reduces nominal travel speed and forbids jet flow. Fresh above-envelope flow disables output. |
| `Peer`: timestamp, XY in m, ground velocity in m/s | Fresh pose beacons for every configured active peer other than self | The adapter must reject incomplete or duplicate rosters before calling this block; empty peers means a verified solo boat. Supplied stale/invalid peer state inhibits output. Reflect representative localization uncertainty in clearance and site limits. |

The output has signed port/starboard thrust in N (positive forward), relative nozzle yaw in rad (positive to port), and requested jet flow in m³/s. `enabled=False` gives zero thrust and flow but does **not** stop drift. The command is a request, not a measurement or a verified ESC PWM setting. A physical driver must implement device-specific thrust/voltage conversion, neutral, rate limits, reversal protection, feedback and watchdog. Verify the action if communications fail, the application hangs or the owner commands stop. The local kernel is stateless; the supervisor must latch e-stop/flood and require a deliberate recovery/re-arm before sending a new healthy supervisory packet.

## Provisional commissioning inputs

The following defaults permit a controlled digital trial, not a production launch. The numerical hull and nozzle scales come from the V0.2/V0.3 reduced vessel where applicable, not physical certification.

| Setting | Default | Physical meaning and commissioning check |
|---|---:|---|
| Geofence / circle hull / extra margin | (0, 0, 52, 34) m / 2.32 m / 0.50 m | Survey the actual boundary and inflate for uncertainty, drift, hull and obstacles. Use a more conservative clearance if geometry requires it. |
| Pose, safety, peer and current age | 0.35, 0.35, 0.50 and 1.0 s | Supports nominal 10 Hz onboard safety/pose, fresh peer reports and slower current updates. Measure worst-case latency/loss under load. |
| Assignment age / clearance horizon | 1.5 s / 2.0 s | Supports a nominal 1 Hz planner. A linear two-second extrapolation is an early veto, not collision avoidance certification. Calibrate to measured stopping/turning envelopes. |
| Minimum pack voltage | 21 V | Placeholder for a nominal 24 V installation. Set actual chemistry, under-load limits and BMS policy; additional hardware protections are not modeled. |
| Command speed and current limits | 0.75 and 0.60 m/s | Conservative trial values. The first caps desired motion, not actual speed. With missing current, desired speed cap is halved and jet flow is prohibited. |
| Rejected telemetry envelope | Ground speed >3.0 m/s or yaw rate >2.0 rad/s | Plausibility bounds for this low-speed software scenario, not payload or stability limits. |
| Position and surge gains / longitudinal drag | 0.45 s⁻¹ / 70 N/(m/s) / 38 N/(m/s)² | Proportional station correction and reduced-model drag feedforward; tune from measured response. No integral cancellation of constant station error. |
| Yaw gains | 45 N·m/rad and 36 N·m/(rad/s) | Heading and rate feedback; validate with measured hull turning and sensor rates. |
| Thruster center spacing / software force limits | 2.014 m / +50 N and −35 N per motor | Geometry tracks the virtual twin hull. The asymmetric provisional caps do not imply device output or battery sizing. |
| Active jet flow / diameter / forward offset / density | 0.003 m³/s / 0.05 m / 1.34 m / 998.2 kg/m³ | Estimate jet reaction by ρQ²/A and yaw moment by lever arm. Verify actual nozzle geometry, flow response and reaction. |
| Nozzle software envelope / margin | ±60° / 10° | In this controller active flow is limited to ±50°. Zero position with zero flow is the idle request. |
| Jet delivery geometry | Station error ≤0.75 m; ground speed ≤0.30 m/s; aim 2.4–10 m away | Restricts using the jet while arriving or moving fast. Verify reachable flow and target geometry digitally first, then during supervised commissioning. |

## Sequence and known limits

1. Validate health, deadlines, assignment and physical envelopes before motion.
2. Check current and predicted geofence/pairwise clearance before considering jet aim. No avoidance or aiming override is permitted on those vetoes.
3. Convert station error to desired ground velocity and subtract local measured current to form the water-relative demand. Near the station only, use a nozzle-reachable desired heading. When flow is requested, add nominal jet reaction compensation.
4. Mix requested thrust and yaw moment across both props, clipping to per-prop forward/reverse limits while preserving a feasible turning differential.

Credible hazards remain: a disabled hull can still drift; the constant-velocity check does not prove safe turning, stopping, recovery traffic, or passing. A near peer can make both boats inhibit motion. Use validated obstacle coverage, operator oversight, and a separate safe recovery method. Ground these defaults in measured stopping distance, timing, motor thrust maps, actual battery telemetry and hard shutdown behavior before deployment. A software jet request does not prove the water transports debris.

From this directory:

```sh
python -B -m unittest discover -s tests -p test_usv.py -v
```

This exercises synthetic input packets and does not operate a boat.
