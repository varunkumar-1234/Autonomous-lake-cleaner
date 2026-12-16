# Air-pump generation and uplift sequencing

`aquahive/uplift.py` is a deterministic process supervisor for **one compressor, two separately sensed, normally closed routing valves, and at most one enabled diffuser**. It consumes typed measurements and emits a leased on/off command. It does not open a socket, drive GPIO/relays, regulate compressor speed, or predict bubble-plume lift. A true `surface_present` is a separately measured indication of material near the interface, not proof of lift, material identity, stable flotation, or capture.

## Inputs and governing assumptions

| Input / parameter | Bench hypothesis or required physical source | Why it matters |
| --- | --- | --- |
| `now_s`, `timestamp_s` | Seconds on the same local monotonic clock; tick at 10 Hz for the example; sample age ≤0.25 s | Valve position must be measured strictly after the active open/close request; pressure and flow used for startup proof must be measured strictly after pump-enable intent. |
| `armed`, `start`, `allow_upper`, `operator_reset`, `estop` | Supervised station commands, not raw perception; default all false; local E-stop independently hardwired | Stale permits are the transport adapter's responsibility. A new start needs a sampled low then high while armed. Reset requires disarmed and start low. |
| `lower_depth_m`, `upper_depth_m` | Positive submergence in m, referenced to the **local free surface at each diffuser**; lower deeper than upper. Example 1.50 m and 0.25 m, both measurements required even if upper is unused. | Air must overcome hydrostatic head at the active outlet; depth changes alter starting pressure. |
| `pressure_pa_gauge` | Manifold pressure transducer referenced to atmosphere, Pa, plausible nonnegative. Software ceiling 35,000 Pa for mock only; illustrative moving lower/upper pressures 22,000/9,000 Pa. | Prevents commanding a known infeasible head and stops on excess or inadequate working pressure. A manifold transducer cannot independently certify air exits the intended device. |
| `flow_m3_s` | Calibrated physical **volumetric air flow at the station meter's local pressure and temperature**, converted consistently if the meter reports normalized flow. Mock working band [0.00010, 0.00060) m³/s; example 0.00025 m³/s. | Distinguishes a plausible working flow from a blocked branch or insufficient supply; **air** flow, not water uplift velocity. |
| `motor_temp_c`, `sensor_ok`, `interlock_ok` | Drive temperature (°C), adapter-diagnosed sensor quality and independent hardware safety chain state. Mock software temp trip 60 °C. | A hardware thermal/overpressure cutout must act faster and independently of host/software. |
| `lower_valve_open`, `upper_valve_open` | Independent actual end-position indications, default false; not command echoes on hardware. Treat transit, unknown or invalid position as unproven (`sensor_ok=False`), not as closed. | The compressor is not enabled until selected open and opposite closed, and trips if proof is lost. |
| `surface_present` | Separately qualified surface-band signal; false if evidence is absent; if a sensor is untrustworthy, assert `sensor_ok=False` for the station where appropriate. | Can permit optional upper stage only at the end of the lower pulse; sample while both outputs are off to assess return/sinking separately. |
| `water_density_kg_m3`, `branch_loss_allowance_pa` | 1000 kg/m³ fresh-water approximation and 3000 Pa placeholder pipe/diffuser loss. | Preflight uses (rho*g*h + loss) with g = 9.80665 m/s². Example lower head requirement ≈17.71 kPa gauge, upper ≈5.45 kPa gauge. Measure regulator, branch and diffuser loss with the intended apparatus; these are not regulator settings. |
| Timings | Default 2 s lower, optional 1 s upper, then 3 s pump-off dwell. Valve feedback ≤0.5 s; working pressure and flow due within 0.4 s of pump enable; output lease 0.25 s. | Bounds bursts and forces a new work cycle; these times do not demonstrate debris retention and must be validated against calibrated hardware and process behavior. |

The thresholds and dimensions are initial **bench/test assumptions**, not safe hardware ratings. Measured compressor, diffuser, tubing, pressure-vessel, valving, driver and local regulatory constraints must independently govern commissioning. The supplied `hardware_commissioned=False` default cannot actuate; setting it true alone is not a safety qualification.

## Sequence and integration

```python
from aquahive.uplift import UpliftController, UpliftRequest, UpliftTelemetry

station = UpliftController()  # remains disabled
sample = UpliftTelemetry(0.0, 1.5, 0.25, 0.0, 0.0, 25.0, True, False)
out = station.step(0.0, sample, UpliftRequest())
assert not out.pump_enabled
```

1. Start edge requests lower valve with pump **off**. Once feedback proves the selected path and an acceptable depth, enable the lower pulse and verify pressure/flow.
2. At its end, switch the pump off. If the operator enabled and still permits the second stage **and** surface presence is confirmed, request the upper route, wait for opposite valve closed and selected valve open, then enable the upper pulse. A removed upper permit ends that stage immediately.
3. Turn off compressor and both valves, detect failed closing from feedback, and observe the surface during dwell. With both outputs off, measure dwell through the collector delay; upper-stage decision logic does not guarantee retention. A held start cannot repeat a cycle.
4. Active safety faults latch. Recovery requires valid telemetry, both valves closed, E-stop released, and a deliberate reset while disarmed with start low. An independent hardware trip must also retain its own restart policy after reboot or host disconnect.

**Measurement timing.** Send a coherent physical snapshot. The timestamp is acquisition time, not delivery or frame time. If signals come from separate sensors, retain each acquisition time and publish the oldest time of the validated measurements in the combined snapshot. Reject future or reordered source samples before combining them, and do not relabel cached valve, pressure or flow readings with a newer sensor's time. The controller latches a fault when armed if the snapshot time regresses or the same time carries changed data. It can reuse an identical, still-fresh snapshot, but it cannot treat it as new evidence after a command. The host timestamp is not an actuator acknowledgment. If dispatch can lag the host request, the driver must verify the feedback was acquired after the matched write reached the station, before enabling its compressor output.

**Physical adapter contract.** The outputs express desired states, not the exact electrical ordering. On disable or stage switching, remove compressor power first; an independent regulator, check valves and relief/vent path must prevent dead-heading or trapped pressure even if the host hangs or an outlet fails. Hardware must interlock compressor power against incompatible valve states and independently enforce E-stop, pressure and thermal cutoff. The drive must expire old commands even if this Python process stops (at or after `valid_until_s`, not at the next packet), reject stale supervisory permits, and stay off across boot or reconnect. Ensure all actuator changes after valve feedback are verified on a disconnected-load or supervised test bench before a wet deployment. No compressor/PLC wiring, rated relief selection, field capability, or real uplift has been verified by these tests.

Test from deployment folder: `python -B -m unittest discover -s tests -p test_uplift.py -v`.
