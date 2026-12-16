# Collector: surface basket and submerged circulation

The **surface opening** is where floating material enters a retaining basket.
A **separate submerged screened intake and return** establish circulation; the
pump alone is not a debris inlet. Physical layout, gate design, retention,
safe debris access, and the local approach region must be validated in water.
This controller asks for a pump run and a gate opening; it does not drive GPIO,
claim a runtime safety rating, or establish a suction/capture radius.

## Inputs, physical meaning, and initial assumptions

| Input | Unit / source | Physical importance and provisional defaults |
|---|---|---|
| `now_s`, `sensors.stamp_s` | s, nonnegative shared monotonic time | Run logic at about 10 Hz. The sensor stamp must be the oldest required datum in the assembled snapshot, not the adapter receive time. Fail closed on data older than 0.30 s, future or regressing samples, duplicate/regressing controller times, or an active controller tick gap beyond 0.30 s. |
| `flow_m3_s` | m³/s, signed, in the collector circulation loop | Define positive as verified suction-to-return flow. A current measurement is not flow. The old digital case used a nominal 0.026 m³/s; 0.018–0.035 m³/s is an unvalidated startup range here, not a pump recommendation. Reverse beyond 0.001 m³/s is a fault. Calibrate sensor sign and installed flow at actual head and backpressure; the reading must not be fabricated from the command. |
| `intake_wet` | bool, positively verified suction submergence | Dry/unknown intake cannot prime or run. Hardware dry-run and electrical protection are separate requirements. |
| `bin_mass_kg` | kg above basket tare, load cell or calibrated estimate | 4.0 kg assumed as placeholder capacity; a jam/volume signal is separate. Water weight, slosh, tare drift and buoyant debris affect mass readings. Set the actual limit below overflow or structural limits. |
| `jammed`, `estop`, `interlock_ok` | bool, physical supervision | Jam/flood/service hatch/thermal/sensor-health checks belong in the local safety adapter. E-stop must interrupt dangerous power independently of Python. Set interlock false for unknown or conflicting gate limit switches, or when shutoff/position confirmation is lost. |
| `gate_open` | bool, open-limit feedback | Not the previous command. Verify both travel endpoints in hardware; the adapter must independently verify safe closure before reset/arming (deassert interlock if closure is unconfirmed in those states). |
| `enable`, `reset` | bool, supervised intent | Disabled by default. Prime for up to 3 s with the gate closed, then require new flow and open-position feedback within 2 s. Enable is not readiness; advertise `ready` to swarm only with verified flow, gate and health. Fault clearing requires enable false, safe fresh sensors, low circulation and a closed gate; separate subsequent enable is required. |
| `CollectorEvent(stamp_s,item_id,kind)` | s, mission-unique item ID, `outer` / `inner` / `retained` | Two physical entry planes, mounted along accepted direction, and a separate downstream basket sensor or inventory confirmation must produce a stable, associated ID. The controller cannot infer identity from a single load-cell delta. At most one event per call; hardware adapter must queue by observation time and withhold unassociated, ambiguous, or duplicate IDs. |

The step method issues no electrical command. Offline code consumes the same
typed interface as a future local HAL.

## Sequence and evidence

1. Disarmed: command pump off and gate closed. An unexpectedly open gate on
   enable or a gate that does not close after disable is a fault.
2. Priming: command circulation only. Accept a fresh qualifying positive flow
   reading newer than the start; then ask the gate to open.
3. Opening: wait for fresh gate-open confirmation. Loss of flow shuts down.
4. Ready: count a verified outer→inner pair on a single ID, strictly ordered
   within 2.0 s. Count capture separately only on a later independent retained
   event within 5.0 s. Events older than 0.50 s or predating this ready interval
   are not consumed. Pauses/faults drop incomplete evidence, not prior counts.
   Counters are lifetime within a controller instance, bounded by a 4,096-ID
   budget (including pending outer hits). Start each mission with fresh storage
   only under supervision. For repeatable event accounting across process loss,
   record durable observations outside this in-memory controller.
5. Fault: request pump off and gate closed; the first fault latches. Reset is
   not permission to resume and simultaneous enable/reset is rejected.

Provide physical containment and fail-closed gate design that cannot trap a
person or wildlife; independent service interlock and E-stop; branch current
and motor/thermal protection; and a local hardware watchdog that imposes off/
closed on missing output, even when Python stops. Bench-test with disengaged
actuators, then validate flow/direction, obstruction and independent retention
evidence under supervision before enabling an actual pump or gate. A sensor
event is not validation of real collection. False classifications or missed
events must not be assumed away by the station or swarm.
