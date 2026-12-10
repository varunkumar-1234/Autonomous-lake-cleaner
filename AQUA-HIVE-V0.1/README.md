# AQUA-HIVE V0.1

AQUA-SWARM’s first implementation is a deterministic, two-dimensional L1 experiment on surface debris recovery. Autonomous unmanned surface vehicles (USVs) use virtual debris detections and directional current fields to shepherd particles toward a stationary active collector. Python 3.10 or later and the standard library are sufficient.

## Run

Open a terminal in this folder.

~~~powershell
python -B run.py batch
python -B run.py one --scenario S03 --fleet 5 --seed 41201 --out single-run
python -B verify.py
~~~

The batch command regenerates the files in **results**. Set **--out** to create a separate run directory. Open **results/playback.html** in a browser for offline playback. Use **--jets-off** on a single run to remove jet actuation while retaining the fleet’s sensing and navigation. A fleet of zero leaves the collector and ambient drift active.

## Deliverables

| File | Contents |
| --- | --- |
| [config/defaults.json](config/defaults.json) | SI units, common bounds, hydrokinematic coefficients, controls and fleet configuration |
| [scenarios](scenarios) | Six layouts, reference coordinates and material labels, paired seeds and ambient current overrides |
| [results/RESULTS.md](results/RESULTS.md) | Comparative findings and numerical check |
| `results/playback.html` | Scrubbable animation of 42 reference runs, with both controls for each layout |
| `results/recordings` | Six looping GIF recordings of the five-USV reference trials |
| `results/trajectories.zip` | One trajectory CSV per trial, sampled every 2 s |
| [results/trials.csv](results/trials.csv) | Metrics for all 210 primary trials |
| [results/by_scenario.csv](results/by_scenario.csv) and [results/by_fleet.csv](results/by_fleet.csv) | Means, sample SDs, valid-trial counts, recovery ranges and collision metrics |
| [results/recovery_by_fleet.svg](results/recovery_by_fleet.svg) and [results/energy_by_fleet.svg](results/energy_by_fleet.svg) | Recovery and modeled energy plots |
| [results/timestep_sensitivity.csv](results/timestep_sensitivity.csv) | Single-case 0.5 s, 0.25 s and 0.125 s sensitivity check |

The playback, recordings and trajectory archive are not stored in Git. Run **python -B run.py batch** to regenerate them, or take them from **AQUA-HIVE-V0.1-Swarm-Simulation.zip** in the [collaboration prerelease](https://github.com/varunkumar-1234/Autonomous-lake-cleaner/releases/tag/aqua-hive-v0.3-collaboration-preview). **verify.py** reads **results/trajectories.zip**, so run the batch first in a fresh checkout.

Gold dots in the GIFs represent uncaptured particles. Blue dots are USVs, and short lines show active jet direction. The bright teal ring marks the capture radius. The wider circle marks intake influence. Grid spacing is 5 m.

## Experiment design

The water body measures 52 m × 34 m. The origin is at the lower left, and the collector is at (46 m, 17 m). Each layout starts with 36 particles on the surface and up to 12 vessels at fixed stations. Layouts S01–S06 represent scattered debris, a dense cluster, multiple clusters, a line, boundary debris, and a cluster with isolated debris. The common JSON specifies ordered vessel starts. Fleet sizes use the first N stations. The first seed uses the listed particle coordinates exactly. The other four seeds apply independent uniform x/y offsets of up to ±0.55 m, clipped inside the domain. All fleets and controls use matched initial coordinates and sensor random-number streams within each scenario-seed pair.

Every trial uses 180 s of modeled time, including trials that complete early. Each of the six layouts has five seeds crossed with active fleets of 1, 3, 5, 8 and 12 USVs, a collector-only control, and a five-USV jets-off control. The time-step sensitivity case is additional. The layout and fleet CSV summaries report descriptive statistics across matched runs.

## Surface transport and navigation

Let **x** denote horizontal particle position. The model evaluates a prescribed velocity field at **x**,

~~~text
u(x) = limit(U + intake(x) + sum(jet_j(x)), u_max)
x_next = clip_to_domain(x + dt * mobility * u(x))
~~~

Here **U** is the uniform ambient velocity. The intake field is directed toward the collector. Its magnitude is **V_i · max(0, 1 − r/R_i)** for positive range **r**, where **R_i** is its influence radius. The intake contribution is zero at its center. Capture is checked after advection. An uncaptured particle within 1.6 m is eligible, with priority by distance and then particle ID. A token bucket replenishes at two particles per second with a burst ceiling of two. Captured particles are retained at the recorded capture location and removed from sensing and transport.

The directional field from active jet **j**, with axial and cross-axis coordinates **s** and **n**, is

~~~text
jet_j = V_j * exp(-s/L - 0.5 * (n/(w0 + k*s))^2) * jet_direction
~~~

It is zero outside **0 < s < jet_range**. The available settings include range, centerline speed, decay length, spreading, speed cap, and jet direction and alignment thresholds. The Gaussian profile is a surrogate. Jet contributions superpose before the cap, with no fluid-interference or pressure solve. The collector field is radially symmetric. The closed rectangular walls clip horizontal displacements and prevent exits. The model does not compute a compensating return flow.

The integration is explicit Euler for particles. At each step the vessel position controller forms a velocity demand with speed and acceleration limits plus pairwise repulsion and lateral avoidance. Vessel positions advance with the bounded updated velocity. A swept-disc check can block proposed moves to avoid overlap within a step. Vessel bodies use geometric radii of 0.55 m. Jet and collector forces do not feed back into hull motion.

## Sensing and shepherding

Each one-second scan can report one observation per uncaptured particle within range of the nearest USV. The model applies a Bernoulli miss and independent Gaussian x/y noise with distance-dependent scale. Observations carry stable virtual IDs. The shared map uses an alpha-beta update for position and velocity, an observation-noise scale, a finite track lifetime and confirmed collector handover. The exported sigma is the input per-axis observation noise, not the posterior tracking uncertainty. Association, classification and communication are idealized. False alarms are disabled.

The controller predicts horizontal track positions and applies DBSCAN. It assigns unclustered tracks as individual targets. Large clusters may be split into transverse groups to form several pushing stations. A deterministic greedy assignment uses vessel travel cost, target position, group size and an assignment persistence term. Vessels aim jets toward particles from the collector-opposite side, with diagonal approaches at boundaries. Vessels sweep waypoints when the map is empty and return to their stations when excess capacity is available. The collector takes over from the jet controller at a nominal 4 m handover radius.

DBSCAN reference. [Ester et al., KDD 1996](https://cdn.aaai.org/KDD/1996/KDD96-037.pdf).

## Outputs and metric definitions

The archive stores truth and estimated tracks separately. **debris** rows give particle state, material and capture time. **vessel** rows give horizontal position, velocity, jet direction and controller role. **track** rows give the last filtered position and velocity, last update time and observation-noise scale. Trajectory samples retain all captured debris at their capture locations for accounting.

- **Recovery** is captured particles divided by initial surface particles. Time to 50% is blank if the threshold was never reached. Capture times are measured at simulation steps.
- **Energy** integrates constant collector pump power, vessel idle draw, a cubic propulsion power proxy based on vessel speed, and constant draw while each jet is active. Energy per capture is undefined in zero-capture trials.
- **Dispersion** is the RMS radial spread of the current uncaptured set around its centroid. A shrinking set can affect this statistic as well as particle motion.
- **Sensing** includes conditional detection rate among in-range opportunities, detection fraction across all uncaptured scan opportunities, and horizontal RMS measurement error against truth for reported observations.
- **Collision pair-steps** count each hull pair and integration step whose swept separation drops below the sum of hull radii. Interventions and minimum swept separation are reported separately.

## Fidelity and remaining interfaces

The density labels identify particles in the experiment. Their mobility values are assumptions for already-floating debris, including PET and PVC. They carry no implication about actual material buoyancy, release or surface residence. The model has no vertical axis, bubble dynamics, sediment, hydrodynamic mass balance, physical power curve, environmental obstacle, fleet failure or communication outage. The one-case time-step comparison characterizes numerical sensitivity in the L1 controller and gives no CFD validation.

For the staged AQUA-SWARM program, **flow_at** is the current-field interface for CFD calibration, **transport** is the surface particle update, **observe** is the simulated sensor interface, and **navigate** owns vessel dynamics and actuation. The next fidelity levels require vertical buoyancy and re-sinking, calibrated sensor observations, CAD and numerical fluid analysis, and coupled bed-to-collector verification. Scenarios S07–S12 belong to later swarm and integration work.
