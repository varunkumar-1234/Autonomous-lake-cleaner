# AQUA-HIVE V0.2 — Basin simulation

A surface-recovery simulation using a reconstructed RobotX WAM-V catamaran. The release includes the vessel geometry, numerical basin cases, a ROS 2 controller interface, and pilot evidence. See [RESULTS.md](RESULTS.md) for the run status and verification gates.

## Evidence and entry points

Only **artifacts/vessel** is stored in Git. The other folders are in **AQUA-HIVE-V0.2-OpenFOAM-and-ROS.zip** in the [collaboration prerelease](https://github.com/varunkumar-1234/Autonomous-lake-cleaner/releases/tag/aqua-hive-v0.3-collaboration-preview). **AQUA-HIVE-V0.2-Supplementary-Data.zip** also carries coupled-one-final, hardware-smoke and cfd-pilot. **AQUA-HIVE-V0.3-Reproducible-Suite.zip** carries the coupled-one-final, evidence and study-results-r2 folders that the V0.3 checks read.

| Deliverable | Location |
| --- | --- |
| Completed one-USV lockstep pilot and exchange journal | `artifacts/coupled-one-final` (release ZIP) |
| Matched startup fields for clear basin, bank pump, and guide baffles | `artifacts/hardware-smoke` (release ZIP) |
| Native FreeCAD assembly, STEP, watertight hull STL, SDF, and hydrostatics | [artifacts/vessel](artifacts/vessel) |
| Physical air–water fixed-hull pilot and ParaView-readable fields | `artifacts/cfd-pilot` (release ZIP) |
| CFD comparison data and replay | `artifacts/evidence` (release ZIP) |
| Compact ROS/Gazebo illustration of the assembled basin | `artifacts/gazebo` (release ZIP) |
| 180-second closed-loop controller integration checks using uncalibrated hydrodynamics | `artifacts/integration-study` (release ZIP) |
| Current, vessel-count, and hardware case generator | [cfd.py](cfd.py) |
| Moving overset and live controller case generator | [overset.py](overset.py) |

Adjacent **AQUA-HIVE-V0.1** provides the original planner, defaults, and scenario releases. The V0.2 controller calls the V0.1 DBSCAN, assignment, search, and handover planner with timestamped observations. It uses its own actuator conversion, filtering adapter, obstacle response, and current compensation.

## Environment and reproducibility

The local execution environment is Ubuntu 24.04 WSL2 with an ordinary simulation user. The observed package versions are OpenCFD OpenFOAM **2606.0~rc2-1**, ROS 2 Jazzy base **0.11.0-1noble.20261105.164630**, ROS Gazebo bridge meta-package **1.0.25-1noble.20261105.155008**, Gazebo Sim **8.15.0**, and ParaView **5.11.2**. FreeCAD **1.1.4** exported the CAD files on Windows. The installation log reports the repo-provided OpenFOAM release candidate, rather than assuming the final package revision.

In Ubuntu, launch the following from **AQUA-HIVE-V0.2**. Use an ordinary account because OpenFOAM compiles the generated cases' boundary and source code. The output names must be new.

~~~bash
python3 -B verify.py
python3 -B cfd.py work/pilot-input --duration 4
bash run_cfd.sh work/pilot-input work/pilot-result
python3 -B inspect_cfd.py work/pilot-result --out work/evidence

bash build_foam.sh
python3 -B overset.py work/coupled-input --coupled --duration .105
bash run_overset.sh work/coupled-input work/coupled-result

python3 -B study.py work/fixed-study
python3 -B study.py work/integration-study --integration
bash verify_ros.sh
~~~

Use **cfd.py --help** for cardinal current directions, speed, ramps, mesh size, vessel count, and fixed hardware. Use **--full** for the 52 × 34 × 2.5 m basin. The smaller 12 × 8 × 2.5 m tank is for inexpensive development. Fixed-hull CFD can use **--hardware pump** or **--hardware baffles** and **--collector** independently. The moving-case generator accepts **--fleet 3 --full**, **--jets-off**, and the same pump or baffle configurations. Its coupled wrapper uses one OpenFOAM process. It does not support MPI lockstep or restart from a saved controller state.

The project runs the numerical solvers inside WSL's native filesystem, then publishes the saved case folders back to the project directory. Each run records its final solver status and logs. A failed run is retained for diagnosis. Use **basin.foam** in ParaView to inspect the actual fields. The generated ParaView state uses the original case path. When moving the package, remap it to the bundled case.

## Models and limits

- **Vessel.** The hull derives from the published 3.91 m length and 2.44 m beam. The panel sections, mass distribution, fittings, and rigid suspension are engineering reconstructions. Nominal loading is 255 kg. The CAD loft and STL share the section table in **vessel.json**. The overset pilot uses the diagonal inertia approximation. The propulsion power model interpolates signed 24 V bollard points from the public T500 test data. The Gazebo world provides the vessel and camera geometries for inspection. Its water visual does not solve the fluid. [RobotX reference dimensions](https://robonation.org/app/uploads/sites/2/2019/09/WAM-V-USVx-for-RobotX-Service-and-Operation-Manual-rev_1.pdf) · [T500 test constants](https://bluerobotics.com/store/thrusters/t100-t200-thrusters/t500-thruster/)
- **Fixed fluid cases.** OpenFOAM solves transient incompressible air–water VOF using gravity, surface tension and laminar viscosity for these developmental cases. The inlet prescribes a depth-limited ramp and the outlet uses reduced pressure, so net water balance is measured after the solve. No-slip geometry represents the hulls and baffles. Matched suction and return patches represent the stationary collector and pump where enabled. The short runs cannot establish developed turbulent wakes, steering-nozzle spread, or collector capture efficiency.
- **Moving cases.** Each twin hull has its own overset zone and a Newmark motion integrator. Force integration on the hull uses the resolved fluid. The controller bridge exchanges vessel pose, local velocities, virtual observations, and commands every 0.1 simulated seconds. It supplies forces and moments to the hulls and applies a corresponding localized force to the water. This steering/propulsion source is an engineering approximation. The moving on-board nozzle intake and discharge are not resolved together. A deterministic virtual sensor uses stable IDs and a field of view. It does not process Gazebo camera pixels.
- **Debris and hardware.** Floats use simplified fragment, film, and capped-bottle dimensions and effective buoyancy. The companion advances them using the sampled water flow, explicit finite-body hull and baffle contact, and a directional crossing criterion at the ideal collector screen. The 180-second Python integration check uses independent approximate current terms with manual or feedback control of the bank pump. Its pump feedback does not yet change the CFD boundary condition during a solve.
- **Comparison policy.** Only use CFD results whose mesh and time-step evidence passes the limits for the metric under study. Show strict mesh failures and potential load sensitivity. Delft 372 experimental resistance, round-jet spreading, and published flume litter drift are external validation targets. The dataset must be matched to each case before fitting coefficients or calling a fleet result CFD-calibrated. [Delft 372 tests](https://research.tudelft.nl/en/publications/experimental-results-of-motions-hydrodynamic-coefficients-and-wav/) · [Jet benchmark](https://doi.org/10.1017/S002211209400323X) · [Debris flume data](https://doi.org/10.1029/2023JC020661)
