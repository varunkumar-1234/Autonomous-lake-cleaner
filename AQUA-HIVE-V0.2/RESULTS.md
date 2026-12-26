# AQUA-HIVE V0.2 pilot results

## Mechanical reference

The reconstructed RobotX catamaran is 3.91 m long and 2.44 m in beam. Its modeled load is **255 kg**, displacing **0.25546 m³** at **150 mm** midships draft. The published nominal full-load draft is approximately 165 mm. Its native CAD, STEP, hull mesh, and mass-property file are included. The shape between published dimensions, machinery placements, and rigid suspension are assumptions.

## Air–water CFD and verification

The fixed-hull pilots used a 12 × 8 × 2.5 m tank, a 0.25 m/s following current, and a 4 s modeled interval. Each final force is the total traction output at 4 s. The sign convention follows the basin x and z axes.

| Case | Cells | Axial force (N) | Vertical force (N) | Water-volume error |
| --- | ---: | ---: | ---: | ---: |
| Coarse | 10,854 | -11.276 | 2225.1 | 0.034% |
| Medium | 24,098 | -0.977 | 2196.9 | 0.110% |
| Fine | 54,693 | -1.214 | 2343.1 | 0.114% |
| Coarse, half maximum time step | 10,854 | -11.976 | 2222.8 | 0.055% |
| No hull | 3,888 | — | — | 0.106% |

The medium-to-fine vertical force changed by **6.7%**. The axial force changed by **24%**, above the 10% verification target. Some mesh-transition cells were also flagged in the strict geometry check. The water-balance checks apply to these short fixed cases. No benchmark comparison of Delft resistance, jet spreading, or debris drift has qualified these fields for fleet calibration. The finest axial force should therefore be treated as a pilot measurement.

## Coupling and fixed hardware

| CFD pilot | Status | Controller epochs | Peak reported hull speed |
| --- | --- | ---: | ---: |
| One-vessel controller pilot | Completed modeled interval | 2 | 0.01596 m/s |
| Three-vessel controller pilot | Stopped at 0.00552411 s of 0.12 s | 1 | 3.893e+04 m/s |
| Passive overset diagnostic | Stopped at 0.165955 s of 0.75 s | — | 0.1359 m/s |

The final one-vessel pilot ran for 0.105 simulated seconds and took about 2 minutes 35 seconds of local solver time. It returned two steering-jet commands and all requested particle velocity samples. This case verifies the software exchange at startup.

Controller epochs exchange CFD water samples and vessel states with the observation filter and planner. The short one-vessel case has no operating collector. The three-hull startup produced unrealistic motion and a collapsing solver time step. These pilots do not establish 180-second closed-loop recovery. The ROS 2 observation-to-command round trip, Gazebo schema and five-step scene load, and ParaView reader were verified independently.

| Prescribed-hull hardware case | Status |
| --- | --- |
| Unobstructed basin | Completed modeled interval |
| Recirculation pump | Completed modeled interval |
| Guide baffles | Completed modeled interval |
| Unobstructed startup | Completed modeled interval |
| Pump startup | Completed modeled interval |
| Baffle startup | Completed modeled interval |

The 0.05 s startup arms share the current, collector, and stationary hull placements. The bank pump met its configured 15 L/s intake and 7.5 L/s per return. See the matched velocity and pressure sampling and the measured port-flow CSVs in artifacts/evidence, which is in the AQUA-HIVE-V0.2-OpenFOAM-and-ROS.zip and AQUA-HIVE-V0.3-Reproducible-Suite.zip release assets. These short intervals do not establish steady recirculation or recovery benefit.

## Uncalibrated 180-second controller comparison

These paired cross-current runs use the Python hydrodynamic surrogate. They are useful as controller and collection-accounting integration checks. They start from the same scattered S01 layout at a 0.25 m/s cross-current reached over 15 s.

| Configuration | Captured | Escaped | Stranded | Floating | Modeled energy (Wh) | Contact impulse (N·s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| one | 0 | 36 | 0 | 0 | 40.80 | 7.3055 |
| three baffles | 0 | 36 | 0 | 0 | 67.18 | 20.9228 |
| three jets off | 0 | 36 | 0 | 0 | 66.16 | 29.3430 |
| three jets on | 0 | 35 | 0 | 1 | 65.58 | 16.7795 |
| three pump feedback | 0 | 36 | 0 | 0 | 84.48 | 11.3918 |
| three pump manual | 0 | 36 | 0 | 0 | 81.56 | 4.2672 |

A separate prescribed-hull contact check produced a contact impulse only on the grazing routes. The no-hull and clear-route trajectories provide the two controls. The recorded impulse is a geometric contact-model result.

There were zero captures in these integration runs, so energy per capture is undefined. The flows and cross-current authority of the nozzle and bank hardware remain unverified.

## Acceptance gates still open

- Stable 180-second fluid–robot–debris recovery for one USV and each matched three-USV arm.
- Published component benchmarking, a resolved nozzle and representative fragment comparison, and a validated moving-overset water balance.
- CFD-based fitting and held-out three-USV validation before publishing any calibrated 1–12 USV comparison.
- Live camera observations and pump feedback connected to the coupled CFD execution.
