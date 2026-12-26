# AQUA-HIVE V0.1 results

The experiment crossed six debris layouts with five paired seeds and five active fleet sizes. It also ran collector-only and five-USV jets-off controls for each scenario and seed. All captures start with debris already at the surface.

The highest mean recovery was **96.9%** with **12 USVs**. The lowest mean modeled energy per captured particle among active fleets was **0.927 Wh** with **1 USV**.

The collector alone recovered **4.5%** on average. With five USVs, recovery was **91.9%** with jets and **4.5%** with jets disabled. The controls share the same modeled intake, drift, initial layouts and observation random streams.

Eight USVs recovered **96.0%**, 0.9 percentage points below the highest mean, while drawing **20% less modeled energy**. Boundary debris had the lowest mean recovery at every active fleet size.

| Fleet | Mean recovery | Mean energy | Mean Wh per capture | Trials reaching 50% |
| --- | ---: | ---: | ---: | ---: |
| Collector only | 4.5% | 6.00 Wh | 2.800 | 0 / 30 |
| 1 USV | 58.1% | 16.19 Wh | 0.927 | 20 / 30 |
| 3 USVs | 86.5% | 31.43 Wh | 1.089 | 29 / 30 |
| 5 USVs | 91.9% | 42.11 Wh | 1.340 | 30 / 30 |
| 8 USVs | 96.0% | 54.31 Wh | 1.600 | 30 / 30 |
| 12 USVs | 96.9% | 67.86 Wh | 1.967 | 30 / 30 |
| 5 USVs, jets off | 4.5% | 12.82 Wh | 5.862 | 0 / 30 |

## Recovery by layout

Each cell is the mean of five seeds. The CSV includes within-layout SD and range.

| Layout | 1 USV | 3 USVs | 5 USVs | 8 USVs | 12 USVs |
| --- | ---: | ---: | ---: | ---: | ---: |
| S01 Randomly scattered debris | 37.8% | 70.0% | 88.9% | 97.2% | 99.4% |
| S02 Single dense cluster | 87.2% | 100.0% | 100.0% | 100.0% | 100.0% |
| S03 Multiple independent clusters | 65.6% | 97.2% | 98.3% | 100.0% | 100.0% |
| S04 Linear debris distribution | 63.3% | 100.0% | 100.0% | 99.4% | 100.0% |
| S05 Boundary debris | 25.6% | 54.4% | 63.9% | 79.4% | 82.2% |
| S06 Main cluster with isolated debris | 68.9% | 97.2% | 100.0% | 100.0% | 100.0% |

## Numerical checks

The recorded overlap count was **0 pair-steps**. The model applies a swept hull exclusion constraint, so this metric measures the simulated geometry and control logic.

For S03 with five USVs and seed 41201, steps of 0.25 s and 0.125 s yielded **100.0%** and **100.0%** final recovery, respectively. Last capture occurred at **104 s** and **93.875 s**, respectively. The time-step CSV includes three step sizes. The mesh-free model has no spatial convergence test.

## Interpretation

These are L1 simulated surface-recovery and power-model outputs. The jet, intake, energy, sensor and material mobility coefficients are uncalibrated. Physical recovery, pump sizing and energy efficiency remain research hypotheses. Bed release, ascent, sediment disturbance, re-sinking and fault tolerance were outside this experiment.

Energy per capture averages trial-level ratios for trials with at least one capture. Its valid-trial count and the count for the half-recovery timing are available in the CSV summaries.

