# AQUA-HIVE continuation results

## Original 3D OpenFOAM

The three-vessel air–water VOF basin remained the qualification target. The original inverse-distance startup stalled even when all hulls were fixed. Both inverse-distance methods produced their first large velocity excursions at the lateral overset fringe near the air–water interface. Geometric initial water fractions alone left that failure in place. The volume-weighted fixed overset case completed 0.012 s, removing the immediate collapse in that control case.

| Initialization and refinement check | First axial force (N) | Second axial force (N) | Relative change | Meets the 10% gate |
| --- | ---: | ---: | ---: | --- |
| Original geometric grids and center-selected volumes | -0.9765 | -1.2135 | 24.3% | No |
| Geometric water fractions | -1.1123 | -0.9049 | 18.6% | No |
| Geometric water fractions and tighter hull refinement | 2.1216 | 1.1214 | 47.1% | No |
| Eight-second mesh comparison, maximum step 0.020 s | -0.7506 | -0.8820 | 17.5% | No |
| Eight-second fine-grid time-step comparison, 0.020 to 0.010 s | -0.8820 | -1.1396 | 29.2% | No |
| Eight-second mesh comparison, maximum step 0.010 s | -0.4152 | -1.1396 | 174.5% | No |
| Eight-second fine-grid time-step comparison, 0.010 to 0.005 s | -1.1396 | -1.8116 | 59.0% | No |

| Startup diagnostic | Latest logged step (s) | Last field sample (s) | Controller exchanges | Normal solver End | Runner code |
| --- | ---: | ---: | ---: | --- | ---: |
| cutcell | 0.00115012 | — | 1 | No | 1 |
| fixed-overset | 0.00107338 | — | 0 | No | 124 |
| hardware-baffles | 0.025 | 0.025 | 1 | Yes | 124 |
| hardware-baffles-retry | 0.025 | 0.025 | 1 | Yes | 0 |
| hardware-pump | 0.025 | 0.025 | 1 | Yes | 0 |
| inverse-cut-moving | 0.00115012 | 0.00115011 | 1 | No | 1 |
| tracking-configured | 0.0011702 | 0.0011702 | 1 | No | 1 |
| volume-cut-fixed | 0.012 | 0.012 | 0 | Yes | 0 |
| volume-cut-moving | 0.0100136 | 0.00951699 | 0 | No | 1 |
| volume-extended | — | 0.12 | 2 | No | 127 |
| volume-startup-retry | 0.12 | 0.12 | 2 | Yes | 0 |

The initial extended run wrote the 0.12 s field and the solver process returned zero. The case runner was modified while that process was active, its final command failed, and its saved solver log was overwritten. The retry used the same input and an unchanged runner. The first baffle solver also wrote its last field, and its outer time limit interrupted publication. The released runner applies its time limit to the solver so copying can finish.

The clean volume-weighted startup finished with 2 controller exchanges and 0 missing velocity samples. The largest recorded fluid speed was 4.98 m/s across both phases. The run ended during the 15 s inlet ramp, before the 0.25 m/s cross-current was established. It verifies startup and controller exchange on the original moving mesh. The solver used about nine wall-clock minutes for this startup on the local WSL machine.

The matched three-USV moving-hull force checks used fixed time steps and measured the terminal force along each vessel's own heading at 0.012 s.

| Vessel | Medium-to-fine axial change | Fine time-step halving change |
| ---: | ---: | ---: |
| 0 | 69.7% | 3.7% |
| 1 | 45.9% | 17.6% |
| 2 | 105.2% | 198.9% |

The short hardware trials check startup and boundary flux only. The table uses the last water-flux measurement from each solver log.

| Trial | Flow hardware | Suction (L/s) | Sum of returns (L/s) | Mismatch |
| --- | --- | ---: | ---: | ---: |
| hardware-pump | collector | 26.000 | 26.000 | 0.000342% |
| hardware-pump | bank | 15.000 | 15.000 | 0% |
| hardware-baffles-retry | collector | 26.000 | 26.000 | 0.00023% |

The original 3D gate requires both a completed moving startup with repeated controller exchanges and passing fixed and moving 3D spatial and time-step axial-force refinement checks. The full 180 s 3D pump and baffle runs have not been executed. An overlapping-cell water balance is also outstanding for the moving mesh. The requested fleet calibration and held-out validation have not been performed.

## Independent depth-averaged runs

The 180 s depth-averaged tests are supporting hydraulic and controller coverage. The cases exercise the hardware configurations and 1, 3, 5, 8, and 12 USVs. These results cannot establish the 3D stability or supply a held-out CFD reference. Under the modeled S01 cross-current, none of the three hardware arms captured a fragment. The clear and pump arms each lost 36 to the outlet. The baffle arm lost 32 and still had four afloat after 180 s.

On the last two depth grids, the final six-gauge velocity norm changed by 0.37%. After subtracting the matched pump-off velocities the pump increment changed by 15.00%. This separates bulk flow reproducibility from the sensitivity of the small localized pump effect.

## Launcher validation

The Windows batch file ran the verification suites from a separately extracted directory with spaces in its name. The versioned bundle contains all three sets of checked source, the original CAD, the reproduction guide, and the evidence used by the numerical gates. See the launch guide for manual runs.
An independent fresh extraction also ran the launcher in pilot mode and rebuilt a completed 4 s fixed-hull OpenFOAM case.
The manual commands in a fresh extraction rebuilt the actuator library and completed the 0.006 s three-vessel smoke case with one controller exchange.

