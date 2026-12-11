# Fresh-extract launcher validation

The launchers were run from separate extractions under folders with spaces in their names on Windows with Ubuntu 24.04 WSL2, OpenFOAM v2606, ROS 2 Jazzy, and ParaView. This records observed runs; it is not a claim of qualified 180-second three-dimensional CFD.

| Launcher | Observed result |
| --- | --- |
| V0.1 `Run-AQUA-HIVE-V0.1.cmd` | Seven checks passed; all 210 S01–S06 trials completed; `reproduced-results/trials.csv`, trajectories, and playback were written. The console stayed at its interactive `pause` after the work. |
| V0.2 `Run-AQUA-HIVE-V0.2.cmd` | Nine checks passed; the four-second fixed-hull pilot, 0.105-second one-USV coupled pilot, six integration arms, and ROS 2 round trip completed; exit status 0. |
| V0.3 `Run-AQUA-HIVE-V0.3.cmd pilot` | All 21 cross-version checks passed; a new four-second fixed-hull OpenFOAM pilot completed; exit status 0. |
| Root `Run-AQUA-HIVE.cmd all` | All 21 checks passed. It rebuilt the 180-second depth-averaged hardware and fleet matrix, six 12-USV layouts, V0.1 batch, ROS loopback, actuator library, fixed and moving OpenFOAM diagnostics, and ParaView replay. It returned status **3** at the numerical qualification gate. |

The root `all` run was extracted as `Aqua Full Launcher Test` and wrote `AQUA-HIVE-V0.3/runs/20261210-030735-372645` there. Its 3D qualification and moving-hull force records are copied to `runs/evidence/fresh-full-3d-qualification.json` and `runs/evidence/fresh-full-moving-loads.json` in this release. The clean three-USV moving startup reached 0.12 simulated seconds with two controller exchanges; the replay step loaded its field. The original moving force study had medium-to-fine axial changes of 69.65%, 45.87%, and 105.22%, and fine time-step halving changes of 3.66%, 17.58%, and 198.93% for vessels 0–2. Both comparisons must be below 10% for every vessel, so the gate remained closed.

A separate clean checkout of GitHub branch `aqua-hive-v0-1-v0-3` ran `Run-AQUA-HIVE.cmd verify` with exit status 0. It regenerated the missing V0.1 replay and trajectories, passed all 21 checks, and labeled its qualification record as archived evidence because the branch does not contain the raw solver cases. This checks the hosted source launcher separately from the full ZIP.

The 180-second **3D** pump and baffle runs and held-out CFD fleet calibration were consequently not executed. The independent 180-second depth-averaged runs are labeled separately in `RESULTS.md`. To reproduce the gate, extract `AQUA-HIVE-Reproducible.zip`, run `Run-AQUA-HIVE.cmd all`, then inspect the timestamped run's `3d-qualification.json` and `logs/` directory. A successful pilot has exit status 0; status 3 from `all` means the full launcher worked but numerical qualification stopped the long 3D stage.
