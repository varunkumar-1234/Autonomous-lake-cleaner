# AQUA-HIVE (Aqua-Swarm): working notes

Simulation of uncrewed surface vessels (USVs) that find and collect floating plastic debris on a lake.

- **V0.1**: deterministic 2D swarm model in a prescribed current field (pure Python standard library).
- **V0.2**: reconstructed WAM-V catamaran geometry, controller, ROS 2/Gazebo interface and short OpenFOAM air–water CFD tests.
- **V0.3**: 180-second depth-averaged fleet and hardware comparisons, plus short 3D OpenFOAM startup and refinement diagnostics.

Large solver output lives in the release ZIPs at
https://github.com/varunkumar-1234/Autonomous-lake-cleaner/releases/tag/aqua-hive-v0.3-collaboration-preview, not in Git.
Local copies of downloaded assets: `/Users/preetham.s/Documents/AQUA-HIVE-release-assets/` (outside the repo). Downloaded: V0.3-Reproducible-Suite (SHA-256 verified), V0.3-Moving-Hull-Force-Data.

Where the folders that are not in Git live: V0.2 `artifacts/*` (except `vessel`) in V0.2-OpenFOAM-and-ROS; the V0.3 checks' inputs and `runs/diagnostic-volume-startup-retry` in V0.3-Reproducible-Suite; `runs/diagnostic-volume-extended` in V0.3-Supplementary-Data.

## Run and verify (commands checked on macOS arm64, Python 3.14, numpy 2.4, 2026-12-10)

Run from the version folder.

| Command | Result |
| --- | --- |
| `cd AQUA-HIVE-V0.1 && python3 -B run.py batch` | ~38 s. Regenerates `results/`, including `trajectories.zip` and `playback.html`, which are not in Git. CSVs match the committed ones byte for byte. |
| `cd AQUA-HIVE-V0.1 && python3 -B verify.py` | 7 tests pass. Needs `run.py batch` first, or 2 tests fail on missing `trajectories.zip`. |
| `cd AQUA-HIVE-V0.1 && python3 -B verify_extensions.py` | 25 tests pass in ~4 s. Includes a check that S01-S06 trials still match the committed `results/trials.csv`. |
| `cd AQUA-HIVE-V0.1 && python3 -B run.py extended` | ~37 s. Writes `results-extended/` (S07-S10 vs nominal controls); S11/S12 listed as not run. Reproducible run to run. |
| `cd AQUA-HIVE-V0.2 && python3 -B verify.py` | 9 tests pass. |
| `python3 -B AQUA-HIVE-V0.3/checks.py` | Fails in a bare checkout: needs `AQUA-HIVE-V0.2/artifacts/...` from the release ZIPs. |
| Same, plus `--runs AQUA-HIVE-V0.3/runs`, in a test tree built from `git archive` plus `rsync -a --ignore-existing <extracted V0.3-Reproducible-Suite>/` | 5 tests pass; `--runs` reports `qualified_for_180_s: false` and matches `runs/evidence/3d-qualification.json` exactly. |

Not runnable on this Mac: the `.cmd` launchers (Windows + WSL `aqua-sim` user), all `*.sh` scripts, and anything needing OpenFOAM v2606 (`2606.0~rc2-1`), MPI, ROS 2 Jazzy, Gazebo, FreeCAD or ParaView. None of these are installed here.

## Rules

- Never loosen a threshold, skip a check or edit results to make something pass.
- Never invent measurements or calibration values. Mark them as unknown.
- Don't start 180-second 3D runs until stage 2 passes.
- Ask before any run likely to take more than 30 minutes.
- Work on a new branch, make small commits, and don't push without asking.
- After each stage, report what changed, how you tested it and what still fails, then stop.

Working branch: `aqua-hive-stages` (from `aqua-hive-v0-1-v0-3`). Nothing pushed.

## Stages

| # | Stage | Status |
| --- | --- | --- |
| 1 | Housekeeping: fix doc links to files that are only in the release ZIPs; remove hard-coded paths from the ParaView state file | done (link check: 9 broken → 0; V0.1/V0.2/V0.3 suites pass; state-file path resolves in the extracted suite. Not opened in ParaView, which isn't installed here) |
| 2 | 3D accuracy: why hull force changes >10% with finer mesh or smaller time step; strict mesh check; moving startup that stopped at 0.12 s | not started |
| 3 | Coupled simulation: restart from saved controller state, MPI runs, overlapping-mesh water balance, pump feedback changing the pump boundary during a 3D solve | not started |
| 4 | Benchmarks: Delft 372 resistance, round-jet spreading, drifting-litter flume (ask the user for reference data) | not started |
| 5 | Calibration: fit fleet model to 3D results, validate on held-out three-USV runs (run only after stage 2 passes) | not started |
| 6 | Sensing: debris detection from Gazebo camera images | not started |
| 7 | New features: V0.1 roadmap (vertical debris motion, sensor model, pump and power curves, obstacles and failures, scenarios S07–S12) | blocked: code and 25 tests done; S07-S10 run; S11/S12 and the vertical, sensor-table and power-curve models need measured values (null in `AQUA-HIVE-V0.1/config/extensions.json`) |

Stages 2–6 need an OpenFOAM/ROS/Gazebo machine. Which machine to use has not been decided yet.

Stage 7 notes: extensions live in `AQUA-HIVE-V0.1/features.py`, enabled per scenario only. Baseline check after any V0.1 change: `run.py batch --out <scratch>` and `cmp` every CSV/SVG and `trajectories.zip` against `results/` (RESULTS.md differs only by CRLF and a trailing newline). V0.2 `control.py` loads V0.1 `model.py` by path, so `model.py` must keep loading `features.py` beside itself.

## Known failures and latest 3D accuracy numbers

Gate: relative change in axial hull force ≤ 10% (source: `AQUA-HIVE-V0.3/runs/evidence/fresh-full-launcher-3d-qualification.json`, `AQUA-HIVE-V0.3/RESULTS.md`).

| Check | Change | Pass |
| --- | ---: | --- |
| Fixed hull, medium→fine mesh (original) | 24.3% | No |
| Geometric water fractions, medium→fine | 18.6% | No |
| Geometric fractions + tighter hull refinement | 47.1% | No |
| 8 s mesh comparison, max step 0.020 s | 17.5% | No |
| 8 s fine-grid time step 0.020→0.010 s | 29.2% | No |
| 8 s mesh comparison, max step 0.010 s | 174.5% | No |
| 8 s fine-grid time step 0.010→0.005 s | 59.0% | No |
| Moving 3 USVs, medium→fine (vessels 0/1/2) | 69.7% / 45.9% / 105.2% | No |
| Moving 3 USVs, time-step halving (vessels 0/1/2) | 3.7% / 17.6% / 198.9% | No |

Other open failures:
- Strict mesh check flags some mesh-transition cells (V0.2 fixed-hull cases).
- Clean moving startup reached only 0.12 s, inside the 15 s inlet ramp; the full cross-current was never established.
- Full 180 s 3D pump and baffle runs not executed. Moving-mesh overlap water balance not done. Fleet calibration and held-out validation not done.
- All 180 s surrogate and depth-averaged runs captured 0 debris.
