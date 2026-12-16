# AQUA-HIVE / Aqua-Swarm

Digital simulation of plastic debris uplift, detection, and recovery by uncrewed surface vessels.

| Version | Start here | What it covers |
| --- | --- | --- |
| V0.1 | [Guide](AQUA-HIVE-V0.1/README.md) · [results](AQUA-HIVE-V0.1/results/) | Swarm behavior in prescribed flow |
| V0.2 | [Guide](AQUA-HIVE-V0.2/README.md) · [results](AQUA-HIVE-V0.2/RESULTS.md) | Vessel geometry, controller and short OpenFOAM tests |
| V0.3 | [Launch guide](AQUA-HIVE-V0.3/LAUNCH-GUIDE.md) · [results](AQUA-HIVE-V0.3/RESULTS.md) | 180-second depth-averaged comparisons and separate short 3D diagnostics |

## Deployment software (independent of the simulations)

Start with [AQUA-HIVE Deployment](AQUA-HIVE-DEPLOYMENT/README.md) for perception, fleet herding, per-boat control, staged air uplift, and physical collection. [Physical assumptions and required inputs](AQUA-HIVE-DEPLOYMENT/PHYSICAL-ASSUMPTIONS.md) documents SI units, example limits, and what must be measured before bench or field deployment. The included tests and replay do not energize hardware or qualify the 3D solver.

## Reproduce and review

- Review code, reports and comparison CSVs in this Git tree. A source checkout is not the full replay or verification bundle.
- Use [the collaboration prerelease](https://github.com/varunkumar-1234/Autonomous-lake-cleaner/releases/tag/aqua-hive-v0.3-collaboration-preview) for versioned ZIP downloads. For V0.3, extract the reproducible suite into a fresh folder and keep its three sibling version directories together. Follow the V0.3 launch guide. Do not overlay version archives into an existing checkout.
- The collaboration prerelease predates the later source-checkout fixes in this draft branch. Its ZIPs are frozen earlier records; the newest rebuilt reproducible ZIP is currently a local workspace artifact.\n- [Fresh-extract and GitHub-checkout validation](AQUA-HIVE-V0.3/LAUNCHER-VALIDATION.md) records what each launcher actually completed.\n- The full 180-second 3D comparison has **not** qualified: the short moving startup passed, but mesh and time-step force changes did not meet the 10% convergence target. The completed 180-second runs used the depth-averaged model.

## Contribute

Create a branch and open a PR. Say which version and scenario changed, record parameters and seeds, and include the command and result used to verify it. Keep version folder names as-is because the launchers reference them. Use `AQUA-HIVE-V0.x-<purpose>.zip` for named release assets. Put large solver output in versioned release assets, not in Git history; keep summaries and small test fixtures in Git.
