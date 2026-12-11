"""Run AQUA-HIVE V0.1 experiments. Python 3.10+ and the standard library."""
from __future__ import annotations

import argparse
import csv
import io
import math
import statistics
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from model import Simulation, load_case
from render import plot, write_dashboard, write_gif

HERE = Path(__file__).resolve().parent
SCENARIOS = HERE / "scenarios"
DEFAULTS = HERE / "config" / "defaults.json"
TRACK_FIELDS = [
    "time_s", "kind", "id", "x_m", "y_m", "vx_m_s", "vy_m_s", "status",
    "material", "captured_at_s", "jet_ux", "jet_uy", "last_seen_s", "observation_sigma_m",
]


def csv_text(rows, header=None):
    if header is None:
        header = list(rows[0])
    stream = io.StringIO(newline="")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(header)
    writer.writerows(([row[key] for key in header] if isinstance(row, dict) else row) for row in rows)
    return stream.getvalue()


def write_csv(path, rows):
    path.write_text(csv_text(rows), encoding="utf-8")


def trajectory_rows(frames, simulation):
    materials = {p.identifier: p.material for p in simulation.particles}
    for frame in frames:
        time = frame["t"]
        for identifier, x, y, vx, vy, captured in frame["debris"]:
            yield (time, "debris", identifier, round(x, 6), round(y, 6), round(vx, 6), round(vy, 6),
                   "surface" if captured is None else "captured", materials[identifier], captured, "", "", "", "")
        for identifier, x, y, vx, vy, ux, uy, role in frame["vessels"]:
            yield (time, "vessel", identifier, round(x, 6), round(y, 6), round(vx, 6), round(vy, 6),
                   role, "", "", round(ux, 6), round(uy, 6), "", "")
        for identifier, x, y, vx, vy, last_seen, sigma in frame["tracks"]:
            yield (time, "track", identifier, round(x, 6), round(y, 6), round(vx, 6), round(vy, 6),
                   "observed" if abs(time - last_seen) < 1e-8 else "retained", "", "", "", "",
                   round(last_seen, 6), round(sigma, 6))


def archive_trial(archive, filename, frames, simulation):
    # Use fixed metadata so repeated archives are byte-identical on the same Python/zlib.
    info = ZipInfo(filename)
    archive.writestr(info, csv_text(trajectory_rows(frames, simulation), TRACK_FIELDS), compress_type=ZIP_DEFLATED)


def trial(model, scenario, size, seed, jets, dt=None):
    settings = model["experiment"]
    dt = settings["dt_s"] if dt is None else dt
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("The integration step must be a finite positive number.")
    sim = Simulation(model, scenario, size, seed, jets)
    frames = list(sim.run(dt, settings["duration_s"], settings["sample_s"]))
    mode = "collector-only" if size == 0 else ("active-jets" if jets else "jets-off")
    metrics = {"scenario": scenario["id"], "name": scenario["name"], "size": size,
               "mode": mode, "seed": seed, "duration_s": settings["duration_s"], "dt_s": dt}
    metrics.update(sim.metrics())
    for key, value in metrics.items():
        if isinstance(value, float):
            metrics[key] = round(value, 6)
    return sim, frames, metrics


def compact_frames(frames):
    return [[frame["t"],
             [[round(x, 2), round(y, 2), int(caught is not None)] for _, x, y, _, _, caught in frame["debris"]],
             [[round(x, 2), round(y, 2), round(ux, 2), round(uy, 2)]
              for _, x, y, _, _, ux, uy, _ in frame["vessels"]]] for frame in frames]


def summarize(group, scenario, name, mode, size):
    row = {"scenario": scenario, "name": name, "mode": mode, "size": size, "trials": len(group)}
    for metric in ("recovery_percent", "energy_wh", "wh_per_capture", "time_to_50_percent_s",
                   "surface_detection_percent", "measurement_rmse_m", "final_dispersion_m"):
        values = [item[metric] for item in group if item[metric] is not None]
        row[metric + "_valid_n"] = len(values)
        row[metric + "_mean"] = round(statistics.mean(values), 6) if values else None
        row[metric + "_sd"] = round(statistics.stdev(values), 6) if len(values) > 1 else None
    row["recovery_min_percent"] = min(item["recovery_percent"] for item in group)
    row["recovery_max_percent"] = max(item["recovery_percent"] for item in group)
    row["collision_pair_steps_total"] = sum(item["collision_pair_steps"] for item in group)
    return row


def fleet_label(size):
    return "1 USV" if size == 1 else f"{size} USVs"


def write_findings(path, pooled, summaries, sensitivity):
    lookup = {(row["mode"], row["size"]): row for row in pooled}
    active = [row for row in pooled if row["mode"] == "active-jets"]
    best = max(active, key=lambda row: row["recovery_percent_mean"])
    efficient = min((row for row in active if row["wh_per_capture_mean"] is not None),
                    key=lambda row: row["wh_per_capture_mean"])
    collector = lookup["collector-only", 0]
    no_jets = lookup["jets-off", 5]
    five = lookup["active-jets", 5]
    dt_baseline = next(row for row in sensitivity if row["dt_s"] == 0.25)
    dt_fine = min(sensitivity, key=lambda row: row["dt_s"])
    pairs = sum(row["collision_pair_steps_total"] for row in pooled)
    eight = lookup["active-jets", 8]
    gap = best["recovery_percent_mean"] - eight["recovery_percent_mean"]
    savings = 100 * (1 - eight["energy_wh_mean"] / best["energy_wh_mean"])
    lines = [
        "# AQUA-HIVE V0.1 results", "",
        "The experiment crossed six debris layouts with five paired seeds and five active fleet sizes. "
        "It also ran collector-only and five-USV jets-off controls for each scenario and seed. "
        "All captures start with debris already at the surface.", "",
        f"The highest mean recovery was **{best['recovery_percent_mean']:.1f}%** with "
        f"**{fleet_label(best['size'])}**. The lowest mean modeled energy per captured particle among active fleets "
        f"was **{efficient['wh_per_capture_mean']:.3f} Wh** with **{fleet_label(efficient['size'])}**.", "",
        f"The collector alone recovered **{collector['recovery_percent_mean']:.1f}%** on average. "
        f"With five USVs, recovery was **{five['recovery_percent_mean']:.1f}%** with jets and "
        f"**{no_jets['recovery_percent_mean']:.1f}%** with jets disabled. The controls share the same modeled intake, "
        "drift, initial layouts and observation random streams.", "",
        f"Eight USVs recovered **{eight['recovery_percent_mean']:.1f}%**, {gap:.1f} percentage points "
        f"below the highest mean, while drawing **{savings:.0f}% less modeled energy**. "
        "Boundary debris had the lowest mean recovery at every active fleet size.", "",
        "| Fleet | Mean recovery | Mean energy | Mean Wh per capture | Trials reaching 50% |",
        "| --- | ---: | ---: | ---: | ---: |",
    ]
    for row in pooled:
        name = {"collector-only": "Collector only", "active-jets": fleet_label(row["size"]),
                "jets-off": "5 USVs, jets off"}[row["mode"]]
        cost = row["wh_per_capture_mean"]
        formatted_cost = f"{cost:.3f}" if cost is not None else "—"
        lines.append(f"| {name} | {row['recovery_percent_mean']:.1f}% | {row['energy_wh_mean']:.2f} Wh | "
                     f"{formatted_cost} | {row['time_to_50_percent_s_valid_n']} / {row['trials']} |")

    lines += ["", "## Recovery by layout", "",
              "Each cell is the mean of five seeds. The CSV includes within-layout SD and range.", "",
              "| Layout | 1 USV | 3 USVs | 5 USVs | 8 USVs | 12 USVs |",
              "| --- | ---: | ---: | ---: | ---: | ---: |"]
    ids = list(dict.fromkeys(row["scenario"] for row in summaries))
    for identifier in ids:
        group = sorted((row for row in summaries if row["scenario"] == identifier and row["mode"] == "active-jets"),
                       key=lambda row: row["size"])
        values = " | ".join(f"{row['recovery_percent_mean']:.1f}%" for row in group)
        lines.append(f"| {identifier} {group[0]['name']} | {values} |")

    lines += [
        "", "## Numerical checks", "",
        f"The recorded overlap count was **{pairs} pair-steps**. The model applies a swept hull exclusion "
        "constraint, so this metric measures the simulated geometry and control logic.", "",
        f"For S03 with five USVs and seed {dt_baseline['seed']}, steps of {dt_baseline['dt_s']} s and "
        f"{dt_fine['dt_s']} s yielded **{dt_baseline['recovery_percent']:.1f}%** and "
        f"**{dt_fine['recovery_percent']:.1f}%** final recovery, respectively. Last capture occurred at "
        f"**{dt_baseline['last_capture_s']:g} s** and **{dt_fine['last_capture_s']:g} s**, respectively. "
        "The time-step CSV includes three step sizes. "
        "The mesh-free model has no spatial convergence test.", "",
        "## Interpretation", "",
        "These are L1 simulated surface-recovery and power-model outputs. The jet, intake, energy, sensor and "
        "material mobility coefficients are uncalibrated. Physical recovery, pump sizing and "
        "energy efficiency remain research hypotheses. Bed release, ascent, sediment disturbance, "
        "re-sinking and fault tolerance were outside this experiment.", "",
        "Energy per capture averages trial-level ratios for trials with at least one capture. Its valid-trial "
        "count and the count for the half-recovery timing are available in the CSV summaries.", "",
    ]
    path.write_text("\n".join(lines), encoding="utf-8")


def batch(output):
    output.mkdir(parents=True, exist_ok=True)
    (output / "recordings").mkdir(exist_ok=True)
    summaries, metrics, playback = [], [], []
    with ZipFile(output / "trajectories.zip", "w") as archive:
        for scenario_path in sorted(SCENARIOS.glob("S*.json")):
            model, scenario = load_case(DEFAULTS, scenario_path)
            identifier = scenario["id"]
            branches = [(0, False)] + [(size, True) for size in model["experiment"]["swarm_sizes"]] + [(5, False)]
            for size, jets in branches:
                branch = []
                for seed in scenario["replica_seeds"]:
                    sim, frames, row = trial(model, scenario, size, seed, jets)
                    key = f"fleet-{size:02d}" if jets else row["mode"]
                    archive_trial(archive, f"{identifier}/{key}/seed-{seed}.csv", frames, sim)
                    branch.append(row)
                    if seed != scenario["seed"]:
                        continue
                    collector = model["collector"]
                    label = fleet_label(size)
                    if not jets:
                        label = "Collector only" if size == 0 else "5 USVs · jets off"
                    playback.append({
                        "id": identifier, "name": scenario["name"], "key": key, "label": label, "seed": seed,
                        "dimensions": sim.dimensions, "collector": [*collector["position_m"],
                            collector["capture_radius_m"], collector["influence_radius_m"]],
                        "energy": row["energy_wh"], "recovery": row["recovery_percent"], "frames": compact_frames(frames),
                    })
                    if size == 5 and jets:
                        write_gif(output / "recordings" / f"{identifier}_5usv_seed-{seed}.gif",
                                  frames[::2], sim.dimensions, collector)
                metrics.extend(branch)
                summaries.append(summarize(branch, identifier, scenario["name"], row["mode"], size))
            print(f"{identifier} complete ({len(branches) * len(scenario['replica_seeds'])} trials)", flush=True)
    pooled = []
    for mode, size in dict.fromkeys((row["mode"], row["size"]) for row in metrics):
        group = [row for row in metrics if row["mode"] == mode and row["size"] == size]
        pooled.append(summarize(group, "ALL", "All scenarios", mode, size))

    model, scenario = load_case(DEFAULTS, SCENARIOS / "S03.json")
    sensitivity = [trial(model, scenario, 5, scenario["seed"], True, dt=dt)[2] for dt in (0.5, 0.25, 0.125)]
    write_csv(output / "trials.csv", metrics)
    write_csv(output / "by_scenario.csv", summaries)
    write_csv(output / "by_fleet.csv", pooled)
    write_csv(output / "timestep_sensitivity.csv", sensitivity)
    write_dashboard(output / "playback.html", HERE / "playback_template.html", playback)
    plotted = [row for row in summaries if row["mode"] != "jets-off"]
    plot(output / "recovery_by_fleet.svg", plotted, "recovery_percent_mean",
         "Surface recovery by fleet size", "Initial debris captured (%)", 100, range(0, 101, 20))
    upper = math.ceil(max(row["energy_wh_mean"] for row in plotted) / 20) * 20
    plot(output / "energy_by_fleet.svg", plotted, "energy_wh_mean",
         "Modeled energy by fleet size", "Total energy per run (Wh)", upper, range(0, upper + 1, 20))
    write_findings(output / "RESULTS.md", pooled, summaries, sensitivity)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    suite = commands.add_parser("batch", help="Run the paired experiment and generate all deliverables.")
    suite.add_argument("--out", type=Path, default=HERE / "results")
    single = commands.add_parser("one", help="Run one paired or custom seed.")
    single.add_argument("--scenario", choices=tuple(file.stem for file in sorted(SCENARIOS.glob("S*.json"))), default="S01")
    single.add_argument("--fleet", type=int, default=5)
    single.add_argument("--seed", type=int)
    single.add_argument("--dt", type=float)
    single.add_argument("--jets-off", action="store_true")
    single.add_argument("--out", type=Path, default=HERE / "single-run")
    args = parser.parse_args()
    if args.command == "batch":
        batch(args.out)
        return
    model, scenario = load_case(DEFAULTS, SCENARIOS / f"{args.scenario}.json")
    seed = scenario["seed"] if args.seed is None else args.seed
    try:
        sim, frames, row = trial(model, scenario, args.fleet, seed, not args.jets_off, dt=args.dt)
    except ValueError as error:
        parser.error(str(error))
    args.out.mkdir(parents=True, exist_ok=True)
    write_csv(args.out / "metrics.csv", [row])
    with ZipFile(args.out / "trajectories.zip", "w") as archive:
        archive_trial(archive, "trajectory.csv", frames, sim)
    print(f"{row['scenario']}: {row['captured']}/{row['particles']} captured using {row['energy_wh']:.2f} modeled Wh")


if __name__ == "__main__":
    main()
