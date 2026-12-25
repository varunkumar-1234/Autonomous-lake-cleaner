"""Reproduce the AQUA-HIVE geometry sweep and the paired synthetic raster maps."""
import argparse
import csv
from dataclasses import asdict, dataclass
from itertools import product
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import Normalize
from matplotlib.lines import Line2D
import numpy as np

from motion_adapter import Pose, PoseSeries, RasterCalibration, compare_raster, project

SCAN_S = 3.42
RAYS_S = np.linspace(0., SCAN_S, 201)
BEARINGS = np.deg2rad(np.linspace(-100., 100., len(RAYS_S)))
POSE_S = np.arange(-.5, 4.01, .1)
EPOCH_S = 10.
SPEEDS = (0., .15, .30, .60, 1.)
YAW_RATES = (-30., -15., 0., 15., 30.)
DRIFT_SPEEDS = (0., .10, .30, .60)


@dataclass(frozen=True)
class Noise:
    range_sigma_m: float
    bearing_sigma_deg: float
    pose_axis_sigma_m: float
    pose_yaw_sigma_deg: float
    timestamp_sigma_s: float


NOISE = {
    "ideal": Noise(0., 0., 0., 0., 0.),
    "low": Noise(.025, .30, .025, .35, .010),
    "medium": Noise(.075, 1., .075, .80, .030),
    "high": Noise(.15, 2.50, .15, 2., .075),
}


def vessel(t, speed, yaw_deg):
    """Constant body-forward speed and yaw rate on a level plane."""
    omega = np.deg2rad(yaw_deg)
    t = np.asarray(t)
    if omega == 0:
        return np.stack((speed * t, np.zeros_like(t), np.zeros_like(t)), axis=-1)
    phase = t * omega
    return np.stack((speed * np.sin(phase) / omega,
                     speed * (1 - np.cos(phase)) / omega, phase), axis=-1)


def endpoint(pose, radius, bearing):
    phase = pose[..., 2] + bearing
    return pose[..., :2] + np.stack((radius * np.cos(phase), radius * np.sin(phase)), axis=-1)


def interpolate(track, t):
    """Vectorized equivalent of PoseSeries position/shortest-yaw interpolation."""
    right = np.searchsorted(POSE_S, t, side="right")
    if np.any(right == 0) or np.any(right == len(POSE_S)):
        raise ValueError("simulation pose padding exhausted")
    left = right - 1
    i = np.arange(len(t))
    a, b = track[i, left], track[i, right]
    f = (t - POSE_S[left]) / (POSE_S[right] - POSE_S[left])
    delta = b - a
    delta[:, 2] = np.arctan2(np.sin(delta[:, 2]), np.cos(delta[:, 2]))
    return a + f[:, None] * delta


def paired_draws(trials, seed):
    rng = np.random.default_rng(seed)
    index = rng.integers(len(RAYS_S), size=trials)
    directions = rng.uniform(-np.pi, np.pi, size=trials)
    return {
        "t": RAYS_S[index], "bearing": BEARINGS[index],
        "r": rng.uniform(1.5, 5.5, size=trials), "echo": rng.standard_normal((trials, 3)),
        "pose": rng.standard_normal((trials, len(POSE_S), 3)),
        "unit_drift": np.stack((np.cos(directions), np.sin(directions)), axis=-1),
    }


def errors(d, speed, yaw, drift, noise):
    t, r, angle = d["t"], d["r"], d["bearing"]
    true = endpoint(vessel(t, speed, yaw), r, angle)
    velocity = drift * d["unit_drift"]
    truth_mid = true + (SCAN_S / 2 - t)[:, None] * velocity
    track = vessel(POSE_S, speed, yaw) + d["pose"] * (
        noise.pose_axis_sigma_m, noise.pose_axis_sigma_m, np.deg2rad(noise.pose_yaw_sigma_deg)
    )
    z = d["echo"]
    r_obs = r + z[:, 0] * noise.range_sigma_m
    bearing_obs = angle + z[:, 1] * np.deg2rad(noise.bearing_sigma_deg)
    t_obs = t + z[:, 2] * noise.timestamp_sigma_s
    corrected = endpoint(interpolate(track, t_obs), r_obs, bearing_obs)
    frozen = {}
    for label, fixed_t in (("start", 0.), ("mid", SCAN_S / 2), ("end", SCAN_S)):
        at_fixed = interpolate(track, np.full(len(t), fixed_t))
        frozen[label] = endpoint(at_fixed, r_obs, bearing_obs)
    return {
        "start_at_ray": frozen["start"] - true,
        "mid_at_ray": frozen["mid"] - true,
        "end_at_ray": frozen["end"] - true,
        "timed_at_ray": corrected - true,
        "mid_at_mid": frozen["mid"] - truth_mid,
        "timed_at_mid_hold": corrected - truth_mid,
        "timed_at_mid_known_drift": corrected + (SCAN_S / 2 - t_obs)[:, None] * velocity - truth_mid,
    }


def measures(delta):
    distance = np.linalg.norm(delta, axis=1)
    return {"rmse_m": np.sqrt(np.mean(distance**2)), "p50_m": np.median(distance),
            "p95_m": np.quantile(distance, .95), "max_m": np.max(distance),
            "bias_e_m": delta[:, 0].mean(), "bias_n_m": delta[:, 1].mean()}


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def sweep(out, trials, seed):
    samples = paired_draws(trials, seed)
    rows = []
    for speed, yaw, drift, label in product(SPEEDS, YAW_RATES, DRIFT_SPEEDS, NOISE):
        noise = NOISE[label]
        stats = errors(samples, speed, yaw, drift, noise)
        for method, residual in stats.items():
            rows.append({
                "speed_mps": speed, "yaw_deg_s": yaw, "target_mps": drift, "noise": label,
                **asdict(noise), "trials": trials, "seed": seed, "method": method, **measures(residual),
            })
    write_csv(out / "sweep_metrics.csv", rows)
    return rows


def raster_scene(out):
    speed, yaw = .30, 15.
    p = vessel(RAYS_S, speed, yaw)
    selected = np.array([19, 41, 63, 88, 113, 140, 164, 188])
    centers = endpoint(p[selected], np.array([4.55, 3.25, 4.3, 2.4, 4.9, 3.45, 4.25, 3.15]),
                       BEARINGS[selected])
    bins = .10 + np.arange(161) * .04
    delta = centers[:, None, :] - p[None, :, :2]
    radii = np.linalg.norm(delta, axis=-1)
    angle_delta = np.arctan2(delta[..., 1], delta[..., 0]) - p[:, 2] - BEARINGS[None, :]
    angle_delta = np.arctan2(np.sin(angle_delta), np.cos(angle_delta))
    # Synthetic intensity only. A 2° Gaussian FWHM and an arbitrary 0.05 m spatial
    # width shape connected blobs. This is not a transducer or scattering model.
    angular_sigma = np.hypot(np.deg2rad(2.) / 2.355, .05 / radii)
    azimuth = np.exp(-.5 * (angle_delta / angular_sigma)**2)
    radial = np.exp(-.5 * ((bins[None, :, None] - radii[:, None, :]) / .045)**2)
    raster = np.max(azimuth[:, None, :] * radial, axis=0)
    poses = PoseSeries(tuple(Pose(*row, EPOCH_S + t)
                       for t, row in zip(POSE_S, vessel(POSE_S, speed, yaw))), max_gap_s=.11)
    calibration = RasterCalibration(bins[0], .04, BEARINGS[0], np.deg2rad(1.), .17)
    matches = compare_raster(raster, sensor_id="synthetic", scan_timestamp_s=EPOCH_S + SCAN_S / 2,
                             ray_timestamps_s=EPOCH_S + RAYS_S, poses=poses, calibration=calibration)
    if len(matches) != len(centers):
        raise AssertionError("synthetic raster did not yield the expected number of separate blobs")

    def coord(row, col, frozen):
        t = SCAN_S / 2 if frozen else RAYS_S[col]
        return project(poses.at(EPOCH_S + t), bins[row], BEARINGS[col])

    rows, cols = np.nonzero(raster >= calibration.threshold)
    frozen = np.array([coord(i, j, True) for i, j in zip(rows, cols)])
    timed = np.array([coord(i, j, False) for i, j in zip(rows, cols)])
    frozen_est = np.array([(r.frozen_east_m, r.frozen_north_m) for r in matches])
    timed_est = np.array([(r.contact.east_m, r.contact.north_m) for r in matches])
    nearest = np.linalg.norm(timed_est[:, None, :] - centers[None, :, :], axis=-1).argmin(axis=1)
    if len(set(nearest)) != len(centers):
        raise AssertionError("synthetic contact-to-truth matching is not bijective")
    truth = centers[nearest]
    data = []
    for i, (match, target, old, new) in enumerate(zip(matches, truth, frozen_est, timed_est)):
        data.append({
            "target_id": int(nearest[i] + 1), "contact_id": match.contact.detection_id,
            "centroid_time_from_start_s": match.contact.timestamp_s - EPOCH_S,
            "span_s": match.contact.last_ray_s - match.contact.first_ray_s,
            "truth_east_m": target[0], "truth_north_m": target[1],
            "frozen_east_m": old[0], "frozen_north_m": old[1],
            "timed_east_m": new[0], "timed_north_m": new[1],
            "frozen_error_m": np.linalg.norm(old - target),
            "timed_error_m": np.linalg.norm(new - target),
        })
    write_csv(out / "raster_contacts.csv", sorted(data, key=lambda row: row["target_id"]))
    panels = [
        ("One pose at scan midpoint", frozen, frozen_est, "#bd3c2d"),
        ("Interpolated pose for each ray", timed, timed_est, "#12686a"),
    ]
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 6.5), sharex=True, sharey=True)
    fig.subplots_adjust(left=.09, right=.98, bottom=.22, top=.79, wspace=.10)
    fig.suptitle("Where the same synthetic sonar raster puts eight static contacts",
                 x=.08, y=.96, ha="left", fontsize=16, fontweight="bold")
    fig.text(.08, .895, "3.42 s sweep  •  0.30 m/s vessel speed  •  +15°/s yaw  •  No injected noise",
             fontsize=10, color="#435363")
    for ax, (title, cloud, estimates, color) in zip(axes, panels):
        rmse = measures(estimates - truth)["rmse_m"]
        ax.set_title(f"{title}\nCentroid RMSE {rmse:.3f} m", loc="left", color=color, fontsize=11)
        ax.scatter(cloud[:, 0], cloud[:, 1], c=RAYS_S[cols], cmap="viridis",
                   norm=Normalize(0, SCAN_S), s=20, alpha=.7, zorder=3)
        ax.scatter(centers[:, 0], centers[:, 1], marker="o", s=84,
                   facecolors="none", edgecolors="#142533", linewidths=1.2, zorder=4)
        ax.scatter(*estimates.T, marker="+", color=color, s=73, linewidths=1.65, zorder=5)
        for target, estimate in zip(truth, estimates):
            ax.plot(*np.stack((target, estimate)).T, c=color, lw=1.3, alpha=.8, zorder=2)
        ax.plot(p[:, 0], p[:, 1], c="#465d74", lw=2, zorder=2)
        ax.scatter(*p[[0, -1], :2].T, marker=">", c="#465d74", s=28, zorder=3)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("East (m)")
        ax.grid(color="#e5ebf0")
        ax.set_axisbelow(True)
    axes[0].set_ylabel("North (m)")
    handles = [Line2D([], [], marker="o", mfc="none", linestyle="", color="#142533", label="True target"),
               Line2D([], [], marker="+", linestyle="", color="#142533", label="Estimated centroid"),
               Line2D([], [], color="#465d74", label="Vessel path")]
    fig.legend(handles=handles, ncol=3, loc="lower left", bbox_to_anchor=(.072, .027), frameon=False)
    cax = fig.add_axes([.70, .071, .23, .019])
    fig.colorbar(plt.cm.ScalarMappable(norm=Normalize(0, SCAN_S), cmap="viridis"), cax=cax,
                 orientation="horizontal", ticks=[0, SCAN_S / 2, SCAN_S], format="%.2f")
    fig.text(.70, .105, "Ray acquisition time (s)", fontsize=9)
    fig.savefig(out / "sonar_maps.png", dpi=185, facecolor="white")
    plt.close(fig)


def sweep_figure(out, rows):
    lookup = {(r["speed_mps"], r["yaw_deg_s"], r["target_mps"], r["noise"], r["method"]): r
              for r in rows}
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.6), gridspec_kw={"width_ratios": (1, 1, 1.55)})
    fig.subplots_adjust(left=.075, right=.98, top=.72, bottom=.29, wspace=.55)
    fig.suptitle("Yaw amplifies frozen-raster error. Vessel correction leaves target drift.",
                 x=.075, y=.96, ha="left", fontsize=15, fontweight="bold")
    fig.text(.075, .878, "Horizontal geometric error under assumed medium measurement noise",
             color="#435363", fontsize=10)
    matrices = [
        np.array([[lookup[s, y, 0., "medium", method]["p95_m"] for s in SPEEDS] for y in YAW_RATES])
        for method in ("mid_at_ray", "timed_at_ray")
    ]
    vmax = max(m.max() for m in matrices)
    for ax, title, data in zip(axes, ("One midpoint pose", "Per-ray pose"), matrices):
        im = ax.imshow(data, origin="lower", cmap="YlOrRd", vmin=0, vmax=vmax, aspect="auto")
        ax.set_title(title, fontsize=11)
        ax.set_xticks(range(len(SPEEDS)), [f"{s:g}" for s in SPEEDS])
        ax.set_yticks(range(len(YAW_RATES)), [f"{y:g}" for y in YAW_RATES])
        ax.set_xlabel("Vessel speed (m/s)")
        for j, i in np.ndindex(data.shape):
            ax.text(i, j, f"{data[j, i]:.2f}", ha="center", va="center", fontsize=8,
                    color="white" if data[j, i] > .66 * vmax else "#202631")
    axes[0].set_ylabel("Vessel yaw rate (°/s)")
    cax = fig.add_axes([.15, .13, .30, .023])
    fig.colorbar(im, cax=cax, orientation="horizontal", label="95th-percentile error at ray time (m)")
    ax = axes[2]
    for method, label, color, symbol in (
        ("mid_at_mid", "One midpoint pose", "#bd3c2d", "s"),
        ("timed_at_mid_hold", "Per-ray pose, held fixed", "#12686a", "o"),
        ("timed_at_mid_known_drift", "Per-ray pose + true drift", "#6553a0", "^"),
    ):
        stats = [lookup[.30, 15., d, "medium", method]["p95_m"] for d in DRIFT_SPEEDS]
        ax.plot(DRIFT_SPEEDS, stats, marker=symbol, label=label, color=color)
    ax.set_title("Snapshot at scan midpoint", fontsize=11)
    ax.set_xlabel("Target drift speed (m/s)")
    ax.set_ylabel("95th-percentile error (m)")
    ax.set_xticks(DRIFT_SPEEDS)
    ax.set_ylim(0, None)
    ax.legend(loc="center left", fontsize=7.2, framealpha=.92)
    ax.grid(color="#e5ebf0")
    fig.savefig(out / "sonar_error_sweep.png", dpi=185, facecolor="white")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("results"))
    parser.add_argument("--trials", type=int, default=1024)
    parser.add_argument("--seed", type=int, default=18122026)
    args = parser.parse_args()
    if args.trials < 2:
        parser.error("--trials must be at least 2")
    args.out.mkdir(parents=True, exist_ok=True)
    rows = sweep(args.out, args.trials, args.seed)
    raster_scene(args.out)
    sweep_figure(args.out, rows)
    print(f"{len(rows) // 7} configurations × {args.trials:,} paired trials, {len(rows)} CSV summary rows")


if __name__ == "__main__":
    main()
