"""AQUA-HIVE offline prototype. All timestamps are in one monotonic clock domain."""
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field
from math import atan2, cos, hypot, isfinite, pi, sin, sqrt
from typing import Mapping, Sequence


@dataclass(frozen=True)
class Pose:
    east_m: float
    north_m: float
    yaw_rad: float
    timestamp_s: float
    position_sigma_m: float = 0.
    yaw_sigma_rad: float = 0.


class PoseSeries:
    def __init__(self, samples: Sequence[Pose], *, max_gap_s: float):
        self._poses = tuple(samples)
        self._times = tuple(p.timestamp_s for p in self._poses)
        self._max_gap_s = max_gap_s
        if (not self._times or not isfinite(max_gap_s) or max_gap_s <= 0
                or any(b <= a for a, b in zip(self._times, self._times[1:]))
                or any(not all(map(isfinite, (p.timestamp_s, p.east_m, p.north_m,
                                               p.yaw_rad, p.position_sigma_m, p.yaw_sigma_rad)))
                       or min(p.timestamp_s, p.position_sigma_m, p.yaw_sigma_rad) < 0
                       for p in self._poses)):
            raise ValueError("pose samples must be finite and strictly time ordered")

    def at(self, timestamp_s: float) -> Pose:
        if not isfinite(timestamp_s) or timestamp_s < 0:
            raise ValueError("invalid pose query timestamp")
        right = bisect_left(self._times, timestamp_s)
        if right < len(self._times) and self._times[right] == timestamp_s:
            return self._poses[right]
        if right == 0 or right == len(self._times):
            raise ValueError("timestamp lies outside pose history")
        a, b = self._poses[right - 1:right + 1]
        duration = b.timestamp_s - a.timestamp_s
        if duration > self._max_gap_s:
            raise ValueError("timestamp lies inside a pose gap")
        f = (timestamp_s - a.timestamp_s) / duration
        delta_yaw = b.yaw_rad - a.yaw_rad
        yaw_step = atan2(sin(delta_yaw), cos(delta_yaw))
        return Pose(
            a.east_m + f * (b.east_m - a.east_m),
            a.north_m + f * (b.north_m - a.north_m),
            a.yaw_rad + f * yaw_step, timestamp_s,
            max(a.position_sigma_m, b.position_sigma_m),
            max(a.yaw_sigma_rad, b.yaw_sigma_rad),
        )


@dataclass(frozen=True)
class SonarMount:
    forward_m: float = 0.
    left_m: float = 0.
    yaw_rad: float = 0.


def project(pose: Pose, range_m: float, bearing_rad: float,
            mount: SonarMount = SonarMount()) -> tuple[float, float]:
    """Horizontal projection. Yaw and bearing are CCW from east and forward."""
    angle = bearing_rad + mount.yaw_rad
    forward = mount.forward_m + range_m * cos(angle)
    left = mount.left_m + range_m * sin(angle)
    c, s = cos(pose.yaw_rad), sin(pose.yaw_rad)
    return pose.east_m + c * forward - s * left, pose.north_m + s * forward + c * left


@dataclass(frozen=True)
class RasterCalibration:
    first_range_m: float
    range_step_m: float
    first_bearing_rad: float
    bearing_step_rad: float
    threshold: float
    min_cells: int = 2
    max_contacts: int = 32


@dataclass(frozen=True)
class Contact:
    sensor_id: str
    detection_id: str
    timestamp_s: float
    first_ray_s: float
    last_ray_s: float
    east_m: float
    north_m: float
    sigma_m: float
    cell_count: int
    material: str = field(default="unknown", init=False)
    confidence: float = field(default=0., init=False)
    source: str = field(default="sonar", init=False)


@dataclass(frozen=True)
class RasterMatch:
    contact: Contact
    frozen_east_m: float
    frozen_north_m: float


def compare_raster(
    intensity: Sequence[Sequence[float]], *, sensor_id: str, scan_timestamp_s: float,
    ray_timestamps_s: Sequence[float], poses: PoseSeries, calibration: RasterCalibration,
    mount: SonarMount = SonarMount(),
) -> tuple[RasterMatch, ...]:
    """Match the deployment's polar blobs and localize their cells at ray time."""
    c = calibration
    nr = len(intensity)
    nb = len(intensity[0]) if nr else 0
    times = tuple(ray_timestamps_s)
    if (not sensor_id or not nb or nr * nb > 65536
            or any(len(row) != nb for row in intensity)
            or len(times) != nb or len(set(times)) != nb
            or not all(map(isfinite, (c.first_range_m, c.range_step_m, c.first_bearing_rad,
                                      c.bearing_step_rad, c.threshold, mount.forward_m,
                                      mount.left_m, mount.yaw_rad)))
            or c.first_range_m < 0 or min(c.range_step_m, c.bearing_step_rad, c.threshold) <= 0
            or type(c.min_cells) is not int or type(c.max_contacts) is not int
            or min(c.min_cells, c.max_contacts) <= 0
            or c.first_bearing_rad < -pi or c.first_bearing_rad + (nb - 1) * c.bearing_step_rad > pi):
        raise ValueError("invalid raster calibration, shape or ray timestamps")
    frozen_pose = poses.at(scan_timestamp_s)
    ray_poses = tuple(poses.at(t) for t in times)
    cells = {(i, j) for i, row in enumerate(intensity) for j, value in enumerate(row)
             if isfinite(value) and value >= c.threshold}
    blobs = []
    for seed in sorted(cells):
        if seed not in cells:
            continue
        cells.remove(seed)
        stack, region = [seed], [seed]
        while stack:
            i, j = stack.pop()
            for cell in ((i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)):
                if cell in cells:
                    cells.remove(cell)
                    stack.append(cell)
                    region.append(cell)
        if len(region) >= c.min_cells:
            peak = max(intensity[i][j] for i, j in region)
            blobs.append((peak, seed, region))
    blobs.sort(key=lambda item: (-item[0], item[1]))

    results = []
    for peak, (seed_i, seed_j), region in blobs[:c.max_contacts]:
        weights = [intensity[i][j] / peak for i, j in region]
        total = sum(weights)
        ri = sum(i * w for (i, _), w in zip(region, weights)) / total
        bi = sum(j * w for (_, j), w in zip(region, weights)) / total
        radius = c.first_range_m + ri * c.range_step_m
        if radius <= 0:
            continue
        theta = c.first_bearing_rad + bi * c.bearing_step_rad
        frozen_e, frozen_n = project(frozen_pose, radius, theta, mount)
        timed = []
        for i, j in region:
            p = ray_poses[j]
            r = c.first_range_m + i * c.range_step_m
            bearing = c.first_bearing_rad + j * c.bearing_step_rad
            e, n = project(p, r, bearing, mount)
            lever = hypot(e - p.east_m, n - p.north_m)
            sigma2 = (p.position_sigma_m**2 + (lever * p.yaw_sigma_rad)**2
                      + (c.range_step_m / 2)**2 + (r * c.bearing_step_rad / 2)**2)
            timed.append((e, n, times[j], sigma2))
        east = sum(w * row[0] for w, row in zip(weights, timed)) / total
        north = sum(w * row[1] for w, row in zip(weights, timed)) / total
        first, last = min(row[2] for row in timed), max(row[2] for row in timed)
        stamp = first + sum(w * (row[2] - first) for w, row in zip(weights, timed)) / total
        sigma = sqrt(sum(w * ((row[0] - east)**2 + (row[1] - north)**2 + row[3])
                         for w, row in zip(weights, timed)) / total)
        contact = Contact(sensor_id, f"raster:{seed_i}:{seed_j}", stamp, first, last,
                          east, north, sigma, len(region))
        results.append(RasterMatch(contact, frozen_e, frozen_n))
    return tuple(results)


@dataclass(frozen=True)
class RgbFix:
    detection_id: str
    east_m: float
    north_m: float
    sigma_m: float
    material: str
    confidence: float


@dataclass(frozen=True)
class RgbFrame:
    frame_id: str
    timestamp_s: float                        # Mid-exposure, on the sonar/pose clock.
    fixes: tuple[RgbFix, ...]


@dataclass(frozen=True)
class Drift:
    east_mps: float
    north_mps: float
    residual_speed_mps: float                # Caller-supplied bound after applying velocity.


@dataclass(frozen=True)
class Gate:
    max_time_s: float                        # Limit applies to both ends of the ray span.
    max_distance_m: float
    max_unmodeled_drift_mps: float
    min_confidence: float = .80
    sigma_multiplier: float = 3.


@dataclass(frozen=True)
class Corroboration:
    contact: Contact
    status: str
    frame_id: str | None = None
    rgb_fix: RgbFix | None = None
    signed_dt_s: float | None = None
    distance_m: float | None = None


def deployment_rgb_frame(frame_id, timestamp_s, detections, poses, camera_calibration) -> RgbFrame:
    """Use the deployment's own bottom-center water-plane localization and uncertainty."""
    from aquahive.detection import camera_observation

    detections = tuple(detections)
    if not frame_id or any(d.timestamp_s != timestamp_s for d in detections):
        raise ValueError("RGB detections must share the frame exposure timestamp")
    if len({d.sensor_id for d in detections}) > 1:
        raise ValueError("one camera per frame")
    pose = poses.at(timestamp_s)
    fixes = []
    for detection in detections:
        obs = camera_observation(detection, pose, camera_calibration)
        if obs is not None:
            fixes.append(RgbFix(obs.detection_id, obs.east_m, obs.north_m, obs.sigma_m,
                                obs.material, obs.confidence))
    return RgbFrame(frame_id, timestamp_s, tuple(fixes))


def corroborate(
    contacts: Sequence[Contact], frames: Sequence[RgbFrame], gate: Gate,
    drift_by_contact: Mapping[tuple[str, str], Drift] | None = None,
) -> tuple[Corroboration, ...]:
    """Associate a batch from one scan to one camera stream. Report evidence separately."""
    gate_values = (gate.max_time_s, gate.max_distance_m, gate.max_unmodeled_drift_mps,
                   gate.min_confidence, gate.sigma_multiplier)
    if (not all(map(isfinite, gate_values))
            or min(gate.max_time_s, gate.max_distance_m, gate.sigma_multiplier) <= 0
            or gate.max_unmodeled_drift_mps < 0 or not 0 < gate.min_confidence <= 1):
        raise ValueError("invalid association gate")
    if (len({f.frame_id for f in frames}) != len(frames)
            or len({f.timestamp_s for f in frames}) != len(frames)
            or any(not f.frame_id or not isfinite(f.timestamp_s) or f.timestamp_s < 0
                   or len({r.detection_id for r in f.fixes}) != len(f.fixes) for f in frames)):
        raise ValueError("RGB frames must have unique IDs and exposure timestamps")
    ordered = sorted(frames, key=lambda f: f.timestamp_s)
    stamps = [f.timestamp_s for f in ordered]
    results = []
    claims: dict[tuple[str, str], list[int]] = {}
    for contact in contacts:
        if (not all(map(isfinite, (contact.first_ray_s, contact.last_ray_s, contact.timestamp_s,
                                   contact.east_m, contact.north_m, contact.sigma_m)))
                or not 0 <= contact.first_ray_s <= contact.timestamp_s <= contact.last_ray_s
                or contact.sigma_m <= 0):
            raise ValueError("invalid timed contact")
        if not ordered:
            results.append(Corroboration(contact, "no_rgb_frame"))
            continue
        earliest = bisect_left(stamps, contact.last_ray_s - gate.max_time_s)
        latest = bisect_right(stamps, contact.first_ray_s + gate.max_time_s)
        if earliest >= latest:
            results.append(Corroboration(contact, "outside_time_gate"))
            continue
        right = bisect_left(stamps, contact.timestamp_s, earliest, latest)
        nearest = ordered[max(earliest, right - 1):min(latest, right + 1)]
        frame = min(nearest, key=lambda f: (abs(f.timestamp_s - contact.timestamp_s), f.timestamp_s))
        dt = frame.timestamp_s - contact.timestamp_s
        support_dt = max(abs(frame.timestamp_s - t)
                         for t in (contact.first_ray_s, contact.last_ray_s))
        key = (contact.sensor_id, contact.detection_id)
        drift = (drift_by_contact or {}).get(key, Drift(0., 0., gate.max_unmodeled_drift_mps))
        if (not all(map(isfinite, (drift.east_mps, drift.north_mps, drift.residual_speed_mps)))
                or drift.residual_speed_mps < 0):
            raise ValueError("invalid contact drift")
        east = contact.east_m + dt * drift.east_mps
        north = contact.north_m + dt * drift.north_mps
        candidates = []
        for rgb in frame.fixes:
            if (not rgb.detection_id or not rgb.material
                    or not all(map(isfinite, (rgb.east_m, rgb.north_m, rgb.sigma_m, rgb.confidence)))
                    or rgb.sigma_m <= 0 or not 0 <= rgb.confidence <= 1):
                continue
            distance = hypot(rgb.east_m - east, rgb.north_m - north)
            uncertainty_gate = (gate.sigma_multiplier * hypot(contact.sigma_m, rgb.sigma_m)
                                + drift.residual_speed_mps * support_dt)
            if distance <= min(gate.max_distance_m, uncertainty_gate):
                candidates.append((rgb, distance))
        if len(candidates) != 1:
            status = "ambiguous_rgb" if candidates else "no_spatial_match"
            results.append(Corroboration(contact, status, frame.frame_id, signed_dt_s=dt))
            for rgb, _ in candidates:
                claims.setdefault((frame.frame_id, rgb.detection_id), []).append(len(results) - 1)
            continue
        rgb, distance = candidates[0]
        if rgb.material.strip().lower() in {"", "unknown"} or rgb.confidence < gate.min_confidence:
            results.append(Corroboration(contact, "no_rgb_label", frame.frame_id,
                                         signed_dt_s=dt, distance_m=distance))
        else:
            results.append(Corroboration(contact, "rgb_corroborated", frame.frame_id, rgb, dt, distance))
        claims.setdefault((frame.frame_id, rgb.detection_id), []).append(len(results) - 1)
    for indices in claims.values():
        if len(indices) > 1:
            for i in indices:
                result = results[i]
                results[i] = Corroboration(result.contact, "ambiguous_rgb", result.frame_id,
                                           signed_dt_s=result.signed_dt_s)
    return tuple(results)
