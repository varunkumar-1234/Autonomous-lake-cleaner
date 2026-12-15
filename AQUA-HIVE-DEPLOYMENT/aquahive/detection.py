"""Calibrated surface localization and conservative plastic dispatch tracking."""
from dataclasses import dataclass, replace
from math import cos, hypot, isfinite, pi, sin, sqrt
from typing import Iterable


def _finite(*values: float) -> bool:
    return all(isfinite(value) for value in values)


@dataclass(frozen=True)
class Pose:
    east_m: float
    north_m: float
    yaw_rad: float
    timestamp_s: float
    position_sigma_m: float = .10
    yaw_sigma_rad: float = .01


@dataclass(frozen=True)
class Observation:
    sensor_id: str
    detection_id: str
    timestamp_s: float
    east_m: float
    north_m: float
    sigma_m: float
    material: str
    confidence: float
    source: str = "external"

    def valid(self) -> bool:
        return (bool(self.sensor_id) and bool(self.detection_id) and bool(self.material)
                and _finite(self.timestamp_s, self.east_m, self.north_m, self.sigma_m,
                            self.confidence)
                and self.timestamp_s >= 0 and self.sigma_m > 0 and 0 <= self.confidence <= 1)


@dataclass(frozen=True)
class CameraCalibration:
    width_px: int = 1280
    height_px: int = 720
    fx_px: float = 759.835
    fy_px: float = 759.835
    cx_px: float = 639.5
    cy_px: float = 359.5
    height_above_water_m: float = 1.45
    down_pitch_rad: float = .28
    mount_forward_m: float = .10
    mount_left_m: float = 0.
    height_sigma_m: float = .05
    pitch_sigma_rad: float = .01
    pixel_sigma_px: float = 2.
    max_range_m: float = 12.
    pose_tolerance_s: float = .05
    roll_rad: float = 0.
    roll_sigma_rad: float = .01


@dataclass(frozen=True)
class RgbDetection:
    sensor_id: str
    detection_id: str
    timestamp_s: float
    left_px: float
    top_px: float
    right_px: float
    bottom_px: float
    material: str
    confidence: float


@dataclass(frozen=True)
class SonarDetection:
    sensor_id: str
    detection_id: str
    timestamp_s: float
    horizontal_range_m: float
    bearing_rad: float
    range_sigma_m: float
    bearing_sigma_rad: float
    mount_forward_m: float = 0.
    mount_left_m: float = 0.
    mount_yaw_rad: float = 0.


def _pose_valid(p: Pose, stamp: float, tolerance: float) -> bool:
    return (_finite(stamp, p.east_m, p.north_m, p.yaw_rad, p.timestamp_s,
                    p.position_sigma_m, p.yaw_sigma_rad, tolerance)
            and min(stamp, p.timestamp_s, p.position_sigma_m, p.yaw_sigma_rad, tolerance) >= 0
            and abs(stamp - p.timestamp_s) <= tolerance)


def _world(p: Pose, forward: float, left: float) -> tuple[float, float]:
    c, s = cos(p.yaw_rad), sin(p.yaw_rad)
    return p.east_m + c * forward - s * left, p.north_m + s * forward + c * left


def camera_observation(d: RgbDetection, pose: Pose,
                       calibration: CameraCalibration = CameraCalibration()) -> Observation | None:
    """Intersect the box's bottom-center ray with a locally flat water plane."""
    c = calibration
    if (not _pose_valid(pose, d.timestamp_s, c.pose_tolerance_s)
            or not _finite(d.left_px, d.top_px, d.right_px, d.bottom_px, c.fx_px, c.fy_px,
                           c.cx_px, c.cy_px, c.height_above_water_m, c.down_pitch_rad,
                           c.mount_forward_m, c.mount_left_m, c.height_sigma_m,
                           c.pitch_sigma_rad, c.pixel_sigma_px, c.max_range_m, c.roll_rad,
                           c.roll_sigma_rad)
            or min(c.fx_px, c.fy_px, c.height_above_water_m, c.max_range_m) <= 0
            or min(c.height_sigma_m, c.pitch_sigma_rad, c.pixel_sigma_px, c.roll_sigma_rad) < 0
            or abs(c.down_pitch_rad) >= pi / 2 or abs(c.roll_rad) >= pi / 2
            or not (0 < d.left_px < d.right_px < c.width_px - 1
                    and 0 < d.top_px < d.bottom_px < c.height_px - 1)):
        return None

    def intersection(u: float, v: float, pitch: float, roll: float,
                     height: float) -> tuple[float, float] | None:
        down, left = (v - c.cy_px) / c.fy_px, -(u - c.cx_px) / c.fx_px
        x, z = cos(pitch) - down * sin(pitch), -sin(pitch) - down * cos(pitch)
        left, z = cos(roll) * left - sin(roll) * z, sin(roll) * left + cos(roll) * z
        if z >= -1e-7 or x <= 0:
            return None
        scale = -height / z
        return x * scale, left * scale

    u, v = (d.left_px + d.right_px) / 2, d.bottom_px
    nominal = intersection(u, v, c.down_pitch_rad, c.roll_rad, c.height_above_water_m)
    if nominal is None or hypot(*nominal) > c.max_range_m:
        return None
    sigma2 = pose.position_sigma_m**2
    values = (u, v, c.down_pitch_rad, c.roll_rad, c.height_above_water_m)
    sigmas = (c.pixel_sigma_px, c.pixel_sigma_px, c.pitch_sigma_rad, c.roll_sigma_rad,
              c.height_sigma_m)
    for i, s in enumerate(sigmas):
        if not s:
            continue
        delta = max(s, 1e-8)
        displacements = []
        for sign in (-1, 1):
            params = list(values)
            params[i] += sign * delta
            if params[-1] <= 0:
                return None
            p = intersection(*params)
            if p is None:
                return None
            displacements.append(hypot(p[0] - nominal[0], p[1] - nominal[1]) * s / delta)
        sigma2 += max(displacements)**2
    forward, left = nominal[0] + c.mount_forward_m, nominal[1] + c.mount_left_m
    sigma2 += (hypot(forward, left) * pose.yaw_sigma_rad)**2
    obs = Observation(d.sensor_id, d.detection_id, d.timestamp_s, *_world(pose, forward, left),
                      max(.01, sqrt(sigma2)), d.material, d.confidence, "rgb")
    return obs if obs.valid() else None


def sonar_observation(d: SonarDetection, pose: Pose, *,
                      max_range_m: float = 15., pose_tolerance_s: float = .05) -> Observation | None:
    """Localize a horizontal acoustic contact; sonar-only material is always unknown."""
    if (not _pose_valid(pose, d.timestamp_s, pose_tolerance_s)
            or not _finite(d.horizontal_range_m, d.bearing_rad, d.range_sigma_m,
                           d.bearing_sigma_rad, max_range_m, d.mount_forward_m,
                           d.mount_left_m, d.mount_yaw_rad)
            or not 0 < d.horizontal_range_m <= max_range_m or abs(d.bearing_rad) > pi
            or min(d.range_sigma_m, d.bearing_sigma_rad) <= 0):
        return None
    angle = d.bearing_rad + d.mount_yaw_rad
    forward = d.mount_forward_m + d.horizontal_range_m * cos(angle)
    left = d.mount_left_m + d.horizontal_range_m * sin(angle)
    sigma = sqrt(d.range_sigma_m**2 + pose.position_sigma_m**2
                 + (d.horizontal_range_m * d.bearing_sigma_rad)**2
                 + (hypot(forward, left) * pose.yaw_sigma_rad)**2)
    obs = Observation(d.sensor_id, d.detection_id, d.timestamp_s, *_world(pose, forward, left),
                      sigma, "unknown", 0., "sonar")
    return obs if obs.valid() else None


@dataclass(frozen=True)
class TrackingConfig:
    confidence_min: float = .80
    required_hits: int = 2
    max_age_s: float = 1.5
    track_ttl_s: float = 3.
    max_sigma_m: float = 1.0
    association_distance_m: float = 1.5
    max_drift_mps: float = 1.
    min_confirmation_interval_s: float = .08
    max_observations_per_update: int = 256
    max_tracks: int = 256
    max_seen: int = 2048


@dataclass(frozen=True)
class Track:
    track_id: int
    east_m: float
    north_m: float
    ve_mps: float
    vn_mps: float
    sigma_m: float
    timestamp_s: float
    material: str
    confidence: float
    hits: int
    eligible: bool


class DetectionTracker:
    """Batch observations, not control ticks; callers can pass any new arrivals."""
    def __init__(self, config: TrackingConfig = TrackingConfig()):
        c = config
        if (not _finite(c.max_age_s, c.track_ttl_s, c.max_sigma_m, c.association_distance_m,
                        c.max_drift_mps, c.min_confirmation_interval_s, c.confidence_min)
                or min(c.required_hits, c.max_age_s, c.track_ttl_s, c.max_sigma_m,
                       c.association_distance_m, c.max_drift_mps, c.min_confirmation_interval_s,
                       c.max_observations_per_update, c.max_tracks, c.max_seen) <= 0
                or c.required_hits < 2 or not 0 < c.confidence_min <= 1):
            raise ValueError("invalid tracking configuration")
        self.config = c
        self.tracks: dict[int, Track] = {}
        self._next_id = 1
        self._seen: dict[tuple[str, str, float], float] = {}
        self._last_hit: dict[int, float] = {}
        self._now = -1.
        self.rejected = 0

    def _eligible(self, t: Track, now_s: float) -> bool:
        c = self.config
        return (t.material == "plastic" and t.confidence >= c.confidence_min
                and t.hits >= c.required_hits and now_s - t.timestamp_s <= c.max_age_s
                and t.sigma_m <= c.max_sigma_m)

    def retire_capture(self, track_id: int) -> None:
        """Retire an externally verified capture; never infer capture from proximity."""
        self.tracks.pop(track_id, None)
        self._last_hit.pop(track_id, None)

    def update(self, observations: Iterable[Observation], now_s: float) -> tuple[Track, ...]:
        c = self.config
        if not isfinite(now_s) or now_s < max(self._now, 0.):
            raise ValueError("tracker time must be finite, nonnegative and nondecreasing")
        self._now = now_s
        self._seen = {k: v for k, v in self._seen.items() if now_s - v <= c.max_age_s}
        self.tracks = {k: t for k, t in self.tracks.items() if now_s - t.timestamp_s <= c.track_ttl_s}
        self._last_hit = {k: self._last_hit[k] for k in self.tracks}
        batch = []
        for i, o in enumerate(observations):
            if i >= c.max_observations_per_update:
                self.rejected += 1
                break
            if (not o.valid() or not 0 <= now_s - o.timestamp_s <= c.max_age_s
                    or o.sigma_m > c.max_sigma_m):
                self.rejected += 1
                continue
            batch.append(o)
        batch.sort(key=lambda o: (o.timestamp_s, o.sigma_m, -o.confidence,
                                  o.sensor_id, o.detection_id))
        for o in batch:
            key = o.sensor_id, o.detection_id, o.timestamp_s
            if key in self._seen or len(self._seen) >= c.max_seen:
                self.rejected += 1
                continue
            self._seen[key] = o.timestamp_s
            material = o.material if o.source != "sonar" and o.confidence >= c.confidence_min else "unknown"
            choices = []
            for k, t in self.tracks.items():
                dt = o.timestamp_s - t.timestamp_s
                equivalent = material == t.material
                # Contacts that cannot resolve material never confirm/refresh a plastic track.
                if not equivalent:
                    continue
                predict = max(0., dt)
                distance = hypot(o.east_m - t.east_m - t.ve_mps * predict,
                                 o.north_m - t.north_m - t.vn_mps * predict)
                # Match older rows for rejection, not to replay the motion estimate.
                if distance <= min(c.association_distance_m, 3 * hypot(o.sigma_m, t.sigma_m)):
                    choices.append((distance, k, dt))
            choices.sort()
            # Don't guess between competing tracks when the second fit is nearly as good.
            if len(choices) > 1 and choices[1][0] - choices[0][0] < .15:
                self.rejected += 1
                continue
            if not choices:
                if len(self.tracks) >= c.max_tracks:
                    self.rejected += 1
                    continue
                k, dt, old = self._next_id, 0., None
                self._next_id += 1
            else:
                _, k, dt = choices[0]
                old = self.tracks[k]
                # Within one batch the best spatial estimate at this time came first.
                # Across batches preserve the first committed sample and its velocity.
                if dt <= 0:
                    self.rejected += 1
                    continue
            hits = old.hits if old else 0
            ve, vn = (old.ve_mps, old.vn_mps) if old else (0., 0.)
            if not old or o.timestamp_s - self._last_hit[k] >= c.min_confirmation_interval_s:
                hits += 1
                self._last_hit[k] = o.timestamp_s
                if old and dt > 0:
                    de, dn = o.east_m - old.east_m, o.north_m - old.north_m
                    scale = min(.4 / dt, c.max_drift_mps / max(hypot(de, dn), 1e-9))
                    ve, vn = ve * .6 + de * scale, vn * .6 + dn * scale
                    speed = hypot(ve, vn)
                    if speed > c.max_drift_mps:
                        ve, vn = ve * c.max_drift_mps / speed, vn * c.max_drift_mps / speed
            self.tracks[k] = Track(k, o.east_m, o.north_m, ve, vn, o.sigma_m,
                                   o.timestamp_s, material, o.confidence, hits, False)
        self.tracks = {k: replace(t, eligible=self._eligible(t, now_s)) for k, t in self.tracks.items()}
        return tuple(t for t in self.tracks.values() if t.eligible)
