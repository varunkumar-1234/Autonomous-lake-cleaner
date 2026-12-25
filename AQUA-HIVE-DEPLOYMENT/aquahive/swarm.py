"""Deterministic, geometry-based surface-herding coordination (ENU, SI)."""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from math import cos, hypot, isfinite, sin

XY = tuple[float, float]


def _add(a: XY, b: XY) -> XY:
    return a[0] + b[0], a[1] + b[1]


def _sub(a: XY, b: XY) -> XY:
    return a[0] - b[0], a[1] - b[1]


def _mul(a: XY, s: float) -> XY:
    return a[0] * s, a[1] * s


def _dot(a: XY, b: XY) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _norm(a: XY) -> float:
    return hypot(*a)


def _xy(a: XY) -> bool:
    return len(a) == 2 and all(isfinite(v) for v in a)


def _segdist(p: XY, a: XY, b: XY) -> float:
    v = _sub(b, a)
    vv = _dot(v, v)
    t = max(0.0, min(1.0, _dot(_sub(p, a), v) / vv)) if vv else 0.0
    return _norm(_sub(p, _add(a, _mul(v, t))))


@dataclass(frozen=True)
class SwarmTrack:
    track_id: str
    stamp_s: float
    position_m: XY
    velocity_mps: XY = (0.0, 0.0)
    eligible: bool = False


@dataclass(frozen=True)
class SwarmBoat:
    boat_id: str
    stamp_s: float
    position_m: XY
    available: bool = True


@dataclass(frozen=True)
class CollectorState:
    stamp_s: float
    mouth_m: XY
    inward_unit: XY  # points from basin through the mouth into the basket
    ready: bool


@dataclass(frozen=True)
class CircleObstacle:
    center_m: XY
    radius_m: float


@dataclass(frozen=True)
class SwarmConfig:
    geofence_m: tuple[float, float, float, float] = (0.0, 0.0, 52.0, 34.0)
    boat_radius_m: float = 2.35
    clearance_m: float = 0.40
    setback_m: float = 4.20
    cluster_radius_m: float = 3.0
    corridor_length_m: float = 2.0
    corridor_half_width_m: float = 0.50
    max_handoff_age_s: float = 4.0
    station_lease_s: float = 0.65
    max_track_age_s: float = 1.2
    max_boat_age_s: float = 0.7
    max_collector_age_s: float = 0.7
    max_prediction_s: float = 0.45
    max_track_speed_mps: float = 1.5
    incumbent_credit_m: float = 0.75
    max_boats: int = 12

    def __post_init__(self):
        x0, y0, x1, y1 = self.geofence_m
        m = self.boat_radius_m + self.clearance_m
        if not all(isfinite(x) for x in self.geofence_m) or min(x1 - x0, y1 - y0) <= 2 * m:
            raise ValueError("geofence must admit a cleared boat")
        positive = (self.boat_radius_m, self.clearance_m, self.setback_m,
                    self.cluster_radius_m, self.corridor_length_m, self.corridor_half_width_m,
                    self.max_handoff_age_s, self.station_lease_s, self.max_track_age_s,
                    self.max_boat_age_s, self.max_collector_age_s, self.max_track_speed_mps)
        if any(not isfinite(x) or x <= 0 for x in positive):
            raise ValueError("swarm limits must be finite and positive")
        if not all(isfinite(x) and x >= 0 for x in (self.max_prediction_s, self.incumbent_credit_m)):
            raise ValueError("prediction and incumbent limits cannot be negative")
        if self.setback_m <= m or type(self.max_boats) is not int or not 1 <= self.max_boats <= 12:
            raise ValueError("setback must clear hull; fleet must be at most 12")


@dataclass(frozen=True)
class BoatAssignment:
    boat_id: str
    role: str  # isolate, herd, standby, hold
    station_m: XY | None
    aim_m: XY | None
    track_ids: tuple[str, ...]
    valid_until_s: float


@dataclass(frozen=True)
class _Station:
    xy: XY
    aim: XY
    ids: tuple[str, ...]


def _global_match(costs: tuple[tuple[float, ...], ...]) -> tuple[int, ...]:
    """Maximize cardinality then minimize cost. Sentinel n means unassigned."""
    n = len(costs[0]) if costs else 0

    @lru_cache(maxsize=None)
    def solve(i: int, used: int) -> tuple[int, float, tuple[int, ...]]:
        if i == len(costs):
            return 0, 0.0, ()
        count, cost, suffix = solve(i + 1, used)
        best = count, cost, (n,) + suffix
        for j, value in enumerate(costs[i]):
            if used & (1 << j) or not isfinite(value):
                continue
            count, cost, suffix = solve(i + 1, used | (1 << j))
            candidate = count - 1, cost + value, (j,) + suffix
            if candidate < best:
                best = candidate
        return best

    return solve(0, 0)[2]


class SwarmCoordinator:
    """One instance per mission. Call from a single scheduler using one clock."""

    def __init__(self, config: SwarmConfig = SwarmConfig()):
        self.config = config
        self.handoff_track_ids: tuple[str, ...] = ()
        self.unserved_track_ids: tuple[str, ...] = ()
        self._handoff_since: dict[str, float] = {}
        self._handoff_exhausted: set[str] = set()
        self._previous: dict[str, set[str]] = {}
        self._last = -1.0

    @staticmethod
    def _fresh(stamp: float, now: float, ttl: float) -> bool:
        return isfinite(stamp) and 0 <= stamp <= now and now - stamp < ttl

    def _safe(self, xy: XY, obstacles: tuple[CircleObstacle, ...]) -> bool:
        a, b, c, d = self.config.geofence_m
        m = self.config.boat_radius_m + self.config.clearance_m
        return (a + m <= xy[0] <= c - m and b + m <= xy[1] <= d - m
                and all(_norm(_sub(xy, o.center_m)) >= o.radius_m + m for o in obstacles))

    def _path_safe(self, start: XY, stop: XY, obstacles: tuple[CircleObstacle, ...]) -> bool:
        m = self.config.boat_radius_m + self.config.clearance_m
        return all(_segdist(o.center_m, start, stop) >= o.radius_m + m for o in obstacles)

    def _inside_corridor(self, p: XY, c: CollectorState) -> bool:
        delta = _sub(p, c.mouth_m)
        axial = _dot(delta, c.inward_unit)
        lateral = _dot(delta, (-c.inward_unit[1], c.inward_unit[0]))
        return -self.config.corridor_length_m <= axial < 0 and abs(lateral) <= self.config.corridor_half_width_m

    def _groups(self, points: dict[str, XY], mouth: XY) -> list[tuple[str, ...]]:
        """Bound each cluster's reach from its anchor; no transitive chaining."""
        remaining = set(points)
        result = []
        while remaining:
            anchor = min(remaining, key=lambda i: (_norm(_sub(points[i], mouth)), i))
            group = tuple(sorted(i for i in remaining
                                 if _norm(_sub(points[i], points[anchor])) <= self.config.cluster_radius_m))
            remaining.difference_update(group)
            result.append(group)
        return sorted(result, key=lambda g: (-len(g), _norm(_sub(self._centroid(g, points), mouth)), g))

    @staticmethod
    def _centroid(ids: tuple[str, ...], points: dict[str, XY]) -> XY:
        return (sum(points[i][0] for i in ids) / len(ids),
                sum(points[i][1] for i in ids) / len(ids))

    def _stations(self, points: dict[str, XY], collector: CollectorState, boats: list[SwarmBoat],
                  obstacles: tuple[CircleObstacle, ...]) -> list[_Station]:
        out = []
        m = self.config.boat_radius_m + self.config.clearance_m
        for ids in self._groups(points, collector.mouth_m):
            aim = self._centroid(ids, points)
            back = _sub(aim, collector.mouth_m)
            norm = _norm(back)
            if norm < 1e-6:
                continue
            back = _mul(back, 1 / norm)
            for angle in (0.0, 0.45, -0.45, 0.78, -0.78):
                u = (cos(angle) * back[0] - sin(angle) * back[1],
                     sin(angle) * back[0] + cos(angle) * back[1])
                p = _add(aim, _mul(u, self.config.setback_m))
                if (_dot(_sub(p, collector.mouth_m), collector.inward_unit) >= -m
                        or not self._safe(p, obstacles)
                        or not self._path_safe(p, aim, obstacles)
                        or any(_norm(_sub(p, s.xy)) < 2 * m for s in out)
                        or not any(self._path_safe(b.position_m, p, obstacles) for b in boats)):
                    continue
                out.append(_Station(p, aim, ids))
                break
            if len(out) == self.config.max_boats:
                break
        return out

    def step(self, now_s: float, boats: tuple[SwarmBoat, ...] | list[SwarmBoat],
             tracks: tuple[SwarmTrack, ...] | list[SwarmTrack], collector: CollectorState,
             obstacles: tuple[CircleObstacle, ...] | list[CircleObstacle] = ()) -> tuple[BoatAssignment, ...]:
        c = self.config
        if not isfinite(now_s) or now_s < 0 or now_s <= self._last:
            raise ValueError("swarm clock must be finite, nonnegative and strictly increasing")
        if (len(boats) > c.max_boats or len({b.boat_id for b in boats}) != len(boats)
                or len({t.track_id for t in tracks}) != len(tracks)
                or not all(isinstance(i, str) and i for i in
                           [b.boat_id for b in boats] + [t.track_id for t in tracks])):
            raise ValueError("invalid fleet size or duplicate/invalid identifiers")
        if any(not _xy(o.center_m) or not isfinite(o.radius_m) or o.radius_m < 0 for o in obstacles):
            raise ValueError("invalid obstacle geometry")
        obstacles = tuple(obstacles)
        self._last = now_s
        fresh_collector = (self._fresh(collector.stamp_s, now_s, c.max_collector_age_s)
                           and _xy(collector.mouth_m) and _xy(collector.inward_unit)
                           and abs(_norm(collector.inward_unit) - 1) <= 1e-6)
        ordered = sorted(boats, key=lambda b: b.boat_id)
        good = [b for b in ordered if b.available is True and self._fresh(b.stamp_s, now_s, c.max_boat_age_s)
                and _xy(b.position_m) and self._safe(b.position_m, obstacles)]
        latest = {t.track_id: t for t in tracks
                  if t.eligible is True and self._fresh(t.stamp_s, now_s, c.max_track_age_s) and _xy(t.position_m)
                  and _xy(t.velocity_mps) and _norm(t.velocity_mps) <= c.max_track_speed_mps}
        points = {}
        observed_outside = set()
        handoff = []
        x0, y0, x1, y1 = c.geofence_m
        if fresh_collector:
            for i, t in sorted(latest.items()):
                p = _add(t.position_m, _mul(t.velocity_mps, min(now_s - t.stamp_s, c.max_prediction_s)))
                if not (x0 <= p[0] <= x1 and y0 <= p[1] <= y1):
                    continue
                # Handoff uses an observed point and an in-corridor projection, never projection alone.
                observed_inside = self._inside_corridor(t.position_m, collector)
                if not observed_inside:
                    observed_outside.add(i)
                if observed_inside and self._inside_corridor(p, collector):
                    if collector.ready is True and i not in self._handoff_exhausted:
                        start = self._handoff_since.setdefault(i, now_s)
                        if now_s - start < c.max_handoff_age_s:
                            handoff.append(i)
                            continue
                        self._handoff_exhausted.add(i)
                points[i] = p
        # Re-arm a timed-out handoff only after fresh evidence of a track outside the corridor.
        if fresh_collector:
            self._handoff_exhausted.difference_update(observed_outside)
        self._handoff_since = {i: self._handoff_since[i] for i in handoff}
        self.handoff_track_ids = tuple(handoff)

        stations = self._stations(points, collector, good, obstacles) if good and fresh_collector else []
        costs = tuple(tuple((_norm(_sub(b.position_m, s.xy))
                             - c.incumbent_credit_m * bool(self._previous.get(b.boat_id, set()).intersection(s.ids)))
                            if self._path_safe(b.position_m, s.xy, obstacles) else float("inf")
                            for s in stations) for b in good)
        assignments = {}
        self._previous = {}
        served = set()
        if fresh_collector:
            for b, index in zip(good, _global_match(costs)):
                if index == len(stations):
                    assignments[b.boat_id] = BoatAssignment(b.boat_id, "standby", None, None, (), now_s)
                    continue
                s = stations[index]
                lease = min(now_s + c.station_lease_s, b.stamp_s + c.max_boat_age_s,
                            collector.stamp_s + c.max_collector_age_s,
                            *(latest[i].stamp_s + c.max_track_age_s for i in s.ids))
                assignments[b.boat_id] = BoatAssignment(b.boat_id, "herd" if len(s.ids) > 1 else "isolate",
                                                        s.xy, s.aim, s.ids, lease)
                served.update(s.ids)
                self._previous[b.boat_id] = set(s.ids)
        self.unserved_track_ids = tuple(sorted(set(latest) - served - set(handoff)))
        return tuple(assignments.get(b.boat_id, BoatAssignment(b.boat_id, "hold", None, None, (), now_s))
                     for b in ordered)
