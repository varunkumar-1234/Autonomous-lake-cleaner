"""Optional V0.1 extensions.

Obstacles, vessel failures and communication outages are scenario design inputs. The tabulated sensor model,
power curves and vertical debris motion need physical values that this project has not measured. Their entries
in config/extensions.json are null and a scenario that requires them refuses to run until a parameter file that
names its source supplies every value.
"""
from __future__ import annotations

import bisect
import copy
import json
import math
from pathlib import Path

MODEL_FEATURES = ("vertical", "sensor_model", "power_curves")
EPSILON = 1e-9


def missing_values(value, prefix=""):
    """Dotted names of every null entry in a nested parameter block."""
    if value is None:
        return [prefix]
    if isinstance(value, dict):
        return [name for key, item in value.items() if not key.startswith("_")
                for name in missing_values(item, f"{prefix}.{key}" if prefix else key)]
    if isinstance(value, list):
        return [name for index, item in enumerate(value) for name in missing_values(item, f"{prefix}[{index}]")]
    return []


def merge(base, update):
    for key, value in update.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def load_extensions(defaults_path: Path, parameter_paths=()):
    """Read the unknown-valued defaults and overlay user parameter files, each of which must cite a source."""
    extensions = json.loads(defaults_path.read_text(encoding="utf-8"))
    sources = []
    for path in parameter_paths:
        supplied = json.loads(Path(path).read_text(encoding="utf-8"))
        source = supplied.pop("source", None)
        if not isinstance(source, str) or not source.strip():
            raise ValueError(f"{path}: a parameter file needs a non-empty top-level \"source\" naming where its values come from.")
        unknown = [key for key in supplied if key not in MODEL_FEATURES]
        if unknown:
            raise ValueError(f"{path}: unknown parameter blocks {unknown}; expected {list(MODEL_FEATURES)}.")
        merge(extensions, copy.deepcopy(supplied))
        sources.append({"file": str(path), "source": source})
    extensions["_sources"] = sources
    return extensions


def check_required(model, scenario):
    """Raise if a scenario requires a model feature whose parameters are still unknown."""
    extensions = model.get("extensions", {})
    missing = []
    for feature in scenario.get("requires", []):
        if feature not in MODEL_FEATURES:
            raise ValueError(f"{scenario['id']}: unknown required feature {feature!r}.")
        names = missing_values(extensions.get(feature))
        if names == [""]:
            missing.append(f"{feature} (whole block)")
        elif names:
            # Name each parameter once; per-material entries are listed in config/extensions.json.
            missing.append(f"{feature}: " + ", ".join(dict.fromkeys(name.split(".")[0] for name in names)))
    if missing:
        raise ValueError(f"{scenario['id']} needs values that are unknown in this project ({'; '.join(missing)}). "
                         "Supply them with --params FILE; the file must name its source.")


class Table:
    """Piecewise-linear table that refuses to extrapolate."""

    def __init__(self, xs, ys, name: str):
        if len(xs) != len(ys) or len(xs) < 2:
            raise ValueError(f"{name}: needs at least two points and matching lengths.")
        if not all(math.isfinite(v) for v in (*xs, *ys)):
            raise ValueError(f"{name}: values must be finite.")
        if any(b <= a for a, b in zip(xs, xs[1:])):
            raise ValueError(f"{name}: abscissae must increase strictly.")
        self.xs, self.ys, self.name = list(xs), list(ys), name

    def __call__(self, x: float) -> float:
        if x < self.xs[0] - EPSILON or x > self.xs[-1] + EPSILON:
            raise ValueError(f"{self.name}: {x:g} is outside the tabulated range [{self.xs[0]:g}, {self.xs[-1]:g}].")
        x = min(max(x, self.xs[0]), self.xs[-1])
        index = min(max(bisect.bisect_right(self.xs, x) - 1, 0), len(self.xs) - 2)
        x0, x1, y0, y1 = self.xs[index], self.xs[index + 1], self.ys[index], self.ys[index + 1]
        return y0 + (y1 - y0) * (x - x0) / (x1 - x0)

    def covers(self, low: float, high: float) -> bool:
        return self.xs[0] <= low + EPSILON and self.xs[-1] >= high - EPSILON


class SensorTable:
    """Detection probability and per-axis noise as functions of range to the nearest sensing vessel."""

    def __init__(self, settings):
        ranges = settings["range_m"]
        self.detection = Table(ranges, settings["detection_probability"], "sensor_model.detection_probability")
        self.sigma = Table(ranges, settings["sigma_m"], "sensor_model.sigma_m")
        if ranges[0] != 0:
            raise ValueError("sensor_model.range_m must start at 0.")
        if not all(0 <= p <= 1 for p in settings["detection_probability"]):
            raise ValueError("sensor_model.detection_probability must lie in [0, 1].")
        if any(s < 0 for s in settings["sigma_m"]):
            raise ValueError("sensor_model.sigma_m must be non-negative.")
        self.maximum = ranges[-1]
        self.false_alarms = settings["false_alarms_per_scan"]
        if not (math.isfinite(self.false_alarms) and self.false_alarms >= 0):
            raise ValueError("sensor_model.false_alarms_per_scan must be a non-negative number.")


class PowerCurves:
    def __init__(self, settings, model):
        self.propulsion = Table(settings["propulsion"]["speed_m_s"], settings["propulsion"]["power_w"],
                                "power_curves.propulsion")
        self.jet = Table(settings["jet"]["speed_m_s"], settings["jet"]["power_w"], "power_curves.jet")
        self.collector = Table(settings["collector"]["inflow_m_s"], settings["collector"]["power_w"],
                               "power_curves.collector")
        self.maximum_speed = model["vessels"]["speed_m_s"]
        checks = ((self.propulsion, 0, self.maximum_speed),
                  (self.jet, model["flow"]["jet_speed_m_s"], model["flow"]["jet_speed_m_s"]),
                  (self.collector, model["collector"]["inflow_m_s"], model["collector"]["inflow_m_s"]))
        for table, low, high in checks:
            if not table.covers(low, high):
                raise ValueError(f"{table.name} must cover {low:g} to {high:g}.")

    def propulsion_w(self, speed: float) -> float:
        # Obstacle contact can push a hull faster than its propulsion; that motion draws no extra power.
        return self.propulsion(min(speed, self.maximum_speed))


class Circle:
    def __init__(self, center, radius):
        if radius <= 0:
            raise ValueError("Obstacle radius must be positive.")
        self.center, self.radius = tuple(center), radius

    def distance(self, point):
        """Signed distance to the boundary, negative inside."""
        return math.hypot(point[0] - self.center[0], point[1] - self.center[1]) - self.radius

    def normal(self, point):
        dx, dy = point[0] - self.center[0], point[1] - self.center[1]
        length = math.hypot(dx, dy)
        return (dx / length, dy / length) if length else (1.0, 0.0)

    def blocks(self, start, end) -> bool:
        sx, sy = end[0] - start[0], end[1] - start[1]
        length_squared = sx * sx + sy * sy
        fraction = 0.0
        if length_squared:
            fraction = ((self.center[0] - start[0]) * sx + (self.center[1] - start[1]) * sy) / length_squared
            fraction = min(1.0, max(0.0, fraction))
        closest = (start[0] + sx * fraction, start[1] + sy * fraction)
        return self.distance(closest) < -EPSILON

    def describe(self):
        return {"circle": {"center_m": list(self.center), "radius_m": self.radius}}


class Rectangle:
    def __init__(self, low, high):
        if not all(h > l for l, h in zip(low, high)):
            raise ValueError("Rectangle max_m must exceed min_m on both axes.")
        self.low, self.high = tuple(low), tuple(high)

    def distance(self, point):
        qx = max(self.low[0] - point[0], point[0] - self.high[0])
        qy = max(self.low[1] - point[1], point[1] - self.high[1])
        outside = math.hypot(max(qx, 0.0), max(qy, 0.0))
        return outside + min(max(qx, qy), 0.0)

    def normal(self, point):
        qx = max(self.low[0] - point[0], point[0] - self.high[0])
        qy = max(self.low[1] - point[1], point[1] - self.high[1])
        if qx > 0 or qy > 0:
            nearest = (min(max(point[0], self.low[0]), self.high[0]), min(max(point[1], self.low[1]), self.high[1]))
            dx, dy = point[0] - nearest[0], point[1] - nearest[1]
            length = math.hypot(dx, dy)
            return (dx / length, dy / length)
        # Inside: leave through the nearest face.
        faces = [(point[0] - self.low[0], (-1.0, 0.0)), (self.high[0] - point[0], (1.0, 0.0)),
                 (point[1] - self.low[1], (0.0, -1.0)), (self.high[1] - point[1], (0.0, 1.0))]
        return min(faces, key=lambda item: item[0])[1]

    def blocks(self, start, end) -> bool:
        low = (self.low[0] + EPSILON, self.low[1] + EPSILON)
        high = (self.high[0] - EPSILON, self.high[1] - EPSILON)
        enter, leave = 0.0, 1.0
        for axis in (0, 1):
            delta = end[axis] - start[axis]
            if abs(delta) < 1e-15:
                if not low[axis] < start[axis] < high[axis]:
                    return False
                continue
            a, b = (low[axis] - start[axis]) / delta, (high[axis] - start[axis]) / delta
            enter, leave = max(enter, min(a, b)), min(leave, max(a, b))
            if enter >= leave:
                return False
        return True

    def describe(self):
        return {"rectangle": {"min_m": list(self.low), "max_m": list(self.high)}}


def make_obstacle(item):
    if set(item) == {"circle"}:
        return Circle(item["circle"]["center_m"], item["circle"]["radius_m"])
    if set(item) == {"rectangle"}:
        return Rectangle(item["rectangle"]["min_m"], item["rectangle"]["max_m"])
    raise ValueError(f"Obstacle must be a single circle or rectangle: {item}")


def push_out(point, obstacles, clearance: float = 0.0):
    """Move a point to at least `clearance` outside every obstacle boundary."""
    for _ in range(3):
        moved = False
        for obstacle in obstacles:
            gap = obstacle.distance(point)
            if gap < clearance - EPSILON:
                nx, ny = obstacle.normal(point)
                point = (point[0] + nx * (clearance - gap), point[1] + ny * (clearance - gap))
                moved = True
        if not moved:
            break
    return point


def line_blocked(start, end, obstacles) -> bool:
    return any(obstacle.blocks(start, end) for obstacle in obstacles)


def poisson(randomizer, mean: float) -> int:
    """Knuth's method; adequate for the small per-scan means used here."""
    if mean <= 0:
        return 0
    threshold, count, product = math.exp(-mean), 0, randomizer.random()
    while product > threshold:
        count += 1
        product *= randomizer.random()
    return count


class Schedule:
    """Vessel failures and communication outages from a scenario."""

    MODES = ("stopped", "jet", "sensor")

    def __init__(self, failures, outages, fleet_size: int):
        self.failures = []
        for item in failures:
            if item["mode"] not in self.MODES:
                raise ValueError(f"Failure mode must be one of {self.MODES}: {item}")
            if item["vessel"] < fleet_size:
                self.failures.append((item["vessel"], item["mode"], item["time_s"], item.get("until_s", math.inf)))
        self.outages = []
        for item in outages:
            vessels = range(fleet_size) if item["vessels"] == "all" else [v for v in item["vessels"] if v < fleet_size]
            if item["end_s"] <= item["start_s"]:
                raise ValueError(f"Outage must end after it starts: {item}")
            self.outages.append((frozenset(vessels), item["start_s"], item["end_s"]))

    def __bool__(self):
        return bool(self.failures or self.outages)

    def failed(self, vessel: int, mode: str, time: float) -> bool:
        return any(v == vessel and m == mode and start - EPSILON <= time < end - EPSILON
                   for v, m, start, end in self.failures)

    def offline(self, vessel: int, time: float) -> bool:
        return any(vessel in group and start - EPSILON <= time < end - EPSILON for group, start, end in self.outages)
