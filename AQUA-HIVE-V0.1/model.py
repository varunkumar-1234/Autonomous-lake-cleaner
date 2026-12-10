"""Deterministic, reduced-order surface transport and shepherding."""
from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import dataclass

Vector = tuple[float, float]
ZERO = (0.0, 0.0)


def add(a: Vector, b: Vector) -> Vector:
    return a[0] + b[0], a[1] + b[1]


def sub(a: Vector, b: Vector) -> Vector:
    return a[0] - b[0], a[1] - b[1]


def scale(a: Vector, k: float) -> Vector:
    return a[0] * k, a[1] * k


def norm(a: Vector) -> float:
    return math.hypot(*a)


def unit(a: Vector) -> Vector:
    length = norm(a)
    return scale(a, 1 / length) if length else ZERO


def limit(a: Vector, maximum: float) -> Vector:
    length = norm(a)
    return scale(a, maximum / length) if length > maximum else a


def centroid(points: list[Vector]) -> Vector:
    return tuple(sum(values) / len(points) for values in zip(*points))


def bounded(position: Vector, dimensions: Vector, margin: float = 0) -> Vector:
    return tuple(min(max(value, margin), edge - margin)
                 for value, edge in zip(position, dimensions))


def dbscan(points: list[Vector], radius: float, minimum: int) -> list[int]:
    """Label density-connected points, leaving noise at -1."""
    neighbors = [[j for j, other in enumerate(points)
                  if norm(sub(point, other)) <= radius] for point in points]
    labels = [-1] * len(points)
    visited = set()
    label = 0
    for index, local in enumerate(neighbors):
        if index in visited:
            continue
        visited.add(index)
        if len(local) < minimum:
            continue
        labels[index] = label
        pending = deque(local)
        queued = set(local)
        while pending:
            neighbor = pending.popleft()
            if neighbor not in visited:
                visited.add(neighbor)
                if len(neighbors[neighbor]) >= minimum:
                    for reachable in neighbors[neighbor]:
                        if reachable not in queued:
                            pending.append(reachable)
                            queued.add(reachable)
            if labels[neighbor] == -1:
                labels[neighbor] = label
        label += 1
    return labels


@dataclass
class Particle:
    identifier: int
    material: str
    mobility: float
    position: Vector
    velocity: Vector = ZERO
    captured_at: float | None = None


@dataclass
class Vessel:
    identifier: int
    position: Vector
    velocity: Vector = ZERO
    jet: Vector = ZERO
    target: Vector | None = None
    aim: Vector | None = None
    assignment: int | None = None
    role: str = "search"


@dataclass
class Track:
    position: Vector
    velocity: Vector
    last_seen: float
    sigma: float


def load_case(defaults_path, scenario_path):
    model = json.loads(defaults_path.read_text(encoding="utf-8"))
    scenario = json.loads(scenario_path.read_text(encoding="utf-8"))
    for key, value in scenario.get("overrides", {}).items():
        model[key].update(value)
    return model, scenario


def dispersion(points: list[Vector]) -> float:
    if not points:
        return 0.0
    center = centroid(points)
    return math.sqrt(sum(norm(sub(point, center)) ** 2 for point in points) / len(points))


def separation(first: Vector, second: Vector, proposed_first: Vector, proposed_second: Vector) -> float:
    """Closest separation of two linearly interpolated motions over a step."""
    start = sub(first, second)
    relative = sub(sub(proposed_first, proposed_second), start)
    length_squared = relative[0] ** 2 + relative[1] ** 2
    if not length_squared:
        return norm(start)
    fraction = -(start[0] * relative[0] + start[1] * relative[1]) / length_squared
    return norm(add(start, scale(relative, min(1.0, max(0.0, fraction)))))


class Simulation:
    def __init__(self, model, scenario, size: int, seed: int, jets: bool = True):
        self.model = model
        self.scenario = scenario
        self.seed = seed
        self.jets = jets
        self.dimensions = tuple(model["domain"]["size_m"])
        self.collector = tuple(model["collector"]["position_m"])
        self.sensor_random = random.Random(seed + 83_791)
        self.time = 0.0
        self.particles = self.initialize_particles()
        self.vessels = self.initialize_vessels(size)
        self.tracks: dict[int, Track] = {}
        self.current_credit = self.distance = 0.0
        self.propulsion_wh = self.jet_wh = self.pump_wh = 0.0
        self.detections = self.visible_opportunities = self.surface_opportunities = 0
        self.position_error_squared = 0.0
        self.collision_steps = self.prevented_pairs = 0
        self.minimum_separation = None
        self.initial_dispersion = dispersion([p.position for p in self.particles])
        self.peak_dispersion = self.initial_dispersion

    def initialize_particles(self) -> list[Particle]:
        randomizer = random.Random(self.seed)
        spread = self.scenario["replica_jitter_m"] if self.seed != self.scenario["seed"] else 0
        materials = self.model["particles"]["mobility"]
        particles = []
        for index, item in enumerate(self.scenario["initial_debris"]):
            jitter = tuple(randomizer.uniform(-spread, spread) for _ in range(2))
            position = bounded(add(tuple(item["xy_m"]), jitter), self.dimensions, 0.1)
            particles.append(Particle(index, item["material"], materials[item["material"]], position))
        return particles

    def initialize_vessels(self, size: int) -> list[Vessel]:
        stations = self.model["vessels"]["start_positions_m"]
        if not 0 <= size <= len(stations):
            raise ValueError(f"Fleet size must be between 0 and {len(stations)}.")
        return [Vessel(index, tuple(stations[index])) for index in range(size)]

    def observe(self):
        sensor = self.model["sensor"]
        maximum = sensor["range_m"]
        for particle in self.particles:
            # Draw the same sequence for every fleet, even after capture.
            miss = self.sensor_random.random()
            noise = (self.sensor_random.gauss(0, sensor["sigma_m"]),
                     self.sensor_random.gauss(0, sensor["sigma_m"]))
            if particle.captured_at is not None:
                continue
            self.surface_opportunities += 1
            if not self.vessels:
                continue
            distance = min(norm(sub(particle.position, v.position)) for v in self.vessels)
            if distance > maximum:
                continue
            self.visible_opportunities += 1
            if miss < sensor["miss_probability"]:
                continue
            self.detections += 1
            gain = 0.6 + 0.4 * distance / maximum
            noise = scale(noise, gain)
            position = add(particle.position, noise)
            self.position_error_squared += noise[0] ** 2 + noise[1] ** 2

            previous = self.tracks.get(particle.identifier)
            if previous:
                elapsed = self.time - previous.last_seen
                predicted = add(previous.position, scale(previous.velocity, elapsed))
                residual = sub(position, predicted)
                position = add(predicted, scale(residual, sensor["position_gain"]))
                velocity = limit(add(previous.velocity, scale(residual, sensor["velocity_gain"] / elapsed)),
                                 self.model["flow"]["speed_cap_m_s"])
            else:
                velocity = ZERO
            self.tracks[particle.identifier] = Track(position, velocity, self.time, sensor["sigma_m"] * gain)
        self.tracks = {identifier: track for identifier, track in self.tracks.items()
                       if self.time - track.last_seen <= sensor["track_ttl_s"] + 1e-8}

    def plan(self):
        settings = self.model["controller"]
        if not self.vessels:
            return
        locations = [bounded(add(t.position, scale(t.velocity, self.time - t.last_seen)),
                             self.dimensions) for t in self.tracks.values()]
        labels = dbscan(locations, settings["cluster_radius_m"], settings["min_samples"])
        groups = {}
        for identifier, point, label in zip(self.tracks, locations, labels):
            key = label if label >= 0 else -identifier - 1
            groups.setdefault(key, []).append((identifier, point))
        intake = self.model["collector"]
        targets = []
        for members in groups.values():
            members = [(identifier, point) for identifier, point in members
                       if norm(sub(point, self.collector)) > intake["handover_radius_m"]]
            if not members:
                continue
            center = centroid([point for _, point in members])
            direction = unit(sub(self.collector, center))
            lateral = (-direction[1], direction[0])
            members.sort(key=lambda item: sum(a * b for a, b in zip(sub(item[1], center), lateral)))
            slots = min(settings["max_slots_per_cluster"],
                        math.ceil(len(members) / settings["particles_per_slot"]))
            for slot in range(slots):
                start = slot * len(members) // slots
                end = (slot + 1) * len(members) // slots
                section = members[start:end]
                aim = centroid([point for _, point in section])
                target = self.push_position(aim)
                identifier = min(identifier for identifier, _ in section)
                targets.append((identifier, target, aim, len(section), "herd" if len(members) > 1 else "isolate"))

        fleet = list(self.vessels)
        while fleet and targets:
            def cost(pair):
                vessel, target = pair
                identifier, position, aim, count, role = target
                return (norm(sub(vessel.position, position))
                        + 0.20 * norm(sub(aim, self.collector))
                        - 2.8 * math.log1p(count)
                        - (settings["assignment_bias_m"] if vessel.assignment == identifier else 0),
                        vessel.identifier, identifier)
            vessel, target = min(((v, t) for v in fleet for t in targets), key=cost)
            vessel.assignment, vessel.target, vessel.aim, _, vessel.role = target
            fleet.remove(vessel)
            targets.remove(target)

        waypoints = settings["search_waypoints_m"]
        for vessel in fleet:
            if self.tracks:
                vessel.target = tuple(self.model["vessels"]["start_positions_m"][vessel.identifier])
                vessel.role = "standby"
            else:
                index = (vessel.identifier + int(self.time / settings["search_leg_s"])) % len(waypoints)
                vessel.target = tuple(waypoints[index])
                vessel.role = "search"
            vessel.aim = vessel.assignment = None

    def push_position(self, aim: Vector) -> Vector:
        settings = self.model["controller"]
        direction = unit(sub(self.collector, aim))
        setback = settings["setback_m"]
        margin = self.model["vessels"]["radius_m"]
        ideal = sub(aim, scale(direction, setback))
        target = bounded(ideal, self.dimensions, margin)
        if norm(sub(target, ideal)) <= 0.1:
            return target
        # At a wall, approach diagonally from the interior when backing up is impossible.
        alternatives = [target]
        for angle in (-0.72, 0.72, -1.22, 1.22):
            x, y = direction
            alternative = (x * math.cos(angle) - y * math.sin(angle),
                           x * math.sin(angle) + y * math.cos(angle))
            alternatives.append(bounded(sub(aim, scale(alternative, setback)), self.dimensions, margin))

        def station_score(point):
            axis = sub(aim, point)
            return sum(a * b for a, b in zip(unit(axis), direction)) * min(norm(axis) / setback, 1.0)

        return max(alternatives, key=station_score)

    def navigate(self, dt: float):
        settings = self.model["vessels"]
        old = [vessel.position for vessel in self.vessels]
        radius = settings["radius_m"]
        for vessel in self.vessels:
            desired = limit(scale(sub(vessel.target, vessel.position), settings["position_gain_s_inv"]),
                            settings["speed_m_s"])
            avoid = ZERO
            for other in self.vessels:
                if other is vessel:
                    continue
                difference = sub(vessel.position, other.position)
                distance = norm(difference)
                if distance < settings["avoidance_range_m"]:
                    # Give oncoming vessels a lateral path as well as radial separation.
                    away = unit(difference)
                    lateral = (-away[1], away[0])
                    force = 1 - distance / settings["avoidance_range_m"]
                    avoid = add(avoid, scale(add(away, scale(lateral, 0.75)), settings["speed_m_s"] * force))
            command = limit(add(desired, avoid), settings["speed_m_s"])
            acceleration = limit(sub(command, vessel.velocity), settings["acceleration_m_s2"] * dt)
            vessel.velocity = add(vessel.velocity, acceleration)

        proposed = [bounded(add(v.position, scale(v.velocity, dt)), self.dimensions, radius)
                    for v in self.vessels]
        # Repeat because stopping one vessel can affect a different encounter.
        while True:
            blocked = set()
            for i in range(len(old)):
                for j in range(i + 1, len(old)):
                    if separation(old[i], old[j], proposed[i], proposed[j]) < 2 * radius - 1e-8:
                        self.prevented_pairs += 1
                        blocked.update((i, j))
            if not blocked:
                break
            if all(proposed[index] == old[index] for index in blocked):
                break
            for index in blocked:
                proposed[index] = old[index]

        for i in range(len(old)):
            for j in range(i + 1, len(old)):
                distance = separation(old[i], old[j], proposed[i], proposed[j])
                if self.minimum_separation is None or distance < self.minimum_separation:
                    self.minimum_separation = distance
                self.collision_steps += int(distance < 2 * radius - 1e-8)

        for index, vessel in enumerate(self.vessels):
            displacement = sub(proposed[index], old[index])
            vessel.position = proposed[index]
            vessel.velocity = scale(displacement, 1 / dt)
            self.distance += norm(displacement)
            fraction = norm(vessel.velocity) / settings["speed_m_s"]
            self.propulsion_wh += (settings["idle_w"] + settings["propulsion_w"] * fraction ** 3) * dt / 3600
            vessel.jet = ZERO
            if self.jets and vessel.aim is not None:
                axis = sub(vessel.aim, vessel.position)
                direction = unit(sub(self.collector, vessel.aim))
                alignment = sum(a * b for a, b in zip(unit(axis), direction))
                flow = self.model["flow"]
                if (flow["jet_min_aim_range_m"] <= norm(axis) <= flow["jet_max_aim_range_m"]
                        and alignment >= flow["jet_min_alignment"]):
                    vessel.jet = unit(axis)
                    self.jet_wh += flow["jet_power_w"] * dt / 3600

    def flow_at(self, position: Vector, active_jets: list[Vessel]) -> Vector:
        flow = self.model["flow"]
        collector = self.model["collector"]
        vx, vy = self.model["domain"]["ambient_current_m_s"]
        dx, dy = self.collector[0] - position[0], self.collector[1] - position[1]
        distance = math.hypot(dx, dy)
        radius = collector["influence_radius_m"]
        if 0 < distance < radius:
            gain = collector["inflow_m_s"] * (1 - distance / radius) / distance
            vx += gain * dx
            vy += gain * dy
        for vessel in active_jets:
            offset_x = position[0] - vessel.position[0]
            offset_y = position[1] - vessel.position[1]
            jet_x, jet_y = vessel.jet
            along = offset_x * jet_x + offset_y * jet_y
            if 0 < along < flow["jet_range_m"]:
                across = offset_y * jet_x - offset_x * jet_y
                width = flow["jet_width_m"] + flow["jet_spread"] * along
                strength = flow["jet_speed_m_s"] * math.exp(
                    -along / flow["jet_decay_m"] - 0.5 * (across / width) ** 2)
                vx += strength * jet_x
                vy += strength * jet_y
        return limit((vx, vy), flow["speed_cap_m_s"])

    def transport(self, dt: float):
        collector = self.model["collector"]
        self.current_credit = min(collector["burst_capacity"], self.current_credit + collector["rate_s_inv"] * dt)
        active_jets = [v for v in self.vessels if v.jet != ZERO]
        eligible = []
        for particle in self.particles:
            if particle.captured_at is not None:
                continue
            drift = scale(self.flow_at(particle.position, active_jets), particle.mobility)
            next_position = bounded(add(particle.position, scale(drift, dt)), self.dimensions)
            particle.velocity = scale(sub(next_position, particle.position), 1 / dt)
            particle.position = next_position
            distance = norm(sub(particle.position, self.collector))
            if distance <= collector["capture_radius_m"]:
                eligible.append((distance, particle.identifier, particle))
        for _, _, particle in sorted(eligible)[:int(self.current_credit + 1e-10)]:
            particle.captured_at = round(self.time + dt, 8)
            particle.velocity = ZERO
            self.current_credit -= 1
            self.tracks.pop(particle.identifier, None)
        self.pump_wh += collector["power_w"] * dt / 3600

    def snapshot(self):
        return {
            "t": round(self.time, 8),
            "debris": [(p.identifier, *p.position, *p.velocity, p.captured_at) for p in self.particles],
            "vessels": [(v.identifier, *v.position, *v.velocity, *v.jet, v.role) for v in self.vessels],
            "tracks": [(identifier, *t.position, *t.velocity, t.last_seen, t.sigma)
                       for identifier, t in sorted(self.tracks.items())],
        }

    def run(self, dt: float, duration: float, sample: float):
        scan = self.model["sensor"]["interval_s"]
        for duration_value in (duration, sample, scan):
            if not math.isclose(duration_value / dt, round(duration_value / dt), abs_tol=1e-8):
                raise ValueError("Duration, sample interval and sensor interval must be multiples of dt.")
        steps = round(duration / dt)
        scans = round(scan / dt)
        samples = round(sample / dt)
        for step in range(steps + 1):
            self.time = step * dt
            if step % scans == 0 and step < steps:
                self.observe()
                self.plan()
            if step % samples == 0 or step == steps:
                yield self.snapshot()
            if step < steps:
                self.navigate(dt)
                self.transport(dt)
                active = [p.position for p in self.particles if p.captured_at is None]
                self.peak_dispersion = max(self.peak_dispersion, dispersion(active))

    def metrics(self):
        capture_times = sorted(p.captured_at for p in self.particles if p.captured_at is not None)
        count = len(self.particles)
        captured = len(capture_times)
        halfway = (count + 1) // 2
        energy = self.propulsion_wh + self.jet_wh + self.pump_wh
        return {
            "particles": count, "captured": captured, "recovery_percent": 100 * captured / count,
            "first_capture_s": capture_times[0] if captured else None,
            "time_to_50_percent_s": capture_times[halfway - 1] if captured >= halfway else None,
            "last_capture_s": capture_times[-1] if captured else None,
            "energy_wh": energy, "propulsion_wh": self.propulsion_wh,
            "jets_wh": self.jet_wh, "pump_wh": self.pump_wh,
            "wh_per_capture": energy / captured if captured else None, "fleet_travel_m": self.distance,
            "initial_dispersion_m": self.initial_dispersion, "peak_dispersion_m": self.peak_dispersion,
            "final_dispersion_m": dispersion([p.position for p in self.particles if p.captured_at is None]),
            "detections": self.detections, "visible_opportunities": self.visible_opportunities,
            "surface_opportunities": self.surface_opportunities,
            "surface_detection_percent": 100 * self.detections / self.surface_opportunities,
            "conditional_detection_percent": (100 * self.detections / self.visible_opportunities
                                               if self.visible_opportunities else None),
            "measurement_rmse_m": (math.sqrt(self.position_error_squared / self.detections)
                                   if self.detections else None),
            "collision_pair_steps": self.collision_steps, "prevented_pair_moves": self.prevented_pairs,
            "minimum_separation_m": self.minimum_separation,
        }
