"""Observation-only adapter around the V0.1 swarm planner."""
from __future__ import annotations

import importlib.util
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LEGACY = HERE.parent / "AQUA-HIVE-V0.1"


def legacy_module():
    name = "aqua_hive_v01_model"
    if name not in sys.modules:
        entry = importlib.util.spec_from_file_location(name, LEGACY / "model.py")
        if entry is None or entry.loader is None:
            raise RuntimeError("AQUA-HIVE-V0.1/model.py must be beside the V0.2 folder.")
        module = importlib.util.module_from_spec(entry)
        sys.modules[name] = module
        entry.loader.exec_module(module)
    return sys.modules[name]


v01 = legacy_module()


def angle(value):
    return (value + math.pi) % math.tau - math.pi


def clip(value, bound):
    return min(bound, max(-bound, value))


class Controller:
    """Tick input contains time, pose/velocity, observations, gauge and capture IDs."""

    def __init__(self, seed, jets=True, obstacles=()):
        model = json.loads((LEGACY / "config" / "defaults.json").read_text(encoding="utf-8"))
        model["vessels"]["radius_m"] = 2.32
        model["controller"]["setback_m"] = 4.2
        self.planner = v01.Simulation(model, {
            "seed": seed, "replica_jitter_m": 0, "initial_debris": [],
        }, 0, seed, jets)
        self.jets = jets
        self.robots = {}
        self.last_scan = -1
        self.last_time = -1
        self.obstacles = obstacles
        self.confirmed = set()

    def tick(self, packet):
        time = packet["time_s"]
        if not math.isfinite(time) or time <= self.last_time:
            raise ValueError("Simulation tick timestamps must be finite and increasing.")
        self.last_time = time
        self.planner.time = time
        states = packet["vessels"]
        for state in states:
            identifier = state["id"]
            entry = self.robots.setdefault(identifier, v01.Vessel(identifier, (0, 0)))
            entry.position = tuple(state["position_m"][:2])
            entry.velocity = tuple(state["velocity_m_s"][:2])
        self.planner.vessels = [self.robots[s["id"]] for s in states]
        self.confirmed.update(packet.get("captures", []))
        self.planner.tracks = {identifier: track for identifier, track in self.planner.tracks.items()
                               if identifier not in self.confirmed}
        scan = math.floor(time + 1e-7)
        if scan > self.last_scan:
            self.observe(packet.get("observations", []), time)
            self.planner.plan()
            self.last_scan = scan
        return [self.command(state, tuple(packet["current_estimate_m_s"][:2]), states) for state in states]

    def observe(self, observations, now):
        config = self.planner.model["sensor"]
        for msg in sorted(observations, key=lambda msg: (msg["sigma_m"], msg["id"]), reverse=True):
            identifier = msg["id"]
            stamp = msg["time_s"]
            if identifier in self.confirmed or not now - config["track_ttl_s"] <= stamp <= now + 1e-7:
                continue
            position = tuple(msg["position_m"][:2])
            previous = self.planner.tracks.get(identifier)
            if previous is not None and stamp <= previous.last_seen:
                if stamp != previous.last_seen or msg["sigma_m"] >= previous.sigma:
                    continue
                velocity = previous.velocity
            elif previous is not None:
                elapsed = stamp - previous.last_seen
                residual = v01.sub(position, v01.add(previous.position, v01.scale(previous.velocity, elapsed)))
                position = v01.sub(position, v01.scale(residual, 1 - config["position_gain"]))
                velocity = v01.limit(v01.add(previous.velocity,
                                    v01.scale(residual, config["velocity_gain"]/elapsed)), 1.5)
            else:
                velocity = v01.ZERO
            self.planner.tracks[identifier] = v01.Track(position, velocity, stamp, msg["sigma_m"])
        self.planner.tracks = {
            key: track for key, track in self.planner.tracks.items()
            if now - track.last_seen <= config["track_ttl_s"]}

    def command(self, state, current, fleet):
        robot = self.robots[state["id"]]
        yaw = state["yaw_rad"]
        heading = (math.cos(yaw), math.sin(yaw))
        displacement = v01.sub(robot.target or robot.position, robot.position)
        velocity_goal = v01.sub(v01.limit(v01.scale(displacement, .45), 1.05), current)
        for other in fleet:
            if other is state:
                continue
            diff = v01.sub(robot.position, tuple(other["position_m"][:2]))
            distance = v01.norm(diff)
            if 0 < distance < 5.2:
                outward = v01.unit(diff)
                side = (-outward[1], outward[0])
                velocity_goal = v01.add(velocity_goal, v01.scale(
                    v01.add(outward, v01.scale(side, .7)), (5.2-distance)*.45))
        for a, b in self.obstacles:
            ab = v01.sub(b, a)
            ap = v01.sub(robot.position, a)
            dot = sum(x*y for x,y in zip(ap, ab)) / sum(v*v for v in ab)
            closest = v01.add(a, v01.scale(ab, max(0, min(1, dot))))
            diff = v01.sub(robot.position, closest)
            if 0 < v01.norm(diff) < 3.3:
                velocity_goal = v01.add(velocity_goal, v01.scale(v01.unit(diff), (3.3-v01.norm(diff))*.65))
        sx, sy = self.planner.dimensions
        x, y = robot.position
        velocity_goal = v01.add(velocity_goal, (
            .65*(max(0, 2.5-x)-max(0, x-(sx-2.5))),
            .65*(max(0, 2.5-y)-max(0, y-(sy-2.5))),
        ))
        desired = math.atan2(velocity_goal[1], velocity_goal[0]) if v01.norm(velocity_goal) > .04 else yaw
        aim_vector = v01.sub(robot.aim, robot.position) if robot.aim else (0, 0)
        if v01.norm(displacement) < .9 and v01.norm(aim_vector) > .5 and v01.norm(current) < .15:
            desired = math.atan2(aim_vector[1], aim_vector[0])
        error = angle(desired-yaw)
        velocity = sum(a*b for a,b in zip(robot.velocity, heading))
        surge = clip(95*(v01.norm(velocity_goal)*max(0, math.cos(error))-velocity), 100)
        turn = clip(78*error-30*state["yaw_rate_rad_s"], 65)
        jet_angle = angle(math.atan2(aim_vector[1], aim_vector[0])-yaw)
        aid = v01.unit(v01.sub(self.planner.collector, robot.aim)) if robot.aim else (0, 0)
        aligned = sum(a*b for a,b in zip(v01.unit(aim_vector), aid)) >= .45
        jet_flow = .003 if (self.jets and robot.aim and aligned and 2.4 < v01.norm(aim_vector) < 10
                            and abs(jet_angle) < math.pi/3 and v01.norm(displacement) < 2.0) else 0.0
        return {"id": robot.identifier, "port_n": clip((surge-turn)/2, 100),
                "starboard_n": clip((surge+turn)/2, 100), "jet_flow_m3_s": jet_flow,
                "jet_angle_rad": clip(jet_angle, math.pi/3), "role": robot.role,
                "target_m": robot.target}
