"""One-tick supervisor and replay API. No network, device or GPIO writes."""
import argparse
from dataclasses import asdict, dataclass, replace
import json
import math
import sys

from .collector import CollectorConfig, CollectorController, CollectorEvent, CollectorSensors
from .detection import (CameraCalibration, DetectionTracker, Observation, Pose, RgbDetection,
                        SonarDetection, TrackingConfig, camera_observation, sonar_observation)
from .swarm import CircleObstacle, CollectorState, SwarmBoat, SwarmConfig, SwarmCoordinator, SwarmTrack
from .uplift import UpliftConfig, UpliftController, UpliftRequest, UpliftTelemetry
from .usv import CurrentSample, Peer, UsvAssignment, UsvConfig, UsvController, UsvPose, UsvSafety
from .wire import reads, record, value

SCHEMA = 1
MAX_LINE_BYTES = 1024 * 1024
MAX_OBSERVATIONS = 512
MAX_FLEET = 12


@dataclass(frozen=True)
class DemoPermit:
    stamp_s: float
    enabled: bool = False
    e_stop: bool = True


@dataclass(frozen=True)
class Settings:
    fleet_ids: tuple[str, ...] = ("usv-01",)
    collector_mouth_m: tuple[float, float] = (46., 17.)
    collector_inward_unit: tuple[float, float] = (1., 0.)
    command_ttl_s: float = .25
    permit_max_age_s: float = .25
    uplift_center_m: tuple[float, float] | None = None
    uplift_exclusion_m: float = 5.

    def __post_init__(self):
        if (not 1 <= len(self.fleet_ids) <= MAX_FLEET or len(set(self.fleet_ids)) != len(self.fleet_ids)
                or any(not x or len(x) > 40 for x in self.fleet_ids)):
            raise ValueError("expected one to twelve distinct provisioned fleet IDs")
        if (not 0 < self.command_ttl_s <= .25 or not 0 < self.permit_max_age_s <= .5
                or not all(map(math.isfinite, (*self.collector_mouth_m, *self.collector_inward_unit)))
                or abs(math.hypot(*self.collector_inward_unit) - 1.) > 1e-6
                or not math.isfinite(self.uplift_exclusion_m) or self.uplift_exclusion_m <= 0
                or (self.uplift_center_m is not None and not all(map(math.isfinite, self.uplift_center_m)))):
            raise ValueError("invalid supervisor limits or collector geometry")


def _object(obj, allowed, required=()):
    if not isinstance(obj, dict) or set(obj) - set(allowed) or set(required) - set(obj):
        raise ValueError(f"missing or unknown fields; allowed={','.join(allowed)}")
    return obj


def _sequence(obj, limit):
    if not isinstance(obj, list) or len(obj) > limit:
        raise ValueError(f"expected array of at most {limit} entries")
    return obj


def _near_zone(pose, center, radius, config):
    # Conservative check for the recorded linear projection, not drift-proof avoidance.
    x, y = (pose.xy_m[i] - center[i] for i in (0, 1))
    u, v = pose.velocity_m_s
    speed2 = u*u + v*v
    t = max(0., min(config.lookahead_s, -(x*u + y*v)/speed2)) if speed2 else 0.
    return math.hypot(x + t*u, y + t*v) <= radius + config.hull_radius_m + config.clearance_m


class ShadowRuntime:
    """Compose the control blocks with explicit time and strictly typed inputs.

    Commands are always shadow intents (actuate=False). A production adapter must
    supply its own local authorization, real clock and physical output interlocks.
    """
    def __init__(self, settings=Settings(), *, tracking=TrackingConfig(), swarm=SwarmConfig(),
                 usv=UsvConfig(), collector=CollectorConfig(), uplift=UpliftConfig(), cameras=None):
        self.settings = settings
        if swarm.geofence_m != usv.bounds_m:
            raise ValueError("swarm and local geofences must use the same coordinates")
        x0, y0, x1, y1 = usv.bounds_m
        for pt in (settings.collector_mouth_m, settings.uplift_center_m):
            if pt is not None and not (x0 < pt[0] < x1 and y0 < pt[1] < y1):
                raise ValueError("station must be inside the geofence")
        self.usv_config = usv
        self.tracker = DetectionTracker(tracking)
        self.observation_limit = min(MAX_OBSERVATIONS, tracking.max_observations_per_update)
        self._collector_links = {}
        self.swarm = SwarmCoordinator(swarm)
        self.usvs = {i: UsvController(usv) for i in settings.fleet_ids}
        self.collector = CollectorController(collector)
        self.uplift = UpliftController(uplift)
        if cameras is not None and (not isinstance(cameras, dict) or len(cameras) > MAX_FLEET * 2):
            raise ValueError("invalid camera roster")
        self.cameras = {k: (v if isinstance(v, CameraCalibration) else record(CameraCalibration, v))
                        for k, v in (cameras or {}).items()}
        self.required_station_inputs = set()
        self.last_s = -math.inf
        self.sequence = 0
        self.faulted = False

    def stop(self, reason):
        self.faulted = True
        return {"schema": SCHEMA, "actuate": False, "status": "fault", "reason": reason,
                "sequence": self.sequence, "valid_until_s": None,
                "usvs": {i: {"enabled": False, "port_n": 0., "starboard_n": 0.,
                             "nozzle_rad": 0., "jet_flow_m3_s": 0.} for i in self.usvs},
                "collector": {"ready": False, "pump_on": False, "gate_open": False},
                "uplift": {"pump_enabled": False, "lower_valve_open": False, "upper_valve_open": False}}

    def step(self, frame):
        if self.faulted:
            return self.stop("session_latched_off")
        self.sequence += 1
        try:
            return self._step(frame)
        except (ValueError, TypeError, OverflowError, KeyError, ArithmeticError) as error:
            return self.stop(str(error))

    def _step(self, frame):
        f = _object(frame, ("schema", "now_s", "permit", "boats", "observations", "rgb", "sonar",
                            "collector", "uplift", "obstacles"), ("schema", "now_s", "boats"))
        if type(f["schema"]) is not int or f["schema"] != SCHEMA:
            raise ValueError("unsupported frame schema")
        now = value(float, f["now_s"])
        if now < 0 or now <= self.last_s:
            raise ValueError("frame time must be nonnegative and strictly increasing")
        self.last_s = now
        permit = record(DemoPermit, f.get("permit", {"stamp_s": now}))
        enabled = permit.enabled and not permit.e_stop and 0 <= now - permit.stamp_s <= self.settings.permit_max_age_s
        manifest = _object(f["boats"], self.settings.fleet_ids, self.settings.fleet_ids)
        boats = {}
        for i in self.settings.fleet_ids:
            row = _object(manifest[i], ("pose", "safety", "current"), ("pose", "safety"))
            pose = record(UsvPose, row["pose"])
            safety = record(UsvSafety, row["safety"])
            current = record(CurrentSample, row["current"]) if row.get("current") is not None else None
            boats[i] = pose, replace(safety, armed=safety.armed and enabled), current

        observations = [record(Observation, o) for o in _sequence(f.get("observations", []), MAX_OBSERVATIONS)]
        observations.extend(self._raw_observations(f))
        if len(observations) > self.observation_limit:
            raise ValueError("combined observation capacity exceeded")
        obstacles = tuple(record(CircleObstacle, o) for o in _sequence(f.get("obstacles", []), 128))

        # A station may be omitted for a boat-only session. Once connected it
        # cannot disappear and then resume on old state.
        present = {name for name in ("collector", "uplift") if f.get(name) is not None}
        if self.required_station_inputs - present:
            raise ValueError("station telemetry stream disappeared")
        self.required_station_inputs |= present
        # Never use an old collector-ready bit.
        collector_out = None
        capture_track = None
        if f.get("collector") is not None:
            c = _object(f["collector"], ("sensors", "enable", "reset", "event", "handoff_track_id"), ("sensors",))
            sensors = record(CollectorSensors, c["sensors"])
            if "permit" in f and permit.e_stop:
                sensors = replace(sensors, estop=True)
            event = record(CollectorEvent, c["event"]) if c.get("event") is not None else None
            link = value(int, c["handoff_track_id"]) if c.get("handoff_track_id") is not None else None
            if link is not None and (not event or event.kind != "outer"):
                raise ValueError("a handoff link is only valid on an outer event")
            had_capture = event is not None and self.collector.capture_confirmed(event.item_id)
            collector_out = self.collector.step(now, sensors,
                enable=value(bool, c.get("enable", False)) and enabled,
                reset=value(bool, c.get("reset", False)),
                event=event)
            if not collector_out.ready:
                self._collector_links.clear()
            elif event is not None:
                self._collector_links = {k: z for k, z in self._collector_links.items() if now <= z[1]}
                if (link is not None and not had_capture and str(link) in self.swarm.handoff_track_ids
                        and 0 <= now - event.stamp_s <= self.collector.config.event_age_s):
                    self._collector_links.setdefault(event.item_id, (link, now +
                        self.collector.config.entry_window_s + self.collector.config.retention_window_s))
                if (event.kind == "retained" and not had_capture
                        and self.collector.capture_confirmed(event.item_id)):
                    linked = self._collector_links.pop(event.item_id, None)
                    capture_track = linked[0] if linked else None
        if f.get("uplift") is not None:
            u = _object(f["uplift"], ("telemetry", "request"), ("telemetry",))
            req = record(UpliftRequest, u.get("request", {}))
            d = record(UpliftTelemetry, u["telemetry"])
            center = self.settings.uplift_center_m
            clear = center is not None
            if center is not None and (req.armed or d.lower_valve_open or d.upper_valve_open):
                obstacles += (CircleObstacle(center, self.settings.uplift_exclusion_m),)
                for i, (pose, safety, current) in tuple(boats.items()):
                    close = _near_zone(pose, center, self.settings.uplift_exclusion_m, self.usv_config)
                    if close or not 0 <= now - pose.stamp_s <= self.usv_config.pose_ttl_s:
                        clear = False
                        boats[i] = pose, replace(safety, obstacle_clear=False), current
            uplift_out = self.uplift.step(now, replace(d, interlock_ok=d.interlock_ok and clear),
                replace(req, armed=req.armed and enabled, estop=req.estop or permit.e_stop))
        else:
            uplift_out = None

        tracks = self.tracker.update(observations, now)
        if capture_track is not None:
            self.tracker.retire_capture(capture_track)
            tracks = tuple(t for t in tracks if t.track_id != capture_track)
        swarm_tracks = tuple(SwarmTrack(str(t.track_id), t.timestamp_s, (t.east_m, t.north_m),
                                       (t.ve_mps, t.vn_mps), t.eligible) for t in tracks)
        swarm_boats = tuple(SwarmBoat(i, pose.stamp_s, pose.xy_m,
                           safety.armed and safety.nav_healthy and safety.obstacle_clear and
                           not safety.flooded and not safety.e_stop)
                           for i, (pose, safety, _) in boats.items())
        collector_state = CollectorState(now, self.settings.collector_mouth_m,
                                          self.settings.collector_inward_unit,
                                          bool(enabled and collector_out and collector_out.ready))
        assignments = self.swarm.step(now, swarm_boats, swarm_tracks, collector_state, obstacles)
        by_id = {a.boat_id: a for a in assignments}
        commands = {}
        for i, (pose, safety, current) in boats.items():
            a = by_id.get(i)
            assignment = None
            if a and a.station_m is not None and a.role != "hold" and now < a.valid_until_s:
                assignment = UsvAssignment(now, a.station_m, a.aim_m, a.role in {"isolate", "herd"}, a.valid_until_s)
            peers = tuple(Peer(p.stamp_s, p.xy_m, p.velocity_m_s) for j, (p, _, _) in boats.items() if j != i)
            cmd = self.usvs[i].step(now, pose, assignment, safety, current=current, peers=peers)
            commands[i] = asdict(cmd)
        return {"schema": SCHEMA, "actuate": False, "status": "shadow", "issued_s": now,
                "valid_until_s": now + self.settings.command_ttl_s, "sequence": self.sequence,
                "demo_enabled": enabled, "usvs": commands,
                "collector": asdict(collector_out) if collector_out else
                    {"ready": False, "pump_on": False, "gate_open": False},
                "uplift": asdict(uplift_out) if uplift_out else
                    {"pump_enabled": False, "lower_valve_open": False, "upper_valve_open": False},
                "assignments": [asdict(a) for a in assignments], "eligible_tracks": [asdict(t) for t in tracks],
                "handoff_track_ids": sorted(self.swarm.handoff_track_ids),
                "retired_capture_track_id": capture_track}

    def _raw_observations(self, frame):
        result = []
        for stream, cls in (("rgb", RgbDetection), ("sonar", SonarDetection)):
            for row in _sequence(frame.get(stream, []), MAX_OBSERVATIONS):
                d = _object(row, ("detection", "pose"), ("detection", "pose"))
                item = record(cls, d["detection"])
                pose = record(Pose, d["pose"])
                if stream == "rgb":
                    if item.sensor_id not in self.cameras:
                        raise ValueError("camera is not provisioned")
                    observation = camera_observation(item, pose, self.cameras[item.sensor_id])
                else:
                    observation = sonar_observation(item, pose)
                if observation is not None:
                    result.append(observation)
        return result


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", help="JSON shadow configuration file (see examples)")
    args = p.parse_args(argv)
    try:
        config = {}
        if args.config:
            with open(args.config, encoding="utf-8") as f:
                config = reads(f.read())
        config = _object(config, ("settings", "tracking", "swarm", "usv", "collector", "uplift", "cameras"))
        runtime = ShadowRuntime(record(Settings, config.get("settings", {})),
            tracking=record(TrackingConfig, config.get("tracking", {})),
            swarm=record(SwarmConfig, config.get("swarm", {})), usv=record(UsvConfig, config.get("usv", {})),
            collector=record(CollectorConfig, config.get("collector", {})),
            uplift=record(UpliftConfig, config.get("uplift", {})), cameras=config.get("cameras"))
    except (ValueError, TypeError, OSError, OverflowError) as error:
        print(f"Configuration error: {error}", file=sys.stderr)
        return 2

    while True:
        raw = sys.stdin.buffer.readline(MAX_LINE_BYTES + 1)
        if not raw:
            return 0
        try:
            if len(raw) > MAX_LINE_BYTES:
                raise ValueError("input frame too large")
            result = runtime.step(reads(raw))
        except (ValueError, TypeError, OverflowError) as error:
            result = runtime.stop(str(error))
        try:
            serialized = json.dumps(result, allow_nan=False)
        except (TypeError, ValueError):
            result = runtime.stop("nonserializable output")
            serialized = json.dumps(result, allow_nan=False)
        print(serialized, flush=True)
        if runtime.faulted:
            return 2


if __name__ == "__main__":
    sys.exit(main())
