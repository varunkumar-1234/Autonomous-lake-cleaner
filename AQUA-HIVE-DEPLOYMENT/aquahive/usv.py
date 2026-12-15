"""Local USV thrust and nozzle control. Pure computation; no device I/O."""
from __future__ import annotations

from dataclasses import dataclass, fields
from math import atan2, cos, hypot, isfinite, pi, sin
from typing import Sequence

Vec2 = tuple[float, float]


@dataclass(frozen=True)
class UsvPose:
    stamp_s: float
    xy_m: Vec2
    velocity_m_s: Vec2  # over ground, in ENU
    yaw_rad: float      # CCW from East
    yaw_rate_rad_s: float


@dataclass(frozen=True)
class UsvAssignment:
    stamp_s: float
    station_m: Vec2
    aim_m: Vec2 | None = None
    allow_jet: bool = False
    valid_until_s: float | None = None


@dataclass(frozen=True)
class UsvSafety:
    stamp_s: float
    armed: bool = False
    e_stop: bool = True
    flooded: bool = True
    battery_v: float = 0.0
    nav_healthy: bool = False
    obstacle_clear: bool = False


@dataclass(frozen=True)
class CurrentSample:
    stamp_s: float
    velocity_m_s: Vec2  # water over ground in ENU, near vessel


@dataclass(frozen=True)
class Peer:
    stamp_s: float
    xy_m: Vec2
    velocity_m_s: Vec2  # over ground, in ENU


@dataclass(frozen=True)
class UsvConfig:
    bounds_m: tuple[float, float, float, float] = (0.0, 0.0, 52.0, 34.0)
    hull_radius_m: float = 2.32
    clearance_m: float = 0.50
    pose_ttl_s: float = 0.35
    safety_ttl_s: float = 0.35
    command_ttl_s: float = 1.50
    peer_ttl_s: float = 0.50
    current_ttl_s: float = 1.00
    lookahead_s: float = 2.0
    battery_min_v: float = 21.0
    position_gain_s_inv: float = 0.45
    speed_cap_m_s: float = 0.75
    max_current_m_s: float = 0.60
    max_measured_speed_m_s: float = 3.0
    max_yaw_rate_rad_s: float = 2.0
    surge_gain_n_s_m: float = 70.0
    surge_drag_n_s2_m2: float = 38.0
    yaw_gain_nm_rad: float = 45.0
    yaw_damping_nm_s_rad: float = 36.0
    thruster_spacing_m: float = 2.014
    max_forward_n: float = 50.0
    max_reverse_n: float = 35.0
    jet_flow_m3_s: float = 0.003
    nozzle_diameter_m: float = 0.05
    nozzle_x_m: float = 1.34
    water_density_kg_m3: float = 998.2
    nozzle_limit_rad: float = pi / 3
    nozzle_margin_rad: float = pi / 18
    jet_station_radius_m: float = 0.75
    jet_max_ground_speed_m_s: float = 0.30
    jet_min_target_range_m: float = 2.4
    jet_max_target_range_m: float = 10.0

    def __post_init__(self) -> None:
        if (len(self.bounds_m) != 4 or not _numbers(*self.bounds_m)
                or any(not _numbers(value) or value <= 0
                       for field in fields(self) if field.name != "bounds_m"
                       for value in (getattr(self, field.name),))):
            raise ValueError("USV configuration values must be finite and positive (except bounds)")
        x0, y0, x1, y1 = self.bounds_m
        if (min(x1 - x0, y1 - y0) <= 2 * (self.hull_radius_m + self.clearance_m)
                or not 0 < self.nozzle_margin_rad < self.nozzle_limit_rad < pi / 2
                or self.jet_min_target_range_m >= self.jet_max_target_range_m):
            raise ValueError("invalid bounds, nozzle angle limits or jet range")


@dataclass(frozen=True)
class UsvCommand:
    port_n: float
    starboard_n: float
    nozzle_rad: float   # relative to hull, positive to port
    jet_flow_m3_s: float
    enabled: bool
    reason: str


def _numbers(*values: float) -> bool:
    try:
        return all(type(v) in (float, int) and isfinite(v) for v in values)
    except OverflowError:
        return False


def _vec(value: Vec2) -> bool:
    return isinstance(value, (tuple, list)) and len(value) == 2 and _numbers(*value)


def _sub(a: Vec2, b: Vec2) -> Vec2:
    return a[0] - b[0], a[1] - b[1]


def _dot(a: Vec2, b: Vec2) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _clip(x: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, x))


def _angle(x: float) -> float:
    return (x + pi) % (2 * pi) - pi


def _fresh(now_s: float, stamp_s: float, ttl_s: float) -> bool:
    return _numbers(stamp_s) and 0 <= stamp_s <= now_s and now_s - stamp_s <= ttl_s


def _stop(reason: str) -> UsvCommand:
    return UsvCommand(0.0, 0.0, 0.0, 0.0, False, reason)


class UsvController:
    """Stateless block; supervisor latches physical E-stop and controls rearming."""

    def __init__(self, config: UsvConfig = UsvConfig()) -> None:
        self.config = config

    def _inside(self, xy: Vec2) -> bool:
        x0, y0, x1, y1 = self.config.bounds_m
        m = self.config.hull_radius_m + self.config.clearance_m
        return x0 + m <= xy[0] <= x1 - m and y0 + m <= xy[1] <= y1 - m

    def step(self, now_s: float, pose: UsvPose, assignment: UsvAssignment | None,
             safety: UsvSafety, *, current: CurrentSample | None = None,
             peers: Sequence[Peer] = ()) -> UsvCommand:
        c = self.config
        if not _numbers(now_s) or now_s < 0:
            return _stop("invalid_clock")
        if not _fresh(now_s, safety.stamp_s, c.safety_ttl_s):
            return _stop("stale_safety")
        if safety.e_stop is not False or safety.flooded is not False:
            return _stop("estop_or_flood")
        if safety.armed is not True or safety.nav_healthy is not True or safety.obstacle_clear is not True:
            return _stop("not_armed_or_navigation_blocked")
        if not _numbers(safety.battery_v) or safety.battery_v < c.battery_min_v:
            return _stop("low_or_invalid_battery")
        if (not _fresh(now_s, pose.stamp_s, c.pose_ttl_s) or not _vec(pose.xy_m)
                or not _vec(pose.velocity_m_s) or not _numbers(pose.yaw_rad, pose.yaw_rate_rad_s)
                or abs(pose.yaw_rad) > pi or abs(pose.yaw_rate_rad_s) > c.max_yaw_rate_rad_s
                or hypot(*pose.velocity_m_s) > c.max_measured_speed_m_s):
            return _stop("stale_or_invalid_pose")
        if assignment is None or not _fresh(now_s, assignment.stamp_s, c.command_ttl_s):
            return _stop("missing_or_stale_assignment")
        if assignment.valid_until_s is not None and (
                not _numbers(assignment.valid_until_s) or assignment.valid_until_s <= now_s):
            return _stop("expired_assignment")
        if (not _vec(assignment.station_m)
                or (assignment.aim_m is not None and not _vec(assignment.aim_m))
                or not self._inside(assignment.station_m)):
            return _stop("invalid_or_outside_station")

        look = c.lookahead_s
        future = tuple(x + look * v for x, v in zip(pose.xy_m, pose.velocity_m_s))
        if not self._inside(pose.xy_m) or not self._inside(future):
            return _stop("geofence")
        # Fresh complete roster is supplied by the host. Normalize measurement age
        # before using constant-velocity closest approach over the same horizon.
        x0, y0, x1, y1 = c.bounds_m
        for peer in peers:
            if (not _fresh(now_s, peer.stamp_s, c.peer_ttl_s) or not _vec(peer.xy_m)
                    or not _vec(peer.velocity_m_s) or hypot(*peer.velocity_m_s) > c.max_measured_speed_m_s
                    or not (x0 <= peer.xy_m[0] <= x1 and y0 <= peer.xy_m[1] <= y1)):
                return _stop("stale_or_invalid_peer")
            p_now = tuple(x + (now_s - peer.stamp_s) * v for x, v in zip(peer.xy_m, peer.velocity_m_s))
            ego_now = tuple(x + (now_s - pose.stamp_s) * v for x, v in zip(pose.xy_m, pose.velocity_m_s))
            p_rel, v_rel = _sub(p_now, ego_now), _sub(peer.velocity_m_s, pose.velocity_m_s)
            vv = _dot(v_rel, v_rel)
            when = _clip(-_dot(p_rel, v_rel) / vv, 0.0, look) if vv > 1e-12 else 0.0
            if hypot(p_rel[0] + when * v_rel[0], p_rel[1] + when * v_rel[1]) <= 2 * c.hull_radius_m + c.clearance_m:
                return _stop("peer_clearance")

        has_current = (current is not None and _fresh(now_s, current.stamp_s, c.current_ttl_s)
                       and _vec(current.velocity_m_s))
        water = current.velocity_m_s if has_current and current is not None else (0.0, 0.0)
        if has_current and hypot(*water) > c.max_current_m_s:
            return _stop("current_outside_operating_envelope")
        here = tuple(x + (now_s - pose.stamp_s) * v for x, v in zip(pose.xy_m, pose.velocity_m_s))
        # Include pose latency in the geofence prediction, not only peer prediction.
        if not self._inside(tuple(x + look * v for x, v in zip(here, pose.velocity_m_s))):
            return _stop("geofence")
        delta = _sub(assignment.station_m, here)
        distance = hypot(*delta)
        ground_speed = min(c.speed_cap_m_s * (1.0 if has_current else 0.5), c.position_gain_s_inv * distance)
        wanted_ground = tuple(x * ground_speed / distance for x in delta) if distance > 1e-9 else (0.0, 0.0)
        wanted_water = _sub(wanted_ground, water)
        heading = (cos(pose.yaw_rad), sin(pose.yaw_rad))
        demand = hypot(*wanted_water)
        desired_yaw = atan2(wanted_water[1], wanted_water[0]) if demand > 0.03 else pose.yaw_rad
        jet_intent = (assignment.allow_jet is True and has_current and assignment.aim_m is not None
                      and distance <= c.jet_station_radius_m
                      and hypot(*pose.velocity_m_s) <= c.jet_max_ground_speed_m_s)
        nozzle = 0.0
        flow = 0.0
        if jet_intent and assignment.aim_m is not None and (
                x0 <= assignment.aim_m[0] <= x1 and y0 <= assignment.aim_m[1] <= y1):
            aim = _sub(assignment.aim_m, here)
            if c.jet_min_target_range_m <= hypot(*aim) <= c.jet_max_target_range_m:
                aim_yaw = atan2(aim[1], aim[0])
                usable = c.nozzle_limit_rad - c.nozzle_margin_rad
                # Steer toward the current-corrected station-keeping heading without
                # deliberately putting the aim beyond the nozzle cone at equilibrium.
                desired_yaw = aim_yaw + (_clip(_angle(desired_yaw - aim_yaw), -usable, usable)
                                          if demand > 0.03 else 0.0)
                relative_aim = _angle(aim_yaw - pose.yaw_rad)
                if abs(relative_aim) <= usable:
                    nozzle, flow = relative_aim, c.jet_flow_m3_s

        yaw_error = _angle(desired_yaw - pose.yaw_rad)
        # Limit translation while turning; on final approach allow reverse effort
        # to stop residual forward motion instead of requiring a 180-degree turn.
        goal_surge = _dot(wanted_water, heading)
        if abs(yaw_error) >= pi / 2 and not jet_intent:
            goal_surge = 0.0
        measured_surge = _dot(_sub(pose.velocity_m_s, water), heading)
        force = c.surge_gain_n_s_m * (goal_surge - measured_surge)
        force += c.surge_drag_n_s2_m2 * goal_surge * abs(goal_surge)
        moment = c.yaw_gain_nm_rad * yaw_error - c.yaw_damping_nm_s_rad * pose.yaw_rate_rad_s
        if flow:
            jet_reaction = c.water_density_kg_m3 * flow * flow / (pi * c.nozzle_diameter_m**2 / 4)
            force += jet_reaction * cos(nozzle)
            moment += c.nozzle_x_m * jet_reaction * sin(nozzle)

        # Keep a feasible turn differential before allocating any remaining surge.
        differential = _clip(2 * moment / c.thruster_spacing_m,
                             -(c.max_forward_n + c.max_reverse_n), c.max_forward_n + c.max_reverse_n)
        force = _clip(force, -2 * c.max_reverse_n + abs(differential),
                      2 * c.max_forward_n - abs(differential))
        port, starboard = (force - differential) / 2, (force + differential) / 2
        return UsvCommand(port, starboard, nozzle, flow, True, "tracking" if has_current else "current_unavailable")
