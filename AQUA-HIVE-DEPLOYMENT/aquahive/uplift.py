"""Dual-diffuser air-uplift supervisor; no hardware writes or compressor sizing."""

from dataclasses import dataclass
from enum import StrEnum
import math


def _finite(value: object) -> bool:
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


class UpliftPhase(StrEnum):
    IDLE = "idle"
    LOWER_PREOPEN = "lower_preopen"
    LOWER = "lower"
    UPPER_PREOPEN = "upper_preopen"
    UPPER = "upper"
    DWELL = "dwell"
    COMPLETE = "complete"
    FAULT = "fault"


@dataclass(frozen=True)
class UpliftConfig:
    # Synthetic commissioning envelope, NOT an equipment rating.
    hardware_commissioned: bool = False
    water_density_kg_m3: float = 1000.0
    branch_loss_allowance_pa: float = 3000.0
    max_pressure_pa_gauge: float = 35000.0
    min_flow_m3_s: float = 0.00010
    max_flow_m3_s: float = 0.00060
    max_motor_temp_c: float = 60.0
    lower_pulse_s: float = 2.0
    upper_pulse_s: float = 1.0
    dwell_s: float = 3.0
    valve_timeout_s: float = 0.5
    flow_startup_s: float = 0.4
    telemetry_max_age_s: float = 0.25
    command_lease_s: float = 0.25

    def __post_init__(self):
        positive = (
            self.water_density_kg_m3, self.branch_loss_allowance_pa,
            self.max_pressure_pa_gauge, self.min_flow_m3_s, self.max_flow_m3_s,
            self.lower_pulse_s, self.upper_pulse_s, self.dwell_s,
            self.valve_timeout_s, self.flow_startup_s, self.telemetry_max_age_s,
            self.command_lease_s,
        )
        if (type(self.hardware_commissioned) is not bool
                or any(not _finite(v) or v <= 0 for v in positive)
                or not _finite(self.max_motor_temp_c)
                or self.max_motor_temp_c <= -273.15
                or self.min_flow_m3_s >= self.max_flow_m3_s
                or self.branch_loss_allowance_pa >= self.max_pressure_pa_gauge
                or self.flow_startup_s >= min(self.lower_pulse_s, self.upper_pulse_s)
                or self.valve_timeout_s > self.dwell_s):
            raise ValueError("Invalid uplift commissioning envelope")


@dataclass(frozen=True)
class UpliftTelemetry:
    """Coherent physical sample; timestamp is acquisition, never receipt time."""

    timestamp_s: float
    lower_depth_m: float
    upper_depth_m: float
    pressure_pa_gauge: float
    flow_m3_s: float
    motor_temp_c: float
    interlock_ok: bool
    surface_present: bool
    sensor_ok: bool = True
    lower_valve_open: bool = False
    upper_valve_open: bool = False


@dataclass(frozen=True)
class UpliftRequest:
    armed: bool = False
    estop: bool = False
    operator_reset: bool = False
    start: bool = False
    allow_upper: bool = False


@dataclass(frozen=True)
class UpliftOutput:
    phase: UpliftPhase
    pump_enabled: bool
    lower_valve_open: bool
    upper_valve_open: bool
    fault: bool
    reason: str
    valid_until_s: float


class UpliftController:
    """Tick a single station with telemetry on the same local monotonic clock."""

    _MOVING = frozenset({UpliftPhase.LOWER_PREOPEN, UpliftPhase.LOWER,
                         UpliftPhase.UPPER_PREOPEN, UpliftPhase.UPPER})
    _LOWER = frozenset({UpliftPhase.LOWER_PREOPEN, UpliftPhase.LOWER})
    _UPPER = frozenset({UpliftPhase.UPPER_PREOPEN, UpliftPhase.UPPER})

    def __init__(self, config: UpliftConfig = UpliftConfig()):
        self.config = config
        self.phase = UpliftPhase.IDLE
        self._since = 0.0
        self._last_tick = None
        self._last_telemetry: UpliftTelemetry | None = None
        self._start_low_seen = False
        self._allow_upper = False
        self._flow_proven = False
        self._fault_reason = ""

    def _set(self, phase: UpliftPhase, now_s: float) -> None:
        self.phase, self._since = phase, now_s
        if phase in (UpliftPhase.LOWER, UpliftPhase.UPPER):
            self._flow_proven = False

    def _output(self, t: float, reason: str) -> UpliftOutput:
        lease = t + self.config.command_lease_s if _finite(t) else 0.0
        return UpliftOutput(
            self.phase, self.phase in (UpliftPhase.LOWER, UpliftPhase.UPPER),
            self.phase in self._LOWER, self.phase in self._UPPER,
            self.phase == UpliftPhase.FAULT, reason, lease,
        )

    def _fault(self, t: float, reason: str) -> UpliftOutput:
        if self.phase != UpliftPhase.FAULT:
            self._fault_reason = reason
        self._set(UpliftPhase.FAULT, t)
        self._start_low_seen = False
        return self._output(t, self._fault_reason)

    def required_pressure_pa_gauge(self, depth_m: float) -> float:
        """Still-water head plus the configured branch-loss allowance."""
        if not _finite(depth_m) or depth_m <= 0:
            raise ValueError("Diffuser depth must be finite and positive")
        return self.config.water_density_kg_m3 * 9.80665 * depth_m + self.config.branch_loss_allowance_pa

    def _health(self, t: float, data: UpliftTelemetry) -> str:
        c = self.config
        if not all(type(v) is bool for v in (
            data.sensor_ok, data.interlock_ok, data.surface_present,
            data.lower_valve_open, data.upper_valve_open,
        )):
            return "invalid_telemetry_flags"
        if not data.interlock_ok:
            return "hardware_interlock_open"
        if not data.sensor_ok or not all(_finite(v) for v in (
            data.timestamp_s, data.lower_depth_m, data.upper_depth_m,
            data.pressure_pa_gauge, data.flow_m3_s, data.motor_temp_c,
        )):
            return "invalid_sensor_data"
        if not 0.0 <= t - data.timestamp_s <= c.telemetry_max_age_s:
            return "stale_or_future_telemetry"
        if not 0.0 < data.upper_depth_m < data.lower_depth_m:
            return "invalid_diffuser_depths"
        if not 0.0 <= data.pressure_pa_gauge < c.max_pressure_pa_gauge:
            return "pressure_outside_envelope"
        if not 0.0 <= data.flow_m3_s < c.max_flow_m3_s:
            return "flow_outside_envelope"
        if not -273.15 < data.motor_temp_c < c.max_motor_temp_c:
            return "temperature_outside_envelope"
        return ""

    def step(self, now_s: float, telemetry: UpliftTelemetry, request: UpliftRequest) -> UpliftOutput:
        c = self.config
        d = telemetry
        if not _finite(now_s) or now_s < 0:
            return self._fault(now_s, "invalid_clock")
        if self._last_tick is not None:
            if now_s <= self._last_tick:
                return self._fault(now_s, "non_monotonic_clock")
            if self.phase in self._MOVING and now_s - self._last_tick >= c.command_lease_s:
                self._last_tick = now_s
                return self._fault(now_s, "command_lease_expired")
        self._last_tick = now_s
        if not all(type(v) is bool for v in (
            request.armed, request.estop, request.operator_reset, request.start, request.allow_upper,
        )):
            return self._fault(now_s, "invalid_request_flags")
        if request.estop:
            return self._fault(now_s, "emergency_stop")
        health = self._health(now_s, d)
        if not health and self._last_telemetry is not None:
            previous = self._last_telemetry
            if d.timestamp_s < previous.timestamp_s:
                health = "out_of_order_telemetry"
            elif d.timestamp_s == previous.timestamp_s and d != previous:
                health = "conflicting_telemetry_timestamp"
        if not health:
            self._last_telemetry = d
        if self.phase == UpliftPhase.FAULT:
            if (request.operator_reset and not request.armed and not request.start and not health
                    and not d.lower_valve_open and not d.upper_valve_open):
                self._fault_reason = ""
                self._set(UpliftPhase.IDLE, now_s)
                return self._output(now_s, "operator_reset_disarmed")
            return self._output(now_s, self._fault_reason)
        if not c.hardware_commissioned or not request.armed:
            self._start_low_seen = False
            self._set(UpliftPhase.IDLE, now_s)
            return self._output(now_s, "not_commissioned" if not c.hardware_commissioned else "disarmed")
        if health:
            return self._fault(now_s, health)

        if self.phase == UpliftPhase.COMPLETE:
            if request.start:
                return self._output(now_s, "release_start_before_next_cycle")
            self._set(UpliftPhase.IDLE, now_s)
        if self.phase == UpliftPhase.IDLE:
            if not request.start:
                self._start_low_seen = True
                return self._output(now_s, "waiting_for_start")
            if not self._start_low_seen:
                return self._output(now_s, "release_start_to_enable")
            self._start_low_seen = False
            self._allow_upper = request.allow_upper
            if d.lower_valve_open or d.upper_valve_open:
                return self._fault(now_s, "unexpected_open_valve_at_start")
            if self.required_pressure_pa_gauge(d.lower_depth_m) >= c.max_pressure_pa_gauge:
                return self._fault(now_s, "lower_head_exceeds_pressure_limit")
            self._set(UpliftPhase.LOWER_PREOPEN, now_s)
            return self._output(now_s, "command_lower_valve_before_pump")
        if self.phase == UpliftPhase.DWELL:
            if now_s - self._since >= c.valve_timeout_s:
                if d.lower_valve_open or d.upper_valve_open:
                    return self._fault(now_s, "valve_failed_to_close")
                if d.timestamp_s <= self._since:
                    return self._fault(now_s, "valve_closure_not_confirmed_after_command")
            if now_s - self._since >= c.dwell_s:
                self._set(UpliftPhase.COMPLETE, now_s)
            return self._output(now_s, "surface_present" if d.surface_present else "surface_not_confirmed")

        lower = self.phase in self._LOWER
        if not lower and not request.allow_upper:
            self._set(UpliftPhase.DWELL, now_s)
            return self._output(now_s, "upper_permission_removed")
        required = self.required_pressure_pa_gauge(d.lower_depth_m if lower else d.upper_depth_m)
        if required >= c.max_pressure_pa_gauge:
            return self._fault(now_s, "hydrostatic_head_exceeds_pressure_limit")
        selected_open, other_open = ((d.lower_valve_open, d.upper_valve_open) if lower
                                     else (d.upper_valve_open, d.lower_valve_open))
        elapsed = now_s - self._since
        if self.phase in (UpliftPhase.LOWER_PREOPEN, UpliftPhase.UPPER_PREOPEN):
            if elapsed >= c.valve_timeout_s:
                return self._fault(now_s, "valve_feedback_timeout")
            # A recent sample can still predate this valve request.
            if d.timestamp_s > self._since and selected_open and not other_open:
                self._set(UpliftPhase.LOWER if lower else UpliftPhase.UPPER, now_s)
                return self._output(now_s, "selected_valve_proven_open")
            return self._output(now_s, "waiting_for_valve_feedback")
        if not selected_open or other_open:
            return self._fault(now_s, "valve_position_lost")
        # Residual pressure/flow seen before pump enable cannot prove startup.
        in_band = (d.timestamp_s > self._since and d.pressure_pa_gauge >= required
                   and d.flow_m3_s >= c.min_flow_m3_s)
        if in_band:
            self._flow_proven = True
        elif self._flow_proven or elapsed >= c.flow_startup_s:
            return self._fault(now_s, "required_pressure_or_flow_not_proven")
        if elapsed >= (c.lower_pulse_s if lower else c.upper_pulse_s):
            if lower and self._allow_upper and request.allow_upper and d.surface_present:
                self._set(UpliftPhase.UPPER_PREOPEN, now_s)
                return self._output(now_s, "pump_off_switch_to_upper_valve")
            self._set(UpliftPhase.DWELL, now_s)
            return self._output(now_s, "pump_off_observe_surface_dwell")
        return self._output(now_s, "pulsing_lower" if lower else "pulsing_upper")
