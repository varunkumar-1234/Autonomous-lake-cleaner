"""Non-actuating surface basket / circulation-pump control and evidence logic."""

from dataclasses import dataclass
from math import isfinite


def _number(x: object) -> bool:
    return type(x) in (float, int) and isfinite(x)


@dataclass(frozen=True)
class CollectorConfig:
    max_age_s: float = 0.30
    min_flow_m3_s: float = 0.018
    max_flow_m3_s: float = 0.035
    max_reverse_m3_s: float = 0.001
    prime_timeout_s: float = 3.0
    gate_timeout_s: float = 2.0
    bin_limit_kg: float = 4.0
    entry_window_s: float = 2.0
    retention_window_s: float = 5.0
    event_age_s: float = 0.50
    max_item_ids: int = 4096

    def __post_init__(self) -> None:
        values = (self.max_age_s, self.min_flow_m3_s, self.max_flow_m3_s,
                  self.max_reverse_m3_s, self.prime_timeout_s, self.gate_timeout_s,
                  self.bin_limit_kg, self.entry_window_s, self.retention_window_s,
                  self.event_age_s)
        if (not all(_number(v) and v > 0 for v in values)
                or not self.max_reverse_m3_s < self.min_flow_m3_s < self.max_flow_m3_s
                or type(self.max_item_ids) is not int or self.max_item_ids < 1):
            raise ValueError("invalid collector limits")


@dataclass(frozen=True)
class CollectorSensors:
    stamp_s: float
    flow_m3_s: float
    intake_wet: bool
    bin_mass_kg: float
    jammed: bool
    estop: bool
    interlock_ok: bool
    gate_open: bool


@dataclass(frozen=True)
class CollectorEvent:
    stamp_s: float
    item_id: str
    kind: str


@dataclass(frozen=True)
class CollectorOutput:
    stamp_s: float
    pump_on: bool
    gate_open: bool
    ready: bool
    state: str
    fault: str | None
    entries: int
    captures: int


class CollectorController:
    """One station; commands expire unless the hardware supervisor sees fresh updates."""

    def __init__(self, config: CollectorConfig = CollectorConfig()) -> None:
        self.config = config
        self._state = "disarmed"
        self._since_s = 0.0
        self._last_now_s = -1.0
        self._last_sensor_s = -1.0
        self._fault: str | None = None
        self._outer: dict[str, float] = {}
        self._pending: dict[str, float] = {}
        self._entered: set[str] = set()
        self._captured: set[str] = set()
        self._close_since_s: float | None = None

    def _trip(self, reason: str) -> None:
        if self._fault is None:
            self._fault = reason
        self._state = "fault"
        self._outer.clear()
        self._pending.clear()

    def _report(self, now_s: float) -> CollectorOutput:
        return CollectorOutput(now_s, self._state in ("priming", "opening", "ready"),
                               self._state in ("opening", "ready"), self._state == "ready",
                               self._state, self._fault, len(self._entered), len(self._captured))

    def _record(self, now_s: float, event: CollectorEvent | None) -> None:
        c = self.config
        self._outer = {i: t for i, t in self._outer.items() if now_s - t <= c.entry_window_s}
        self._pending = {i: t for i, t in self._pending.items()
                         if now_s - t <= c.retention_window_s}
        if (event is None or not isinstance(event, CollectorEvent)
                or not _number(event.stamp_s) or not self._since_s <= event.stamp_s <= now_s
                or now_s - event.stamp_s > c.event_age_s
                or not isinstance(event.item_id, str) or not 0 < len(event.item_id) <= 128):
            return
        item, t = event.item_id, event.stamp_s
        if event.kind == "outer" and item not in self._entered and item not in self._outer:
            if len(self._entered) + len(self._outer) >= c.max_item_ids:
                self._trip("event_capacity")
            else:
                self._outer[item] = t
        elif event.kind == "inner":
            outer_t = self._outer.get(item)
            if outer_t is not None and 0 < t - outer_t <= c.entry_window_s:
                self._entered.add(item)
                self._pending[item] = t
                del self._outer[item]
            elif outer_t is None:
                # An inner-first passage alone is never a directional entry.
                return
        elif event.kind == "retained":
            entry_t = self._pending.get(item)
            if entry_t is not None and 0 < t - entry_t <= c.retention_window_s:
                self._captured.add(item)
                del self._pending[item]

    def capture_confirmed(self, item_id: str) -> bool:
        """True only after this station records directional entry and physical retention."""
        return item_id in self._captured

    def step(self, now_s: float, sensors: CollectorSensors, *, enable: bool = False,
             reset: bool = False, event: CollectorEvent | None = None) -> CollectorOutput:
        c = self.config
        if not _number(now_s) or now_s < 0 or now_s <= self._last_now_s:
            self._trip("invalid_clock")
            return self._report(max(0.0, self._last_now_s))
        gap_s = now_s - self._last_now_s
        self._last_now_s = now_s
        if self._state in ("priming", "opening", "ready") and gap_s > c.max_age_s:
            self._trip("control_gap")
        if type(enable) is not bool or type(reset) is not bool or not isinstance(sensors, CollectorSensors):
            self._trip("invalid_input")
            return self._report(now_s)
        if (not _number(sensors.stamp_s)
                or not 0 <= sensors.stamp_s <= now_s
                or sensors.stamp_s < self._last_sensor_s
                or now_s - sensors.stamp_s > c.max_age_s
                or not _number(sensors.flow_m3_s)
                or not _number(sensors.bin_mass_kg) or sensors.bin_mass_kg < 0
                or not all(type(bit) is bool for bit in
                           (sensors.intake_wet, sensors.jammed, sensors.estop,
                            sensors.interlock_ok, sensors.gate_open))):
            self._trip("invalid_or_stale_telemetry")
            return self._report(now_s)
        self._last_sensor_s = sensors.stamp_s
        blocked = (("estop", sensors.estop),
                   ("interlock", not sensors.interlock_ok),
                   ("jam", sensors.jammed),
                   ("full", sensors.bin_mass_kg >= c.bin_limit_kg),
                   ("dry_intake", not sensors.intake_wet),
                   ("reverse_flow", sensors.flow_m3_s < -c.max_reverse_m3_s),
                   ("excess_flow", sensors.flow_m3_s > c.max_flow_m3_s))
        unsafe = next((reason for reason, active in blocked if active), None)
        should_monitor = enable or self._state in ("priming", "opening", "ready")
        if sensors.estop or (should_monitor and unsafe):
            self._trip(unsafe or "estop")
        if reset:
            # Do not allow reset while an enable request is asserted. A neutral,
            # closed, fresh and healthy sample is required; reset never starts it.
            if enable:
                self._trip("reset_while_enabled")
            elif not unsafe and not sensors.gate_open and abs(sensors.flow_m3_s) < c.min_flow_m3_s:
                self._fault = None
                self._state = "disarmed"
                self._close_since_s = None
                self._outer.clear()
                self._pending.clear()
            return self._report(now_s)
        if self._fault is not None:
            return self._report(now_s)
        if not enable:
            self._state = "disarmed"
            self._outer.clear()
            self._pending.clear()
            if sensors.gate_open:
                if self._close_since_s is None:
                    self._close_since_s = now_s
                if now_s - self._close_since_s >= c.gate_timeout_s:
                    self._trip("gate_did_not_close")
            else:
                self._close_since_s = None
            return self._report(now_s)
        self._close_since_s = None
        if self._state == "disarmed":
            if sensors.gate_open:
                self._trip("unexpected_gate_open")
                return self._report(now_s)
            self._state, self._since_s = "priming", now_s
            return self._report(now_s)
        if self._state == "priming":
            if sensors.gate_open:
                self._trip("unexpected_gate_open")
            elif now_s - self._since_s >= c.prime_timeout_s:
                self._trip("prime_timeout")
            elif sensors.stamp_s > self._since_s and sensors.flow_m3_s >= c.min_flow_m3_s:
                self._state, self._since_s = "opening", now_s
        elif self._state in ("opening", "ready"):
            if sensors.flow_m3_s < c.min_flow_m3_s:
                self._trip("flow_lost")
            elif self._state == "opening":
                if now_s - self._since_s >= c.gate_timeout_s:
                    self._trip("gate_did_not_open")
                elif sensors.stamp_s > self._since_s and sensors.gate_open:
                    self._state, self._since_s = "ready", now_s
            elif not sensors.gate_open:
                self._trip("gate_feedback_lost")
        if self._state == "ready":
            self._record(now_s, event)
        return self._report(now_s)
