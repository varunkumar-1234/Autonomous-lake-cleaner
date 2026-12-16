"""Recipient-local fail-closed guard for a future hardware-specific adapter."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Permit:
    """Live conditions sampled by the actuator recipient, not a remote peer."""
    operator_enabled: bool = False
    hardware_interlock_ok: bool = False
    emergency_stop: bool = True


class LeaseGuard:
    """One explicit arm per authenticated local session; old packets cannot rearm.

    The adapter must drop its hardware outputs directly when this returns false
    or when its independent watchdog times out. It must not wait for another frame.
    """
    def __init__(self, recipient: str, maximum_ttl_s: float = .25):
        if not recipient or not math.isfinite(maximum_ttl_s) or not 0 < maximum_ttl_s <= 1.0:
            raise ValueError("invalid lease configuration")
        self.recipient = recipient
        self.maximum_ttl_s = maximum_ttl_s
        self.session = None
        self.sequence = -1
        self.expiry = None
        self.last_now = -math.inf
        self.used_sessions = set()

    @staticmethod
    def _ready(permit):
        return (isinstance(permit, Permit) and permit.operator_enabled is True
                and permit.hardware_interlock_ok is True and permit.emergency_stop is False)

    def disarm(self):
        self.session = None
        self.expiry = None

    def arm(self, session: str, now_s: float, permit: Permit) -> bool:
        self.disarm()
        if (not isinstance(session, str) or not session or session in self.used_sessions
                or not math.isfinite(now_s) or now_s < self.last_now or not self._ready(permit)):
            return False
        self.used_sessions.add(session)
        self.session, self.sequence, self.last_now = session, -1, now_s
        return True

    def accept(self, *, recipient: str, session: str, sequence: int,
               issued_s: float, expires_s: float, now_s: float, permit: Permit) -> bool:
        if (not self.session or recipient != self.recipient or session != self.session
                or not self._ready(permit) or type(sequence) is not int or sequence <= self.sequence
                or not all(map(math.isfinite, (issued_s, expires_s, now_s)))
                or not (self.last_now <= now_s and issued_s <= now_s < expires_s)
                or not (0 < expires_s - issued_s <= self.maximum_ttl_s + 1e-9)
                or (self.expiry is not None and now_s >= self.expiry)):
            self.disarm()
            return False
        self.sequence, self.expiry, self.last_now = sequence, expires_s, now_s
        return True

    def active(self, now_s: float, permit: Permit) -> bool:
        if (not self.session or self.expiry is None or not self._ready(permit)
                or not math.isfinite(now_s) or not self.last_now <= now_s < self.expiry):
            self.disarm()
            return False
        self.last_now = now_s
        return True
