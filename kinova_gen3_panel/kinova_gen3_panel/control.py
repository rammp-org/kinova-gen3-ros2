"""Control handoff state machine for the panel. No ROS imports; injected clock."""

from dataclasses import dataclass
from enum import Enum
from typing import Optional


@dataclass
class Status:
    owned: bool
    owner_id: str
    generation: int
    estopped: bool
    arbitration_enabled: bool


class Decision(Enum):
    PROCEED = "proceed"
    ACQUIRE = "acquire"
    CONFIRM = "confirm"
    # Reserved for a view-only browser; request() currently answers CONFIRM
    # ("Take over?") for those, so nothing returns it yet.
    VIEW_ONLY = "view_only"


class Control:
    def __init__(self, owner_id: str = "arm_panel", idle_release_s: float = 60.0):
        self.owner_id = owner_id
        self.idle_release_s = idle_release_s
        self._status: Optional[Status] = None
        self._token: Optional[bytes] = None
        self._generation = 0
        self._holding = False
        self._controller: Optional[str] = None
        self._last_cmd = 0.0

    @property
    def holding(self) -> bool:
        return self._holding

    @property
    def token(self) -> Optional[bytes]:
        return self._token

    @property
    def controller_client(self) -> Optional[str]:
        return self._controller

    @property
    def generation(self) -> int:
        return self._generation

    def on_status(self, s: Status) -> Optional[str]:
        """Return who took the arm if we just lost it, else None."""
        if self._holding and s.generation < self._generation:
            return None  # stale
        self._status = s
        if not self._holding:
            return None
        if s.generation > self._generation or (
            s.generation == self._generation and not s.owned
        ):
            self.released()
            if s.estopped:
                return "e-stop"
            return s.owner_id if s.owned and s.owner_id else "nobody"
        return None

    def request(self, client_id: str, force: bool, now: float):
        if self._controller not in (None, client_id) and not force:
            return Decision.CONFIRM, "Another browser has control. Take over?"
        if (
            not self._holding
            and not force
            and self._status is not None
            and self._status.owned
        ):
            return (
                Decision.CONFIRM,
                f"{self._status.owner_id} has the arm. Take it? Its arm motion stops.",
            )
        self._controller = client_id
        self._last_cmd = now
        return (Decision.PROCEED if self._holding else Decision.ACQUIRE), ""

    def acquired(self, token: bytes, generation: int) -> None:
        self._token = token
        self._generation = generation
        self._holding = True

    def released(self) -> None:
        self._token = None
        self._holding = False

    def touch(self, now: float) -> None:
        self._last_cmd = now

    def should_idle_release(self, now: float, busy: bool) -> bool:
        return (
            self._holding and not busy and now - self._last_cmd >= self.idle_release_s
        )

    def client_gone(self, client_id: str) -> bool:
        """True when the controlling browser left and the panel must stop and release."""
        if client_id != self._controller:
            return False
        self._controller = None
        return self._holding
