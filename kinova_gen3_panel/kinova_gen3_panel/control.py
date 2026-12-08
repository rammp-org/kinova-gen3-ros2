"""Control handoff state machine for the panel. No ROS imports; injected clock."""

from dataclasses import dataclass, replace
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
        self._max_gen = 0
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
        if s.generation < self._max_gen:
            return None  # stale
        self._max_gen = s.generation
        self._status = s
        if not self._holding:
            return None
        if s.generation > self._generation or (
            s.generation == self._generation and not s.owned
        ):
            self._holding = False
            self._token = None
            self._controller = None
            if s.estopped:
                return "e-stop"
            return s.owner_id if s.owned and s.owner_id else "nobody"
        return None

    def request(self, client_id: str, force: bool, now: float):
        """Return (Decision, confirm_text, previous_controller).

        Without force, every applicable reason is joined into one CONFIRM; with
        force all are accepted. previous_controller is the browser we switched
        away from (the caller must stop its motion), else None.
        """
        browser = self._controller not in (None, client_id)
        owner = not self._holding and self._status is not None and self._status.owned
        if not force and (browser or owner):
            take = (
                f"{self._status.owner_id} has the arm. Take it? Its arm motion stops."
                if owner
                else ""
            )
            if not owner:
                return Decision.CONFIRM, "Another browser has control. Take over?", None
            text = f"Another browser has control. {take}" if browser else take
            return Decision.CONFIRM, text, None
        previous = self._controller if browser else None
        self._controller = client_id
        self._last_cmd = now
        return (Decision.PROCEED if self._holding else Decision.ACQUIRE), "", previous

    def acquired(self, token: bytes, generation: int) -> None:
        self._token = token
        self._generation = generation
        self._max_gen = max(self._max_gen, generation)
        self._holding = True

    def released(self) -> None:
        """We no longer hold the arm (after Release, idle release or disconnect)."""
        self._token = None
        self._holding = False
        self._controller = None
        if self._status is not None:
            self._status = replace(self._status, owned=False, owner_id="")

    def reset(self) -> Optional[str]:
        """The arm node went away: its generation counter restarts with it.

        Forget the highest generation, the token, holding and the controlling
        browser. Returns
        "arm node restarted" if we were holding (the caller stops motion), else None.
        """
        was = self._holding
        self._max_gen = 0
        self._generation = 0
        self._token = None
        self._holding = False
        self._controller = None  # also a browser waiting on an acquire
        return "arm node restarted" if was else None

    def touch(self, now: float) -> None:
        self._last_cmd = now

    def should_idle_release(self, now: float, busy: bool) -> bool:
        """True: the caller stops motion, releases the arm, then calls released()."""
        return (
            self._holding and not busy and now - self._last_cmd >= self.idle_release_s
        )

    def client_gone(self, client_id: str) -> bool:
        """True when the controlling browser left: the caller stops motion, releases, then calls released()."""
        if client_id != self._controller:
            return False
        self._controller = None
        return self._holding
