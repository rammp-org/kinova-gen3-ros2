"""E-stop state machine for the panel. No ROS imports; injected clock.

The node publishes each Out on /estop (source, clear_target="" and
clear_pub_seq=0 filled in there) and feeds every /estop message it receives to
on_message(). pub_seq starts at 1 and is +1 per Out, wrapping at 2**32.
"""

from dataclasses import dataclass
from typing import List, Optional

NOT_ENGAGED = 0
ENGAGED = 1
_MOD = 2**32


@dataclass
class Out:
    state: int
    pub_seq: int
    reason: str


@dataclass
class Seen:
    state: int
    source: str
    pub_seq: int
    clear_target: str
    clear_pub_seq: int


def serial_ge(a: int, b: int) -> bool:
    return ((a - b) % _MOD) < _MOD // 2


class EStop:
    def __init__(
        self,
        source: str = "arm_panel",
        clearer: str = "mib",
        clearer_window_s: float = 1.0,
        tail_s: float = 1.0,
    ):
        self.source = source
        self.clearer = clearer
        self.clearer_window_s = clearer_window_s
        self.tail_s = tail_s
        self._state = "idle"
        self._seq = 1
        self._engaged_seq = 0
        self._clearer_last: Optional[float] = None
        self._tail_start = 0.0

    @property
    def state(self) -> str:
        return self._state

    def clearer_present(self, now: float) -> bool:
        return (
            self._clearer_last is not None
            and now - self._clearer_last <= self.clearer_window_s
        )

    def _out(self, state: int, reason: str) -> Out:
        o = Out(state, self._seq, reason)
        self._seq = (self._seq + 1) % _MOD
        return o

    def _release(self, now: float, reason: str) -> List[Out]:
        self._state = "tail"
        self._tail_start = now
        return [self._out(NOT_ENGAGED, reason)]

    def press(self, now: float) -> List[Out]:
        self._state = "engaged"
        self._engaged_seq = self._seq
        return [self._out(ENGAGED, "panel e-stop pressed")]

    def request_release(self, now: float, arm_estopped: bool) -> List[Out]:
        if self._state == "engaged":
            self._state = "releasing"
            if not self.clearer_present(now):
                return self._release(now, "panel release (no clearer)")
        elif self._state == "idle" and arm_estopped:
            return self._release(now, "panel release of earlier stop")
        return []

    def on_message(self, m: Seen, now: float) -> List[Out]:
        if m.source == self.source:
            return []
        if m.source != self.clearer:
            return []
        self._clearer_last = now
        if (
            self._state == "releasing"
            and m.state == NOT_ENGAGED
            and m.clear_target == self.source
            and serial_ge(m.clear_pub_seq, self._engaged_seq)
        ):
            return self._release(now, "panel release (clear accepted)")
        return []

    def tick(self, now: float) -> List[Out]:
        if self._state == "releasing" and not self.clearer_present(now):
            return self._release(now, "panel release (clearer silent)")
        if self._state == "engaged":
            return [self._out(ENGAGED, "panel e-stop")]
        if self._state == "releasing":
            return [self._out(ENGAGED, "panel e-stop (awaiting clear)")]
        if self._state == "tail":
            if now - self._tail_start >= self.tail_s:
                self._state = "idle"
                return []
            return [self._out(NOT_ENGAGED, "panel released")]
        return []
