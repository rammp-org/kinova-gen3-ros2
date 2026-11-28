"""Jog setpoints and the deadman stream state machine. No ROS imports.

The clock is injected (float seconds) so the stopping guarantee is unit-testable.
"""

import math
from dataclasses import dataclass
from typing import Literal, Optional

CAPS = {"lin": 0.10, "ang": 0.5, "joint": 0.3}
_EE_AXES = {"x": 0, "y": 1, "z": 2, "roll": 3, "pitch": 4, "yaw": 5}


def rotate(q_xyzw, v3):
    """Rotate v3 by the (normalised) quaternion q, xyzw order."""
    n = math.sqrt(sum(c * c for c in q_xyzw))
    x, y, z, w = (c / n for c in q_xyzw)
    vx, vy, vz = v3
    # t = 2 * (u x v); v' = v + w t + u x t
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def jog_command(target, axis, direction, frac, frame, ee_quat_xyzw) -> Optional[tuple]:
    """Joint rates (7) or arm_mount twist (6), capped. None if the request is invalid."""
    if direction not in (-1, 1):
        return None
    try:
        frac = float(frac)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(frac):
        return None
    frac = min(max(frac, 0.0), 1.0)
    if target == "joint":
        if not isinstance(axis, int) or isinstance(axis, bool) or not 0 <= axis <= 6:
            return None
        out = [0.0] * 7
        out[axis] = direction * frac * CAPS["joint"]
        return tuple(out)
    if target != "ee" or not isinstance(axis, str) or axis not in _EE_AXES:
        return None
    i = _EE_AXES[axis]
    vec = [0.0, 0.0, 0.0]
    vec[i % 3] = direction * frac * CAPS["lin" if i < 3 else "ang"]
    if frame == "tool":
        q = ee_quat_xyzw
        if q is None or len(q) != 4 or not all(math.isfinite(c) for c in q):
            return None
        if math.hypot(*q) < 1e-6:
            return None
        vec = list(rotate(q, vec))
    return tuple(vec + [0.0] * 3) if i < 3 else tuple([0.0] * 3 + vec)


@dataclass
class Step:
    kind: Literal["open", "send", "close", "idle"]
    controller: str = ""
    values: tuple = ()


_CLOSED, _OPENING, _OPEN, _CLOSING = range(4)


class JogStream:
    """Turns ~20 Hz 'held' messages into a 50 Hz stream that always decays to zero."""

    def __init__(self, deadman_s: float, idle_close_s: float):
        self._deadman = deadman_s
        self._idle_close = idle_close_s
        self._state = _CLOSED
        self._latched = False  # needs stop() (a fresh press) before opening again
        self._want = ""  # controller and values of the latest held
        self._values = ()
        self._fresh = False  # False after stop(): the person let go
        self._last = 0.0
        self._open_ctrl = ""  # controller of the open (or opening) stream

    @property
    def active(self) -> bool:
        return self._state != _CLOSED

    @property
    def controller(self) -> str:
        return self._open_ctrl if self.active else ""

    def held(self, controller: str, values: tuple, now: float) -> None:
        if self._latched:
            return
        self._want, self._values, self._last, self._fresh = (
            controller,
            tuple(values),
            now,
            True,
        )

    def stop(self, now: float) -> None:
        self._fresh = False
        self._latched = False

    def opened(self, ok: bool) -> None:
        if self._state != _OPENING:
            return
        if ok:
            self._state = _OPEN
        else:
            self._drop()

    def closed(self) -> None:
        if self._state == _CLOSING:
            self._state = _CLOSED  # our own close: can reopen
        elif self._state != _CLOSED:
            self._drop()  # we did not ask for it

    def closing(self) -> bool:
        """The caller closes the open stream itself (e.g. on release).

        Marks the close as asked, so closed() then does not latch. False if not open.
        """
        if self._state != _OPEN:
            return False
        self._state = _CLOSING
        return True

    def _drop(self) -> None:
        self._state = _CLOSED
        self._latched = True
        self._fresh = False

    def tick(self, now: float) -> Step:
        age = now - self._last
        live = self._fresh and 0.0 <= age < self._deadman
        if self._state == _CLOSED:
            if live and not self._latched:
                self._state = _OPENING
                self._open_ctrl = self._want
                return Step("open", self._want)
            return Step("idle")
        if self._state != _OPEN:
            return Step("idle")
        if live and self._want != self._open_ctrl:
            self._state = _CLOSING
            return Step("close", self._open_ctrl)
        if not live and age >= self._deadman + self._idle_close:
            self._state = _CLOSING
            return Step("close", self._open_ctrl)
        if live:
            return Step("send", self._open_ctrl, self._values)
        n = 7 if self._open_ctrl.startswith("joint") else 6
        return Step("send", self._open_ctrl, (0.0,) * n)
