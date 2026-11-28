"""Page -> node message validation. No ROS imports.

parse(text) returns a new dict holding only the known fields (plus "force",
default False, on every message), or None. check(text) also says why not.
"""

import json
import math
import re
from typing import Optional, Tuple

from .modes import MODES

_EE_AXES = ("x", "y", "z", "roll", "pitch", "yaw")


class _Bad(Exception):
    pass


def _reject_constant(name):
    raise _Bad(f"{name} is not a number")


def _num(m, k, lo, hi, lo_open=False):
    v = m.get(k)
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise _Bad(f"{k} must be a number")
    v = float(v)
    if not math.isfinite(v) or v > hi or v < lo or (lo_open and v == lo):
        raise _Bad(f"{k} out of range")
    return v


def _int(m, k, values):
    v = m.get(k)
    if isinstance(v, bool) or not isinstance(v, int) or v not in values:
        raise _Bad(f"{k} must be one of {list(values)}")
    return v


def _enum(m, k, values, default=None):
    v = m.get(k, default)
    if not isinstance(v, str) or v not in values:
        raise _Bad(f"{k} must be one of {list(values)}")
    return v


def _vec(v, n, k):
    if not isinstance(v, list) or len(v) != n:
        raise _Bad(f"{k} must be {n} numbers")
    return [_num({k: c}, k, -math.inf, math.inf) for c in v]


def _empty(m):
    return {}


def _jog(m):
    target = _enum(m, "target", ("joint", "ee"))
    axis = (
        _int(m, "axis", range(7)) if target == "joint" else _enum(m, "axis", _EE_AXES)
    )
    return {
        "target": target,
        "axis": axis,
        "dir": _int(m, "dir", (-1, 1)),
        "frame": _enum(m, "frame", ("mount", "tool")),
    }


def _goal(m):
    kind = _enum(m, "kind", ("preset", "joints", "pose"))
    out = {
        "kind": kind,
        "hold": _enum(m, "hold", ("none", "level", "fixed"), "none"),
        "speed": _num(m, "speed", 0.0, 1.0, lo_open=True),
    }
    if kind == "preset":
        name = m.get("name")
        if not isinstance(name, str) or not name:
            raise _Bad("name must be a preset name")
        out["name"] = name
    elif kind == "joints":
        out["joints"] = _vec(m.get("joints"), 7, "joints")
    else:
        p = m.get("pose")
        if not isinstance(p, dict):
            raise _Bad("pose must be {xyz, quat_xyzw}")
        q = _vec(p.get("quat_xyzw"), 4, "quat_xyzw")
        if math.sqrt(sum(c * c for c in q)) < 1e-6:
            raise _Bad("quat_xyzw is zero")
        out["pose"] = {"xyz": _vec(p.get("xyz"), 3, "xyz"), "quat_xyzw": q}
    return out


_FIELDS = {
    "jog": _jog,
    "jog_stop": _empty,
    "jog_speed": lambda m: {"frac": _num(m, "frac", 0.0, 1.0)},
    "mode": lambda m: {"mode": _enum(m, "mode", MODES)},
    "estop": _empty,
    "estop_release": _empty,
    "take_control": _empty,
    "release": _empty,
    "takeover": _empty,
    "speed_scale": lambda m: {"value": _num(m, "value", 0.0, 1.0, lo_open=True)},
    "contact_profile": lambda m: {
        "profile": _enum(m, "profile", ("sensitive", "default", "loose"))
    },
    "gripper": lambda m: {"position": _num(m, "position", 0.0, 1.0)},
    "clear_faults": _empty,
    "recover_joint_limits": _empty,
    "goal": _goal,
    "cancel_goal": _empty,
}

TYPES = tuple(_FIELDS)


# A top-level "t":"estop" as the object's first key, for text json.loads refuses
# (e.g. an int past Python's digit limit).
_ESTOP_TEXT = re.compile(r'^\s*\{\s*"t"\s*:\s*"estop"\s*[,}]')


def _is_estop(text: str) -> bool:
    """An e-stop press is honoured whatever else the message carries."""
    try:
        m = json.loads(text)
    except (ValueError, RecursionError, OverflowError):
        return bool(_ESTOP_TEXT.match(text))
    return isinstance(m, dict) and m.get("t") == "estop"


def check(text: str) -> Tuple[Optional[dict], str]:
    if _is_estop(text):
        return {"t": "estop", "force": False}, ""
    try:
        m = json.loads(text, parse_constant=_reject_constant)
        if not isinstance(m, dict):
            raise _Bad("not a JSON object")
        t = m.get("t")
        if not isinstance(t, str) or t not in _FIELDS:
            raise _Bad(f"unknown message {t!r}")
        force = m.get("force", False)
        if not isinstance(force, bool):
            raise _Bad("force must be true or false")
        out = {"t": t, **_FIELDS[t](m), "force": force}
    except _Bad as e:
        return None, str(e)
    except (ValueError, RecursionError, OverflowError):
        return None, "not JSON"
    return out, ""


def parse(text: str) -> Optional[dict]:
    return check(text)[0]


# ---------------------------------------------------------------- cuRobo -> node


def _str(m, k):
    v = m.get(k)
    if not isinstance(v, str):
        raise _Bad(f"{k} must be a string")
    return v


def _list(m, k):
    v = m.get(k)
    if not isinstance(v, list):
        raise _Bad(f"{k} must be a list")
    return v


def _obj(v, k):
    if not isinstance(v, dict):
        raise _Bad(f"{k} entries must be objects")
    return v


MAX_COLLISION_MODEL = 512 * 1024  # characters


def collision_model(text: str) -> Tuple[Optional[dict], str]:
    """cuRobo's ~/collision_model JSON, checked so the page can draw it, or None."""
    if len(text) > MAX_COLLISION_MODEL:
        return None, f"too large ({len(text)} bytes)"
    try:
        m = json.loads(text, parse_constant=_reject_constant)
        if not isinstance(m, dict):
            raise _Bad("not a JSON object")
        if m.get("version") != 1:
            raise _Bad("version must be 1")
        out = {
            "version": 1,
            "frame": _str(m, "frame"),
            "world_name": m.get("world_name", ""),
            "sphere_buffer": m.get("sphere_buffer", 0.0),
            "spheres": [],
            "world": [],
        }
        if not isinstance(out["world_name"], str):
            raise _Bad("world_name must be a string")
        out["sphere_buffer"] = _num(out, "sphere_buffer", -math.inf, math.inf)
        for s in _list(m, "spheres"):
            s = _obj(s, "spheres")
            out["spheres"].append(
                {
                    "link": _str(s, "link"),
                    "center": _vec(s.get("center"), 3, "center"),
                    "radius": _num(s, "radius", 0.0, math.inf),
                }
            )
        for w in _list(m, "world"):
            w = _obj(w, "world")
            out["world"].append(
                {
                    "name": _str(w, "name"),
                    "layer": _str({"layer": w.get("layer", "")}, "layer"),
                    "type": _str(w, "type"),
                    "dims": _vec(w.get("dims"), 3, "dims"),
                    "pose": _vec(w.get("pose"), 7, "pose"),
                }
            )
    except _Bad as e:
        return None, str(e)
    except (ValueError, RecursionError, OverflowError):
        return None, "not JSON"
    return out, ""
