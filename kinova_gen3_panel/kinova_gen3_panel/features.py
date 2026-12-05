"""Which panel features the live ROS graph can support. No ROS imports."""

from dataclasses import dataclass


@dataclass
class Graph:
    services: set
    topics_with_publishers: set


def _need(have: set, names, why: str) -> dict:
    ok = all(n in have for n in names)
    return {"ok": ok, "why": "" if ok else why}


def discover(g: Graph) -> dict:
    return {
        "arm": _need(
            g.services,
            ("/open_stream", "/clear_faults"),
            "The arm node isn't running.",
        ),
        "recover_joint_limits": _need(
            g.services,
            ("/recover_joint_limits",),
            "Joint-limit recovery isn't available on this arm node.",
        ),
        "planned_moves": _need(
            g.services,
            (
                "/go_to_preset/_action/send_goal",
                "/rammp_curobo/plan_to_joints/_action/send_goal",
            ),
            "cuRobo isn't running.",
        ),
        "collision_model": _need(
            g.topics_with_publishers,
            ("/rammp_curobo/collision_model",),
            "cuRobo isn't publishing its collision model.",
        ),
    }
