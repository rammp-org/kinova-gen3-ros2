from kinova_gen3_panel.features import Graph, discover

ARM = {"/open_stream", "/clear_faults"}
RJL = {"/recover_joint_limits"}
PLAN = {
    "/go_to_preset/_action/send_goal",
    "/rammp_curobo/plan_to_joints/_action/send_goal",
}
COL = {"/rammp_curobo/collision_model"}


def test_all_present():
    f = discover(Graph(ARM | RJL | PLAN, COL))
    assert all(v == {"ok": True, "why": ""} for v in f.values())
    assert set(f) == {"arm", "recover_joint_limits", "planned_moves", "collision_model"}


def test_empty_graph_reasons():
    f = discover(Graph(set(), set()))
    assert f["arm"] == {"ok": False, "why": "The arm node isn't running."}
    assert f["recover_joint_limits"] == {
        "ok": False,
        "why": "Joint-limit recovery isn't available on this arm node.",
    }
    assert f["planned_moves"] == {"ok": False, "why": "cuRobo isn't running."}
    assert f["collision_model"] == {
        "ok": False,
        "why": "cuRobo isn't publishing its collision model.",
    }


def test_each_feature_independent():
    assert discover(Graph(ARM, set()))["arm"]["ok"]
    assert not discover(Graph({"/open_stream"}, set()))["arm"]["ok"]
    assert not discover(Graph({"/go_to_preset/_action/send_goal"}, set()))[
        "planned_moves"
    ]["ok"]
    assert discover(Graph(PLAN, set()))["planned_moves"]["ok"]
    assert discover(Graph(set(), COL))["collision_model"]["ok"]
    assert discover(Graph(RJL, set()))["recover_joint_limits"]["ok"]
