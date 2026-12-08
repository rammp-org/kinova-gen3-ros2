import json

import pytest

from kinova_gen3_panel.protocol import check, collision_model, parse

VALID = [
    {"t": "jog", "target": "joint", "axis": 0, "dir": 1, "frame": "mount"},
    {"t": "jog", "target": "joint", "axis": 6, "dir": -1, "frame": "tool"},
    {"t": "jog", "target": "ee", "axis": "yaw", "dir": -1, "frame": "tool"},
    {
        "t": "jog",
        "target": "ee",
        "axis": "x",
        "dir": 1,
        "frame": "mount",
        "force": True,
    },
    {"t": "jog_stop"},
    {"t": "jog_speed", "frac": 0.25},
    {"t": "jog_speed", "frac": 1},
    {"t": "mode", "mode": "soft"},
    {"t": "estop"},
    {"t": "estop_release"},
    {"t": "take_control", "force": False},
    {"t": "take_control"},
    {"t": "release"},
    {"t": "takeover"},
    {"t": "speed_scale", "value": 0.5, "force": False},
    {"t": "contact_profile", "profile": "sensitive"},
    {"t": "gripper", "position": 0.0},
    {"t": "clear_faults"},
    {"t": "recover_joint_limits"},
    {"t": "goal", "kind": "preset", "name": "home", "speed": 0.5},
    {"t": "goal", "kind": "joints", "joints": [0, 0.1, 0, 1, 0, 0, 0], "speed": 1},
    {
        "t": "goal",
        "kind": "pose",
        "pose": {"xyz": [0.4, 0, 0.3], "quat_xyzw": [0, 0, 0, 1]},
        "hold": "level",
        "speed": 0.3,
        "force": True,
    },
    {"t": "cancel_goal"},
]


@pytest.mark.parametrize("msg", VALID, ids=lambda m: m["t"])
def test_valid_messages_parse(msg):
    out = parse(json.dumps(msg))
    assert out is not None, check(json.dumps(msg))[1]
    for k, v in msg.items():
        assert out[k] == v
    assert out["force"] is msg.get("force", False)


def test_extra_fields_are_dropped():
    out = parse('{"t":"jog_stop","x":1}')
    assert out == {"t": "jog_stop", "force": False}


def test_goal_defaults_hold_none():
    out = parse('{"t":"goal","kind":"preset","name":"rest","speed":1}')
    assert out["hold"] == "none"


BAD = [
    "not json",
    "",
    "[1, 2]",
    '"jog"',
    "{}",
    '{"t": 3}',
    '{"t": "bogus"}',
    # NaN / Infinity / overflow in a number field
    '{"t":"jog","target":"joint","axis":0,"dir":NaN,"frame":"mount"}',
    '{"t":"jog_speed","frac":NaN}',
    '{"t":"jog_speed","frac":Infinity}',
    '{"t":"jog_speed","frac":1e999}',
    '{"t":"jog_speed","frac":-Infinity}',
    # strings in number fields
    '{"t":"jog_speed","frac":"0.5"}',
    '{"t":"gripper","position":"1"}',
    '{"t":"jog","target":"joint","axis":"0","dir":1,"frame":"mount"}',
    '{"t":"jog","target":"joint","axis":0,"dir":"1","frame":"mount"}',
    # bools are not numbers
    '{"t":"jog","target":"joint","axis":true,"dir":1,"frame":"mount"}',
    '{"t":"jog","target":"joint","axis":0,"dir":true,"frame":"mount"}',
    # out of range
    '{"t":"jog","target":"joint","axis":0,"dir":1e9,"frame":"mount"}',
    '{"t":"jog","target":"joint","axis":0,"dir":0,"frame":"mount"}',
    '{"t":"jog","target":"joint","axis":0,"dir":2,"frame":"mount"}',
    '{"t":"jog","target":"joint","axis":0,"dir":1.0,"frame":"mount"}',
    '{"t":"jog","target":"joint","axis":7,"dir":1,"frame":"mount"}',
    '{"t":"jog","target":"joint","axis":-1,"dir":1,"frame":"mount"}',
    '{"t":"jog","target":"ee","axis":"w","dir":1,"frame":"mount"}',
    '{"t":"jog","target":"ee","axis":0,"dir":1,"frame":"mount"}',
    '{"t":"jog_speed","frac":1.5}',
    '{"t":"jog_speed","frac":-0.1}',
    '{"t":"speed_scale","value":0}',
    '{"t":"speed_scale","value":1.01}',
    '{"t":"gripper","position":2}',
    # bad enums
    '{"t":"jog","target":"joint","axis":0,"dir":1,"frame":"world"}',
    '{"t":"jog","target":"cart","axis":0,"dir":1,"frame":"mount"}',
    '{"t":"mode","mode":"turbo"}',
    '{"t":"contact_profile","profile":"off"}',
    '{"t":"goal","kind":"teleport","speed":1}',
    '{"t":"goal","kind":"pose","pose":{"xyz":[0,0,0],"quat_xyzw":[0,0,0,1]},'
    '"hold":"tight","speed":1}',
    # missing fields
    '{"t":"jog","target":"joint","axis":0,"dir":1}',
    '{"t":"jog","axis":0,"dir":1,"frame":"mount"}',
    '{"t":"jog_speed"}',
    '{"t":"mode"}',
    '{"t":"speed_scale"}',
    '{"t":"contact_profile"}',
    '{"t":"gripper"}',
    '{"t":"goal","kind":"preset","speed":1}',
    '{"t":"goal","kind":"preset","name":"home"}',
    '{"t":"goal","kind":"joints","speed":1}',
    '{"t":"goal","kind":"pose","speed":1}',
    # bad shapes
    '{"t":"goal","kind":"preset","name":"","speed":1}',
    '{"t":"goal","kind":"joints","joints":[0,0,0,0,0,0],"speed":1}',
    '{"t":"goal","kind":"joints","joints":[0,0,0,0,0,0,NaN],"speed":1}',
    '{"t":"goal","kind":"joints","joints":"0,0,0,0,0,0,0","speed":1}',
    '{"t":"goal","kind":"pose","pose":{"xyz":[0,0],"quat_xyzw":[0,0,0,1]},"speed":1}',
    '{"t":"goal","kind":"pose","pose":{"xyz":[0,0,0],"quat_xyzw":[0,0,0,0]},"speed":1}',
    '{"t":"goal","kind":"pose","pose":[0,0,0],"speed":1}',
    '{"t":"goal","kind":"preset","name":"home","speed":0}',
    # force must be a bool
    '{"t":"take_control","force":"yes"}',
    '{"t":"take_control","force":1}',
]


@pytest.mark.parametrize("text", BAD)
def test_invalid_messages_are_none_with_a_reason(text):
    assert parse(text) is None
    out, why = check(text)
    assert out is None and why


def test_huge_number_is_none():
    text = '{"t":"jog_speed","frac":' + "9" * 400 + "}"
    assert parse(text) is None
    assert check(text)[1]


@pytest.mark.parametrize(
    "text",
    [
        '{"t":"estop"}',
        '{"t":"estop","force":"yes"}',
        '{"t":"estop","x":NaN,"force":1}',
        '{"t":"estop","n":' + "9" * 400 + "}",
        # past Python's 4300-digit int limit: json.loads itself raises
        '{"t":"estop","n":' + "9" * 5000 + "}",
        ' { "t" : "estop" , "n":' + "9" * 5000 + "}",
    ],
)
def test_estop_is_maximally_lenient(text):
    assert parse(text) == {"t": "estop", "force": False}


def test_estop_fallback_needs_top_level_t():
    big = "9" * 5000
    assert parse('{"x":{"t":"estop"},"n":' + big + "}") is None
    assert parse('{"t":"estopx","n":' + big + "}") is None


CM = {
    "version": 1,
    "frame": "arm_mount",
    "world_name": "bench",
    "sphere_buffer": 0.005,
    "spheres": [{"link": "arm_link_1", "center": [0, 0, 0.1], "radius": 0.05}],
    "world": [
        {
            "name": "table",
            "layer": "static",
            "type": "cuboid",
            "dims": [1, 0.5, 0.02],
            "pose": [0.5, 0, -0.01, 1, 0, 0, 0],
        }
    ],
}


def test_collision_model_valid():
    m, why = collision_model(json.dumps(CM))
    assert why == "" and m == CM


def test_collision_model_empty_lists():
    m, _ = collision_model(json.dumps({**CM, "spheres": [], "world": []}))
    assert m["spheres"] == [] and m["world"] == []


@pytest.mark.parametrize(
    "text",
    [
        "{not json",
        "[]",
        json.dumps({**CM, "version": 2}),
        json.dumps({**CM, "spheres": "x"}),
        json.dumps({**CM, "spheres": [{"link": "a", "center": [0, 0], "radius": 1}]}),
        json.dumps({**CM, "spheres": [{"link": 3, "center": [0, 0, 0], "radius": 1}]}),
        json.dumps(
            {**CM, "spheres": [{"link": "a", "center": [0, 0, 0], "radius": -1}]}
        ),
        json.dumps({**CM, "world": [{**CM["world"][0], "pose": [0, 0, 0]}]}),
        json.dumps({**CM, "world": [{**CM["world"][0], "dims": [1, "x", 1]}]}),
        json.dumps({**CM, "world": None}),
        json.dumps({**CM, "frame": 7}),
        '{"version":1,"frame":"arm_mount","spheres":[{"link":"a","center":[NaN,0,0],'
        '"radius":1}],"world":[]}',
    ],
)
def test_collision_model_bad_is_none(text):
    m, why = collision_model(text)
    assert m is None and why


def test_collision_model_layer_must_be_a_string():
    bad = {**CM, "world": [{**CM["world"][0], "layer": 3}]}
    assert collision_model(json.dumps(bad))[0] is None
    absent = {
        **CM,
        "world": [{k: v for k, v in CM["world"][0].items() if k != "layer"}],
    }
    assert collision_model(json.dumps(absent))[0]["world"][0]["layer"] == ""


def test_collision_model_size_cap():
    big = {**CM, "world_name": "x" * (512 * 1024)}
    m, why = collision_model(json.dumps(big))
    assert m is None and "too large" in why
