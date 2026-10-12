import json
import os
import shutil
import subprocess
import sys
import pytest
from conftest import ROOT, ARM, BROKEN
import mcp_server
from mcp_server import Session, handle


@pytest.fixture
def robot_dir(tmp_path):
    shutil.copy(ARM, tmp_path / "arm.urdf")
    shutil.copytree(os.path.join(ROOT, "sample_robot", "meshes"), tmp_path / "meshes")
    return tmp_path


@pytest.fixture
def s(robot_dir):
    return Session(str(robot_dir / "arm.urdf"))


def call(s, tool, /, **args):
    r = handle(s, {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": tool, "arguments": args}})
    text = r["result"]["content"][0]["text"]
    assert not r["result"]["isError"], text
    return json.loads(text) if text.startswith(("{", "[")) else text


def call_err(s, tool, /, **args):
    r = handle(s, {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": tool, "arguments": args}})
    assert r["result"]["isError"], r
    return r["result"]["content"][0]["text"]


def test_handshake_and_list(s):
    r = handle(s, {"jsonrpc": "2.0", "id": 0, "method": "initialize",
                   "params": {"protocolVersion": "2025-11-25", "capabilities": {}, "clientInfo": {"name": "t", "version": "1"}}})
    assert r["result"]["protocolVersion"] == "2025-11-25"
    r = handle(s, {"jsonrpc": "2.0", "id": 0, "method": "initialize", "params": {"protocolVersion": "1999-01-01"}})
    assert r["result"]["protocolVersion"] == mcp_server.PROTOCOL_VERSIONS[0]
    assert handle(s, {"jsonrpc": "2.0", "method": "notifications/initialized"}) is None
    tools = handle(s, {"jsonrpc": "2.0", "id": 2, "method": "tools/list"})["result"]["tools"]
    assert {t["name"] for t in tools} >= {"get_robot", "set_joint", "undo", "redo", "validate", "export"}
    assert all(t["inputSchema"]["type"] == "object" for t in tools)
    assert handle(s, {"jsonrpc": "2.0", "id": 3, "method": "nope"})["error"]["code"] == -32601
    assert handle(s, {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "nope"}})["error"]["code"] == -32602


def test_edit_undo_redo(s):
    call(s, "set_joint", name="shoulder", lower=-1.0, axis=[0, 0, 2])
    j = call(s, "get_joint", name="shoulder")
    assert j["lower"] == -1.0 and j["axis"] == [0.0, 0.0, 1.0]
    call(s, "add_link", name="gripper")
    call(s, "add_joint", name="grip", type="revolute", parent="tool", child="gripper",
         origin_xyz=[0.03, 0, 0], axis=[1, 0, 0], lower=0, upper=0.5)
    assert call(s, "validate")["valid"]
    assert call(s, "get_robot")["can_undo"] == 3
    call(s, "undo"), call(s, "undo")
    assert "gripper" not in call(s, "get_robot")["links"]
    call(s, "redo")
    assert "gripper" in call(s, "get_robot")["links"]
    call(s, "undo"), call(s, "undo")
    assert call(s, "get_joint", name="shoulder")["lower"] == -1.57
    assert call_err(s, "undo") == "nothing to undo"
    call(s, "redo")
    call(s, "rename_link", old="tool", new="tool2")  # a new edit clears redo
    assert call_err(s, "redo") == "nothing to redo"


@pytest.mark.parametrize("tool, args, msg", [
    ("set_joint", {"name": "shoulder", "lower": 5.0}, "lower limit"),
    ("set_joint", {"name": "shoulder", "axis": [0, 0, 0]}, "non-zero"),
    ("set_joint", {"name": "shoulder", "axis": [0, 1]}, "3 finite numbers"),
    ("set_joint", {"name": "shoulder", "lower": "low"}, "finite number"),
    ("set_joint", {"name": "shoulder", "lower": True}, "finite number"),
    ("set_joint", {"name": "shoulder", "lower": float("nan")}, "finite number"),
    ("set_joint", {"name": "shoulder", "type": "ball"}, "one of"),
    ("set_joint", {"name": "shoulder", "bogus": 1}, "unknown argument"),
    ("set_joint", {"name": "nope"}, "no joint named"),
    ("set_joint", {"name": "shoulder", "child": "base_link"}, "cycle"),  # base would get a parent -> loop
    ("set_joint", {"name": "extend", "child": "tool"}, "parent joints"),
    ("set_joint", {"name": "shoulder", "parent": "ghost"}, "no link named"),
    ("set_link", {"name": "tool", "mass": 0}, "mass must be > 0"),
    ("set_link", {"name": "tool", "izz": 1.0}, "triangle"),
    ("set_link", {"name": "tool", "mesh": "/etc/passwd"}, "outside the robot folder"),
    ("set_link", {"name": "tool", "mesh": "../x.stl"}, "outside the robot folder"),
    ("set_link", {"name": "tool", "mesh": "arm.urdf"}, "not an existing .stl"),
    ("set_link", {"name": "tool", "mesh_scale": [0, 1, 1]}, "non-zero"),
    ("add_link", {"name": "bad name"}, "must match"),
    ("add_link", {"name": 'x"><evil'}, "must match"),
    ("add_link", {"name": "tool"}, "already exists"),
    ("add_joint", {"name": "j", "type": "fixed", "parent": "tool", "child": "turret"}, "already has a parent"),
    ("add_joint", {"name": "j", "type": "fixed", "parent": "tool"}, "missing required"),
    ("rename_joint", {"old": "shoulder", "new": "extend"}, "already exists"),
    ("rename_link", {"old": "ghost", "new": "x"}, "not found"),
    ("save", {"path": "/tmp/evil.urdf"}, "outside the robot folder"),
    ("export", {"format": "urdf", "path": "../../out.urdf"}, "outside the robot folder"),
    ("export", {"format": "sdf", "path": "x"}, "one of"),
])
def test_bad_input_rejected_and_model_unchanged(s, tool, args, msg):
    before = s.model.to_urdf_string()
    assert msg in call_err(s, tool, **args)
    assert s.model.to_urdf_string() == before and not s.undo_stack


def test_cycle_rejected(s):
    # base_link -> turret -> upper_arm; make turret a child of upper_arm instead (loop)
    assert "cycle" in call_err(s, "set_joint", name="turret_yaw", parent="upper_arm")


def test_symlink_escape_rejected(s, robot_dir, tmp_path_factory):
    outside = tmp_path_factory.mktemp("outside")
    os.symlink(outside, robot_dir / "link_out")
    assert "outside" in call_err(s, "export", format="urdf", path="link_out/x.urdf")


def test_broken_robot_can_be_edited_but_not_exported(tmp_path):
    shutil.copy(BROKEN, tmp_path / "b.urdf")
    s = Session(str(tmp_path / "b.urdf"))
    call(s, "rename_joint", old="Revolute-4__dup1", new="foot_1")  # editing an invalid robot is allowed
    assert "invalid" in call_err(s, "export", format="urdf", path="out.urdf")
    assert "Cannot export to Webots" in call_err(s, "export", format="webots", path="wb")


def test_build_from_scratch_and_save(tmp_path):
    s = Session(str(tmp_path / "new.urdf"))
    call(s, "add_link", name="base")
    call(s, "add_link", name="arm")  # 2 roots mid-build is allowed
    call(s, "add_joint", name="j1", type="continuous", parent="base", child="arm", axis=[0, 0, 1])
    call(s, "set_link", name="arm", mass=1.0, ixx=0.01, iyy=0.01, izz=0.01)
    assert call(s, "validate")["valid"]
    call(s, "save")
    assert (tmp_path / "new.urdf").is_file()


def test_exports(s, robot_dir):
    call(s, "set_joint", name="shoulder", upper=1.0)
    for fmt, path in (("urdf", "out/a.urdf"), ("xacro", "out/a.urdf.xacro"), ("webots", "wb")):
        call(s, "export", format=fmt, path=path)
    assert (robot_dir / "out" / "a.urdf").is_file() and (robot_dir / "out" / "meshes" / "arm_tool.stl").is_file()
    assert (robot_dir / "out" / "a.urdf.xacro").is_file()
    assert (robot_dir / "wb" / "Arm_demo.proto").is_file()
    assert 'upper="1.0"' in (robot_dir / "out" / "a.urdf").read_text()


def test_stdio_subprocess(robot_dir):
    """End to end through `app.py --mcp`: framing, stdout clean even while urdf2webots prints."""
    msgs = [
        {"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "t", "version": "1"}}},
        {"jsonrpc": "2.0", "method": "notifications/initialized"},
        {"jsonrpc": "2.0", "id": 2, "method": "tools/call", "params": {"name": "export", "arguments": {"format": "webots", "path": "wb"}}},
        {"jsonrpc": "2.0", "id": 3, "method": "tools/call", "params": {"name": "set_joint", "arguments": {"name": "shoulder", "upper": 1.2}}},
        {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "save", "arguments": {}}},
    ]
    stdin = "\n".join(json.dumps(m) for m in msgs) + "\nnot json\n"
    p = subprocess.run([sys.executable, os.path.join(ROOT, "app.py"), "--mcp", str(robot_dir / "arm.urdf")],
                       input=stdin, capture_output=True, text=True, timeout=60, env={**os.environ, "QT_QPA_PLATFORM": "offscreen"})
    replies = [json.loads(l) for l in p.stdout.splitlines()]  # every stdout line must be JSON
    assert [r.get("id") for r in replies] == [1, 2, 3, 4, None]
    assert not any(r.get("result", {}).get("isError") for r in replies[:4]), replies
    assert replies[4]["error"]["code"] == -32700
    assert 'upper="1.2"' in (robot_dir / "arm.urdf").read_text()
