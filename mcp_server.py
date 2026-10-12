"""MCP server (stdio, JSON-RPC 2.0) letting an AI agent read, edit, validate and export a robot.

Run:  urdf_studio --mcp path/to/robot.urdf     (file is created on `save` if it doesn't exist)

Local only: speaks over stdin/stdout, opens no sockets. Every edit runs on a copy of the model and
is committed only if its arguments pass the schema and it adds no new validation errors, so a
rejected call never changes anything. Committed edits can be undone/redone. All file paths must
resolve inside the robot file's folder.
"""
from __future__ import annotations
import copy
import dataclasses
import json
import math
import os
import re
import sys

from urdf_model import RobotModel, Link, Joint, __version__
from validate import validate, JOINT_TYPES
from geometry_utils import normalize

PROTOCOL_VERSIONS = ("2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05")  # newest first
UNDO_LIMIT = 100
NEW_NAME = r"[A-Za-z0-9_.-]{1,64}"


class ToolError(Exception):
    pass


# ---------------------------------------------------------------- schemas
S = {"type": "string"}
N = {"type": "number"}
V3 = {"type": "array", "items": N, "minItems": 3, "maxItems": 3}
NAME_NEW = {"type": "string", "pattern": NEW_NAME}
PATH = {"type": "string", "description": "path inside the robot file's folder (relative or absolute)"}
JOINT_FIELDS = {"type": {"type": "string", "enum": list(JOINT_TYPES)}, "parent": S, "child": S,
                "origin_xyz": V3, "origin_rpy": V3, "axis": V3,
                "lower": N, "upper": N, "effort": N, "velocity": N}
LINK_FIELDS = {"visual_xyz": V3, "visual_rpy": V3, "mass": N, "inertial_xyz": V3, "inertial_rpy": V3,
               "ixx": N, "iyy": N, "izz": N, "ixy": N, "ixz": N, "iyz": N,
               "mesh": {**PATH, "description": "STL file inside the robot folder"}, "mesh_scale": V3}


def obj(props, required=()):
    return {"type": "object", "properties": props, "required": list(required), "additionalProperties": False}


def check_args(args, schema):
    if not isinstance(args, dict):
        raise ToolError("arguments must be an object")
    for k in schema["required"]:
        if k not in args:
            raise ToolError(f"missing required argument '{k}'")
    for k, v in args.items():
        s = schema["properties"].get(k)
        if s is None:
            raise ToolError(f"unknown argument '{k}'")
        if s["type"] == "array":
            ok = isinstance(v, list) and len(v) == 3 and all(_is_num(x) for x in v)
        elif s["type"] == "number":
            ok = _is_num(v)
        else:
            ok = isinstance(v, str)
        if not ok:
            raise ToolError(f"'{k}' must be {'3 finite numbers' if s['type'] == 'array' else 'a finite number' if s['type'] == 'number' else 'a string'}")
        if "enum" in s and v not in s["enum"]:
            raise ToolError(f"'{k}' must be one of {s['enum']}")
        if "pattern" in s and not re.fullmatch(s["pattern"], v):
            raise ToolError(f"'{k}' must match {s['pattern']}")


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


# ---------------------------------------------------------------- session
class Session:
    def __init__(self, path: str):
        self.path = os.path.abspath(path)
        self.root = os.path.realpath(os.path.dirname(self.path))
        if os.path.exists(self.path):
            self.model = RobotModel.from_urdf_file(self.path)
        else:
            self.model = RobotModel(os.path.splitext(os.path.basename(self.path))[0])
        self.undo_stack: list[RobotModel] = []
        self.redo_stack: list[RobotModel] = []

    def inside(self, p: str) -> str:
        full = os.path.realpath(os.path.join(self.root, p))
        if full != self.root and not full.startswith(self.root + os.sep):
            raise ToolError(f"path '{p}' is outside the robot folder {self.root}")
        return full

    def edit(self, fn, args):
        """Apply fn to a copy; commit only if it adds no new errors (a missing single root is allowed mid-build)."""
        before = {e for e in validate(self.model)[0] if "exactly one root" not in e}
        m = copy.deepcopy(self.model)
        try:
            result = fn(self, m, args)
        except (KeyError, ValueError) as e:
            raise ToolError(str(e).strip("'\"")) from None
        new = [e for e in validate(m)[0] if "exactly one root" not in e and e not in before]
        if new:
            raise ToolError("rejected, the edit would make the robot invalid:\n" + "\n".join(new))
        self.undo_stack.append(self.model)
        del self.undo_stack[:-UNDO_LIMIT]
        self.redo_stack.clear()
        self.model = m
        return result or "ok"


def _link(m, name):
    if name not in m.links:
        raise ToolError(f"no link named '{name}'")
    return m.links[name]


def _joint(m, name):
    if name not in m.joints:
        raise ToolError(f"no joint named '{name}'")
    return m.joints[name]


def _apply_joint(m, j, a):
    for k in ("parent", "child"):
        if k in a:
            _link(m, a[k])
            setattr(j, k, a[k])
    if "type" in a:
        j.joint_type = a["type"]
    for k in ("origin_xyz", "origin_rpy"):
        if k in a:
            setattr(j, k, tuple(float(x) for x in a[k]))
    if "axis" in a:
        if math.hypot(*a["axis"]) < 1e-9:
            raise ToolError("axis must be non-zero")
        j.axis = tuple(normalize(a["axis"]).tolist())
    for k in ("lower", "upper", "effort", "velocity"):
        if k in a:
            setattr(j, k, float(a[k]))


# ---------------------------------------------------------------- tools (read)
def t_get_robot(s, a):
    m = s.model
    return {"name": m.name, "file": s.path, "roots": m.roots(), "links": sorted(m.links),
            "joints": [{"name": n, "type": j.joint_type, "parent": j.parent, "child": j.child} for n, j in m.joints.items()],
            "can_undo": len(s.undo_stack), "can_redo": len(s.redo_stack)}


def t_get_link(s, a):
    return dataclasses.asdict(_link(s.model, a["name"]))


def t_get_joint(s, a):
    d = dataclasses.asdict(_joint(s.model, a["name"]))
    d.pop("test_angle")  # editor-only preview value
    return d


def t_validate(s, a):
    e, w = validate(s.model)
    return {"valid": not e, "errors": e, "warnings": w}


# ---------------------------------------------------------------- tools (edit)
def e_set_link(s, m, a):
    link = _link(m, a["name"])
    it = link.inertial
    for k in ("visual_xyz", "visual_rpy"):
        if k in a:
            setattr(link, k, tuple(float(x) for x in a[k]))
    for src, dst in (("inertial_xyz", "origin_xyz"), ("inertial_rpy", "origin_rpy")):
        if src in a:
            setattr(it, dst, tuple(float(x) for x in a[src]))
    inertia_keys = ("mass", "ixx", "iyy", "izz", "ixy", "ixz", "iyz")
    for k in inertia_keys:
        if k in a:
            setattr(it, k, float(a[k]))
    if any(k in a for k in inertia_keys):
        it.is_placeholder = link.is_placeholder = False
    if "mesh" in a:
        p = s.inside(a["mesh"])
        if not (p.lower().endswith(".stl") and os.path.isfile(p)):
            raise ToolError(f"mesh '{a['mesh']}' is not an existing .stl file")
        link.geom.resolved_path = p
        link.geom.mesh_filename = f"meshes/{os.path.basename(p)}"
    if "mesh_scale" in a:
        if any(x == 0 for x in a["mesh_scale"]):
            raise ToolError("mesh_scale components must be non-zero")
        link.geom.scale = tuple(float(x) for x in a["mesh_scale"])


def e_set_joint(s, m, a):
    j = _joint(m, a["name"])
    _apply_joint(m, j, {k: v for k, v in a.items() if k != "name"})


def e_add_link(s, m, a):
    m.add_link(a["name"])


def e_add_joint(s, m, a):
    j = m.add_joint(a["name"], a["type"], _link(m, a["parent"]).name, _link(m, a["child"]).name)
    _apply_joint(m, j, {k: v for k, v in a.items() if k not in ("name", "type", "parent", "child")})


def e_remove_link(s, m, a):
    _link(m, a["name"])
    gone = [n for n, j in m.joints.items() if a["name"] in (j.parent, j.child)]
    m.remove_link(a["name"])
    return {"removed_joints": gone}


def e_remove_joint(s, m, a):
    _joint(m, a["name"])
    m.remove_joint(a["name"])


def e_rename_link(s, m, a):
    m.rename_link(a["old"], a["new"])


def e_rename_joint(s, m, a):
    _joint(m, a["old"])
    m.rename_joint(a["old"], a["new"])


def e_set_robot_name(s, m, a):
    m.name = a["name"]


# ---------------------------------------------------------------- tools (history / files)
def t_undo(s, a):
    if not s.undo_stack:
        raise ToolError("nothing to undo")
    s.redo_stack.append(s.model)
    s.model = s.undo_stack.pop()
    return "ok"


def t_redo(s, a):
    if not s.redo_stack:
        raise ToolError("nothing to redo")
    s.undo_stack.append(s.model)
    s.model = s.redo_stack.pop()
    return "ok"


def t_save(s, a):
    path = s.inside(a.get("path", s.path))
    s.model.save(path, copy_meshes=True)
    return {"saved": path}


def t_export(s, a):
    path = s.inside(a["path"])
    fmt = a["format"]
    if fmt == "webots":
        from export_webots import export_webots
        proto, warnings = export_webots(s.model, path)
        return {"proto": proto, "warnings": warnings}
    e, w = validate(s.model)
    if e:
        raise ToolError("robot is invalid, fix these first:\n" + "\n".join(e))
    # export writes a copy so the session's mesh paths aren't rewritten by save()
    m = copy.deepcopy(s.model)
    if fmt == "xacro":
        from export_xacro import export_xacro
        export_xacro(m, path)
    else:
        m.save(path, copy_meshes=True)
    return {"written": path, "warnings": w}


EDIT = "Rejected (model unchanged) if arguments are invalid or the edit would add a validation error."
TOOLS = {
    "get_robot": ("Summary: robot name, links, joints (name/type/parent/child), roots, undo/redo depth.", obj({}), t_get_robot),
    "get_link": ("All fields of one link: visual origin, mesh, inertial.", obj({"name": S}, ["name"]), t_get_link),
    "get_joint": ("All fields of one joint: type, parent, child, origin, axis, limits.", obj({"name": S}, ["name"]), t_get_joint),
    "validate": ("Check the robot is a valid URDF tree. Returns errors (block export) and warnings.", obj({}), t_validate),
    "set_link": ("Change fields of a link. Units: metres, radians, kg, kg*m^2. " + EDIT,
                 obj({"name": S, **LINK_FIELDS}, ["name"]), e_set_link),
    "set_joint": ("Change fields of a joint. Units: metres, radians; axis is normalized. " + EDIT,
                  obj({"name": S, **JOINT_FIELDS}, ["name"]), e_set_joint),
    "add_link": ("Add an empty link (placeholder inertia, no mesh). " + EDIT, obj({"name": NAME_NEW}, ["name"]), e_add_link),
    "add_joint": ("Connect two existing links with a new joint. " + EDIT,
                  obj({"name": NAME_NEW, **JOINT_FIELDS}, ["name", "type", "parent", "child"]), e_add_joint),
    "remove_link": ("Remove a link and every joint touching it. " + EDIT, obj({"name": S}, ["name"]), e_remove_link),
    "remove_joint": ("Remove a joint. " + EDIT, obj({"name": S}, ["name"]), e_remove_joint),
    "rename_link": ("Rename a link (joints referencing it are updated). " + EDIT, obj({"old": S, "new": NAME_NEW}, ["old", "new"]), e_rename_link),
    "rename_joint": ("Rename a joint. " + EDIT, obj({"old": S, "new": NAME_NEW}, ["old", "new"]), e_rename_joint),
    "set_robot_name": ("Rename the robot. " + EDIT, obj({"name": NAME_NEW}, ["name"]), e_set_robot_name),
    "undo": ("Undo the last edit.", obj({}), t_undo),
    "redo": ("Redo the last undone edit.", obj({}), t_redo),
    "save": ("Write the URDF (default: the opened file) and copy meshes to meshes/ next to it.", obj({"path": PATH}), t_save),
    "export": ("Export a copy. urdf/xacro: path is the output file; webots: path is an output folder (PROTO + meshes). Fails if the robot is invalid.",
               obj({"format": {"type": "string", "enum": ["urdf", "xacro", "webots"]}, "path": PATH}, ["format", "path"]), t_export),
}


def call_tool(s: Session, name: str, args) -> dict:
    desc, schema, fn = TOOLS[name]
    try:
        check_args(args if args is not None else {}, schema)
        args = args or {}
        result = s.edit(fn, args) if fn.__name__.startswith("e_") else fn(s, args)
        text, is_error = (result if isinstance(result, str) else json.dumps(result, indent=1)), False
    except ToolError as e:
        text, is_error = str(e), True
    except ValueError as e:  # exporters report invalid robots as ValueError
        text, is_error = str(e), True
    return {"content": [{"type": "text", "text": text}], "isError": is_error}


# ---------------------------------------------------------------- JSON-RPC over stdio
def handle(s: Session, msg) -> dict | None:
    if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0" or not isinstance(msg.get("method"), str):
        return {"jsonrpc": "2.0", "id": msg.get("id") if isinstance(msg, dict) else None,
                "error": {"code": -32600, "message": "Invalid Request"}}
    method, params, mid = msg["method"], msg.get("params") or {}, msg.get("id")
    if "id" not in msg:  # notification: never answered
        return None

    def ok(result):
        return {"jsonrpc": "2.0", "id": mid, "result": result}

    def err(code, message):
        return {"jsonrpc": "2.0", "id": mid, "error": {"code": code, "message": message}}

    if method == "initialize":
        asked = params.get("protocolVersion")
        return ok({"protocolVersion": asked if asked in PROTOCOL_VERSIONS else PROTOCOL_VERSIONS[0],
                   "capabilities": {"tools": {}},
                   "serverInfo": {"name": "urdf-studio", "version": __version__},
                   "instructions": f"Editing {s.path}. Edits are in memory until `save`. Use `validate` before exporting."})
    if method == "ping":
        return ok({})
    if method == "tools/list":
        return ok({"tools": [{"name": n, "description": d, "inputSchema": sc} for n, (d, sc, _) in TOOLS.items()]})
    if method == "tools/call":
        if params.get("name") not in TOOLS:
            return err(-32602, f"Unknown tool: {params.get('name')}")
        return ok(call_tool(s, params["name"], params.get("arguments")))
    return err(-32601, f"Method not found: {method}")


def serve(path: str, stdin=None, stdout=None):
    stdin = stdin or sys.stdin
    out = stdout or sys.stdout
    sys.stdout = sys.stderr  # anything that print()s must not corrupt the protocol stream
    s = Session(path)
    print(f"urdf-studio MCP server {__version__} on {s.path}", file=sys.stderr)
    for line in stdin:
        if not line.strip():
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            reply = {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}}
        else:
            try:
                reply = handle(s, msg)
            except Exception as e:  # never let one bad request kill the session
                reply = {"jsonrpc": "2.0", "id": msg.get("id") if isinstance(msg, dict) else None,
                         "error": {"code": -32603, "message": f"Internal error: {e}"}}
        if reply is not None:
            out.write(json.dumps(reply) + "\n")
            out.flush()


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: mcp_server.py path/to/robot.urdf")
    serve(sys.argv[1])
