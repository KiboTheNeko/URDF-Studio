"""Webots PROTO export via Cyberbotics' urdf2webots.

We pre-process the model so urdf2webots only sees what it handles correctly:
- meshes are rewritten in metres (Webots R2023b+ cannot scale bounding objects)
- inertia is rotated into the link frame (inertial rpy = 0)
and patch one urdf2webots bug (prismatic endpoint offset, see _patched_joint).
"""
from __future__ import annotations
import contextlib
import copy
import math
import os
import re
import sys

import numpy as np
import pyvista as pv
from urdf2webots import importer, writeRobot
from urdf2webots.math_utils import rotateVector

from geometry_utils import rpy_to_R
from validate import validate

_SAFE_NAME = re.compile(r'^[^"\\\s]+$')


def proto_name(robot_name: str) -> str:
    n = re.sub(r"\W", "_", robot_name) or "Robot"
    return n[0].upper() + n[1:] if n[0].isalpha() else "R" + n


def _patched_joint(orig):
    # urdf2webots 2025.0.0 starts a prismatic joint with lower > 0 at mid-range, but adds the
    # whole axis offset to endpoint X only. Pre-compensate so the endpoint ends up at origin + axis*pos.
    def joint(robotFile, joint, *a, **k):
        if joint.type == "prismatic" and joint.limit.lower > 0.0:
            ax = joint.axis or [1, 0, 0]
            if joint.rotation[3] != 0.0:
                ax = rotateVector(ax, joint.rotation)
            n = math.sqrt(sum(c * c for c in ax))
            lo, hi = joint.limit.lower, joint.limit.upper
            pos = (hi - lo) / 2.0 + lo if hi >= lo else lo
            joint.position[0] -= sum(ax) / n * pos
            for i in range(3):
                joint.position[i] += ax[i] / n * pos
        return orig(robotFile, joint, *a, **k)
    return joint


def _bake_mesh(src: str, scale, dst: str):
    mesh = pv.read(src)
    mesh.points = mesh.points * np.asarray(scale, dtype=float)
    if np.prod(scale) < 0:  # mirrored: restore outward-facing winding
        mesh = mesh.flip_faces()
    mesh.save(dst, binary=True)


def export_webots(model, out_dir: str) -> tuple[str, list[str]]:
    """Write <out_dir>/<Name>.proto and <out_dir>/meshes/<Name>/*.stl. Returns (proto_path, warnings).

    If out_dir is a Webots project (has a protos/ folder), the files go into protos/.
    The PROTO references its meshes by relative path, so the two must be kept together.
    """
    errors, warnings = validate(model)
    for key, j in model.joints.items():
        if j.joint_type in ("floating", "planar"):
            errors.append(f"Joint '{key}': Webots has no {j.joint_type} joint")
        if j.joint_type in ("revolute", "prismatic") and j.lower == j.upper:
            warnings.append(f"Joint '{key}': lower == upper; Webots treats equal limits as no limits")
    for name in list(model.links) + list(model.joints):
        if not _SAFE_NAME.match(name):
            errors.append(f"Name '{name}' contains a quote, backslash or whitespace, which Webots cannot use")
    for name, link in model.links.items():
        if link.geom.mesh_filename and not (link.geom.resolved_path and os.path.isfile(link.geom.resolved_path)):
            errors.append(f"Link '{name}': mesh file not found ({link.geom.mesh_filename})")
    if errors:
        raise ValueError("Cannot export to Webots:\n" + "\n".join(errors))

    m = copy.deepcopy(model)
    out_dir = os.path.abspath(out_dir)
    if os.path.isdir(os.path.join(out_dir, "protos")):
        out_dir = os.path.join(out_dir, "protos")
    name = proto_name(m.name)
    # per-robot subfolder: several robots usually share one protos/ folder
    meshes_dir = os.path.join(out_dir, "meshes", name)
    os.makedirs(meshes_dir, exist_ok=True)
    baked: dict[tuple, str] = {}
    for link in m.links.values():
        it = link.inertial
        if any(it.origin_rpy):
            R = rpy_to_R(*it.origin_rpy)
            I = np.array([[it.ixx, it.ixy, it.ixz], [it.ixy, it.iyy, it.iyz], [it.ixz, it.iyz, it.izz]])
            I = R @ I @ R.T
            it.ixx, it.iyy, it.izz, it.ixy, it.ixz, it.iyz = I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]
            it.origin_rpy = (0.0, 0.0, 0.0)
        g = link.geom
        if not g.mesh_filename:
            continue
        key = (os.path.abspath(g.resolved_path), tuple(g.scale))
        if key not in baked:
            stem = os.path.splitext(os.path.basename(g.resolved_path))[0]
            fn, n = f"{stem}.stl", 1
            while fn in baked.values():
                fn, n = f"{stem}_{n}.stl", n + 1
            _bake_mesh(g.resolved_path, g.scale, os.path.join(meshes_dir, fn))
            baked[key] = fn
        g.mesh_filename = f"meshes/{name}/{baked[key]}"  # relative to out_dir, so PROTO urls stay relative
        g.scale = (1.0, 1.0, 1.0)

    proto_path = os.path.join(out_dir, name + ".proto")
    # urdf2webots resolves mesh paths relative to the URDF's folder, so the temp URDF lives in out_dir
    tmp_urdf = os.path.join(out_dir, f".{name}.urdf2webots.urdf")
    with open(tmp_urdf, "w", encoding="utf-8") as fh:
        fh.write(m.to_urdf_string())
    orig = writeRobot.URDFJoint
    writeRobot.URDFJoint = _patched_joint(orig)
    try:
        # urdf2webots prints progress to stdout; keep stdout clean (MCP speaks JSON-RPC on it)
        with contextlib.redirect_stdout(sys.stderr):
            importer.convertUrdfFile(input=tmp_urdf, output=proto_path)
    except SystemExit as e:  # urdf2webots reports bad input via sys.exit()
        raise ValueError(f"urdf2webots failed: {e}") from None
    finally:
        writeRobot.URDFJoint = orig
        os.remove(tmp_urdf)
    tex = proto_path[:-len(".proto")] + "_textures"
    if os.path.isdir(tex) and not os.listdir(tex):
        os.rmdir(tex)
    return proto_path, warnings
