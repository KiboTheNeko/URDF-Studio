"""Checks a RobotModel is a valid URDF tree before export.

Errors make the export invalid (or not loadable by a simulator); warnings are
things a user should know about but that still produce a valid file.
"""
from __future__ import annotations
import math
import os
import numpy as np

from urdf_model import RobotModel

JOINT_TYPES = ("fixed", "revolute", "continuous", "prismatic", "floating", "planar")


def inertia_error(it) -> str | None:
    vals = (it.mass, it.ixx, it.iyy, it.izz, it.ixy, it.ixz, it.iyz)
    if not all(math.isfinite(v) for v in vals):
        return "non-finite mass/inertia"
    if it.mass <= 0:
        return f"mass must be > 0 (got {it.mass})"
    I = np.array([[it.ixx, it.ixy, it.ixz], [it.ixy, it.iyy, it.iyz], [it.ixz, it.iyz, it.izz]])
    p = np.linalg.eigvalsh(I)
    tol = 1e-12 * max(1.0, float(abs(p).max()))
    if p.min() <= 0:
        return "inertia matrix is not positive-definite"
    if p[0] + p[1] < p[2] - tol:
        return "principal moments violate the triangle inequality"
    return None


def validate(model: RobotModel) -> tuple[list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []

    parents: dict[str, list[str]] = {}
    for key, j in model.joints.items():
        if j.joint_type not in JOINT_TYPES:
            errors.append(f"Joint '{key}': unknown type '{j.joint_type}'")
        for end in (j.parent, j.child):
            if end not in model.links:
                errors.append(f"Joint '{key}' references missing link '{end}'")
        parents.setdefault(j.child, []).append(key)
        if j.joint_type in ("revolute", "continuous", "prismatic") and np.linalg.norm(j.axis) < 1e-9:
            errors.append(f"Joint '{key}': axis is zero")
        if j.joint_type in ("revolute", "prismatic"):
            if j.lower > j.upper:
                errors.append(f"Joint '{key}': lower limit {j.lower} > upper limit {j.upper}")
            if j.effort < 0 or j.velocity < 0:
                errors.append(f"Joint '{key}': effort and velocity must be >= 0")

    for child, js in parents.items():
        if len(js) > 1:
            errors.append(f"Link '{child}' has {len(js)} parent joints ({', '.join(js)}); a link may have only one")

    roots = model.roots()
    if len(roots) != 1:
        errors.append(f"Robot must have exactly one root link, found {len(roots)}: {', '.join(sorted(roots)) or '(none)'}")
    # with <=1 parent per link, anything unreachable from a root sits on a joint cycle
    seen, stack = set(), list(roots)
    while stack:
        n = stack.pop()
        if n in seen:
            continue
        seen.add(n)
        stack.extend(j.child for j in model.children_of(n))
    cyc = sorted(set(model.links) - seen)
    if cyc:
        errors.append(f"Links not reachable from any root (joint cycle): {', '.join(cyc)}")

    for name, link in model.links.items():
        err = inertia_error(link.inertial)
        if err:
            errors.append(f"Link '{name}': {err}")
        if link.is_placeholder or link.inertial.is_placeholder:
            warnings.append(f"Link '{name}' has placeholder inertia — set real mass/inertia before simulating")
        if not link.geom.mesh_filename:
            warnings.append(f"Link '{name}' has no mesh")
        elif not (link.geom.resolved_path and os.path.isfile(link.geom.resolved_path)):
            warnings.append(f"Link '{name}': mesh file not found on disk ({link.geom.mesh_filename})")
    return errors, warnings


if __name__ == "__main__":
    import sys
    e, w = validate(RobotModel.from_urdf_file(sys.argv[1]))
    print("\n".join([f"ERROR: {x}" for x in e] + [f"warning: {x}" for x in w]) or "OK")
    sys.exit(1 if e else 0)
