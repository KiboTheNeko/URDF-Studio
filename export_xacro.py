"""Xacro export: the plain URDF export wrapped so `xacro` expands it back to the same URDF.

Mesh paths under meshes/ go through a `mesh_dir` arg, so they can be repointed
without editing the file: `xacro robot.urdf.xacro mesh_dir:=package://my_robot/meshes`.
"""
from __future__ import annotations
import re

XACRO_NS = "http://www.ros.org/wiki/xacro"


def _escape_dollars(m):
    run, brace = m.group(1), m.group(2)
    if brace:                 # xacro drops one '$' from a run before '{' or '('
        return "$" + run + brace
    if len(run) == 1:         # a lone '$' not before a brace is literal
        return run
    return "${'$'*%d}" % len(run)  # xacro's lexer can't express "$$" before other text


def urdf_to_xacro(urdf_text: str) -> str:
    text = re.sub(r"(\$+)([{(]?)", _escape_dollars, urdf_text)
    head, sep, rest = text.partition("<robot ")
    assert sep, "not a URDF document"
    tag_end = rest.index(">") + 1
    robot_tag = "<robot " + f'xmlns:xacro="{XACRO_NS}" ' + rest[:tag_end]
    body = rest[tag_end:].replace('filename="meshes/', 'filename="$(arg mesh_dir)/')
    return head + robot_tag + '\n    <xacro:arg name="mesh_dir" default="meshes" />' + body


def export_xacro(model, path: str):
    model.save(path, copy_meshes=True, transform=urdf_to_xacro)
