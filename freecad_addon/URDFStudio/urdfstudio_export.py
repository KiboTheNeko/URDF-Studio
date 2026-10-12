"""Turn the bodies of a FreeCAD document into a URDF (one fixed link per body) plus STL meshes.

Read-only on the document: shapes are copied before meshing, nothing is recomputed or set.
Meshes are written in the body's own frame in mm (URDF scale 0.001); the body's global
placement becomes the fixed joint origin in metres, so placements (including nested
App::Part ones) are preserved.
"""
import math
import os
import re
import xml.etree.ElementTree as ET

import FreeCAD as App
import MeshPart

GROUP_TYPES = ("App::Part", "App::DocumentObjectGroup", "PartDesign::Body")


def find_bodies(doc):
    """Visible solids that aren't consumed by another feature (e.g. a Pad inside a Body, a boolean's input)."""
    out = []
    for o in doc.Objects:
        if not o.isDerivedFrom("Part::Feature") or not getattr(o, "Visibility", True):
            continue
        if any(p.TypeId not in GROUP_TYPES for p in o.InList):
            continue  # used as input by another object
        parent = o.getParentGeoFeatureGroup()
        if parent is not None and parent.TypeId == "PartDesign::Body":
            continue  # feature inside a body; the Body itself is exported
        if o.Shape.isNull() or not o.Shape.Solids:
            continue
        out.append(o)
    return out


def matrix_to_rpy(m):
    """URDF fixed-axis rpy (R = Rz(yaw) Ry(pitch) Rx(roll)) from a FreeCAD Matrix."""
    pitch = math.asin(max(-1.0, min(1.0, -m.A31)))
    if abs(math.cos(pitch)) > 1e-8:
        return math.atan2(m.A32, m.A33), pitch, math.atan2(m.A21, m.A11)
    return math.atan2(-m.A23, m.A22), pitch, 0.0  # gimbal lock: yaw folded into roll


def _name(label, used):
    base = re.sub(r"[^A-Za-z0-9_.-]", "_", label) or "body"
    name, n = base, 1
    while name in used:
        name, n = f"{base}_{n}", n + 1
    used.add(name)
    return name


def _vec(v):
    return " ".join(repr(float(x)) for x in v)


def export_document(doc, out_dir, linear_deflection=0.1, angular_deflection=math.radians(10)):
    """Write <out_dir>/<robot>.urdf and <out_dir>/meshes/*.stl. Returns (urdf_path, exported_object_names)."""
    bodies = find_bodies(doc)
    if not bodies:
        raise ValueError("No visible solid bodies in the active document")
    os.makedirs(os.path.join(out_dir, "meshes"), exist_ok=True)
    used = {"base_link"}
    robot = ET.Element("robot", name=_name(doc.Label or doc.Name, set()))
    ET.SubElement(robot, "link", name="base_link")
    for o in bodies:
        name = _name(o.Label, used)
        shape = o.Shape.copy()
        shape.Placement = App.Placement()  # mesh in the body's own frame
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=linear_deflection,
                                      AngularDeflection=angular_deflection, Relative=False)
        mesh.write(os.path.join(out_dir, "meshes", f"{name}.stl"))
        link = ET.SubElement(robot, "link", name=name)
        for tag in ("visual", "collision"):
            el = ET.SubElement(link, tag)
            ET.SubElement(el, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(ET.SubElement(el, "geometry"), "mesh", filename=f"meshes/{name}.stl", scale="0.001 0.001 0.001")
        gp = o.getGlobalPlacement()
        joint = ET.SubElement(robot, "joint", name=f"{name}_fixed", type="fixed")
        ET.SubElement(joint, "origin", xyz=_vec(c / 1000.0 for c in gp.Base), rpy=_vec(matrix_to_rpy(gp.Rotation.toMatrix())))
        ET.SubElement(joint, "parent", link="base_link")
        ET.SubElement(joint, "child", link=name)
    ET.indent(robot)
    path = os.path.join(out_dir, robot.get("name") + ".urdf")
    ET.ElementTree(robot).write(path, encoding="utf-8", xml_declaration=True)
    return path, [o.Name for o in bodies]
