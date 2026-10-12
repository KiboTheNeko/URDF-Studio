"""Run with freecadcmd (see test_freecad.py). Builds a document, exports it, prints a JSON report as the last line."""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import FreeCAD as App
import Mesh

sys.path.insert(0, os.environ["ADDON_DIR"])
import urdfstudio_export  # noqa: E402

out_dir = os.environ["OUT_DIR"]
doc = App.newDocument("TestBot")

body = doc.addObject("PartDesign::Body", "Body")
box = body.newObject("PartDesign::AdditiveBox", "Box")
box.Length, box.Width, box.Height = 100, 60, 20
body.Placement = App.Placement(App.Vector(10, 20, 30), App.Rotation(30, 0, 0))

part = doc.addObject("App::Part", "Arm")
part.Placement = App.Placement(App.Vector(200, 0, 50), App.Rotation(App.Vector(1, 1, 0), 40))
link1 = doc.addObject("Part::Box", "Link1")
link1.Length, link1.Width, link1.Height = 30, 40, 250
link1.Placement = App.Placement(App.Vector(5, -5, 10), App.Rotation(10, 20, 70))
part.addObject(link1)

a = doc.addObject("Part::Box", "CutA")
b = doc.addObject("Part::Box", "CutB")
b.Placement.Base = App.Vector(5, 5, 5)
cut = doc.addObject("Part::Cut", "Cut")
cut.Base, cut.Tool = a, b
cut.Placement = App.Placement(App.Vector(-300, 0, 0), App.Rotation(0, 0, 90))

hidden = doc.addObject("Part::Box", "Hidden")
hidden.Visibility = False
doc.recompute()


def snapshot():
    return {"objects": [(o.Name, str(o.Placement), sorted(o.State)) for o in doc.Objects], "undo": doc.UndoCount}


before = snapshot()
urdf, names = urdfstudio_export.export_document(doc, out_dir)
after = snapshot()


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


root = ET.parse(urdf).getroot()
bbox_err = {}
for j in root.findall("joint"):
    child = j.find("child").get("link")
    xyz = [float(v) for v in j.find("origin").get("xyz").split()]
    R = rpy_matrix(*[float(v) for v in j.find("origin").get("rpy").split()])
    mesh_el = root.find(f"link[@name='{child}']/visual/geometry/mesh")
    s = float(mesh_el.get("scale").split()[0])
    pts = [[sum(R[i][k] * (p[k] * s) for k in range(3)) + xyz[i] for i in range(3)]
           for p in ([q.x, q.y, q.z] for q in Mesh.Mesh(os.path.join(out_dir, mesh_el.get("filename"))).Points)]
    obj = doc.getObject(child)
    ref = obj.Shape.copy()
    ref.Placement = obj.getGlobalPlacement()
    bb = ref.BoundBox
    exp = [bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax]
    got = [min(p[i] for p in pts) for i in range(3)] + [max(p[i] for p in pts) for i in range(3)]
    bbox_err[child] = max(abs(g - e / 1000.0) for g, e in zip(got, exp))

print(json.dumps({"exported": sorted(names), "bbox_err_m": bbox_err, "doc_unchanged": before == after,
                  "before": before, "after": after}))
