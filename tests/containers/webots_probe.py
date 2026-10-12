"""Webots controller: drive every motor to the target in WEBOTS_TARGETS, then write
sensor readings and every Solid's world pose as JSON to WEBOTS_PROBE_OUT, and quit."""
import json
import os
import traceback
from controller import Supervisor

r = Supervisor()
ts = int(r.getBasicTimeStep())
targets = json.loads(os.environ.get("WEBOTS_TARGETS", "{}"))
sensors = {}
for i in range(r.getNumberOfDevices()):
    d = r.getDeviceByIndex(i)
    if d.getName() in targets:
        d.setPosition(targets[d.getName()])
    if d.getName().endswith("_sensor"):
        d.enable(ts)
        sensors[d.getName()[:-len("_sensor")]] = d
for _ in range(int(3000 / ts)):
    r.step(ts)

poses = {}


def walk(node, root=False):
    if node is None:
        return
    if root or node.getTypeName() == "Solid":
        name = "__root__" if root else node.getField("name").getSFString()
        poses[name] = {"p": list(node.getPosition()), "R": list(node.getOrientation())}
    for fname in ("children", "endPoint"):
        f = node.getBaseNodeField(fname) if root else node.getField(fname)  # root is a PROTO instance
        if f is None:
            continue
        if fname == "endPoint":
            walk(f.getSFNode())
        else:
            for k in range(f.getCount()):
                walk(f.getMFNode(k))


walk(r.getSelf(), root=True)
with open(os.environ["WEBOTS_PROBE_OUT"], "w") as fh:  # controller stdout doesn't reliably reach webots --stdout
    json.dump({"sensors": {k: s.getValue() for k, s in sensors.items()}, "poses": poses}, fh)
r.simulationQuit(0)
