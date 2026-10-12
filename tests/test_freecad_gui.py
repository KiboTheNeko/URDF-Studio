"""Presses the add-on's button in an offscreen FreeCAD GUI with a fake `urdf-studio` on PATH.

Opt-in (URDF_STUDIO_FREECAD_GUI_TEST=1): it starts FreeCAD with your normal user profile.
"""
import json
import os
import shutil
import subprocess
import sys
import pytest
from conftest import ROOT

pytestmark = pytest.mark.skipif(
    not (shutil.which("freecad") and os.environ.get("URDF_STUDIO_FREECAD_GUI_TEST") == "1"),
    reason="set URDF_STUDIO_FREECAD_GUI_TEST=1 (needs FreeCAD GUI)")

PRESS = r'''
import FreeCAD as App, FreeCADGui as Gui, traceback
from PySide import QtGui
log = open(OUT + "/trace.txt", "w", buffering=1)
QtGui.QMessageBox.critical = staticmethod(lambda *a: log.write("MSGBOX %r\n" % (a[1:],)))  # modal would hang offscreen
try:
    log.write("registered %s\n" % ("URDFStudio_Send" in Gui.listCommands()))
    tb = Gui.getMainWindow().findChild(QtGui.QToolBar, "File")
    log.write("in_file_toolbar %s\n" % any(a.objectName() == "URDFStudio_Send" for a in tb.actions()))
    doc = App.newDocument("Pressed")
    doc.addObject("Part::Box", "Plate")
    doc.recompute()
    Gui.runCommand("URDFStudio_Send")
except Exception:
    log.write(traceback.format_exc())
App.closeDocument("Pressed")
Gui.getMainWindow().close()
'''

FAKE = '''#!{py}
import json, os, sys
json.dump({{"argv": sys.argv, "qt_env": [k for k in os.environ if k.startswith("QT_")],
           "pythonpath": os.environ.get("PYTHONPATH")}}, open({out!r} + "/launched.json", "w"))
'''


def test_button_exports_and_launches(tmp_path):
    (tmp_path / "bin").mkdir()
    fake = tmp_path / "bin" / "urdf-studio"
    fake.write_text(FAKE.format(py=sys.executable, out=str(tmp_path)))
    fake.chmod(0o755)
    script = tmp_path / "press.py"
    script.write_text(f"OUT = {str(tmp_path)!r}\n" + PRESS)
    env = {**os.environ, "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}", "QT_QPA_PLATFORM": "offscreen",
           "PYTHONPATH": "/must/not/leak"}
    subprocess.run(["freecad", "-M", os.path.join(ROOT, "freecad_addon", "URDFStudio"), str(script)],
                   env=env, capture_output=True, timeout=120)
    trace = (tmp_path / "trace.txt").read_text()
    assert "registered True" in trace and "in_file_toolbar True" in trace and "MSGBOX" not in trace, trace
    launched = json.loads((tmp_path / "launched.json").read_text())
    assert launched["qt_env"] == [] and launched["pythonpath"] is None
    urdf = launched["argv"][1]
    from urdf_model import RobotModel
    m = RobotModel.from_urdf_file(urdf)
    assert m.links["Plate"].geom.resolved_path
    shutil.rmtree(os.path.dirname(urdf))
