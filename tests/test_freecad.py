"""FreeCAD add-on export, run headless in freecadcmd (skipped if FreeCAD isn't installed)."""
import json
import os
import shutil
import subprocess
import pytest
from conftest import ROOT

FCCMD = shutil.which("freecadcmd") or shutil.which("FreeCADCmd")


@pytest.mark.skipif(not FCCMD, reason="freecadcmd not installed")
def test_freecad_export(tmp_path):
    env = {**os.environ, "ADDON_DIR": os.path.join(ROOT, "freecad_addon", "URDFStudio"), "OUT_DIR": str(tmp_path)}
    p = subprocess.run([FCCMD, os.path.join(ROOT, "tests", "freecad_export_check.py")],
                       capture_output=True, text=True, env=env, timeout=120)
    lines = [l for l in p.stdout.splitlines() if l.startswith("{")]
    assert lines, p.stdout + p.stderr
    r = json.loads(lines[-1])
    assert r["exported"] == ["Body", "Cut", "Link1"]  # not: Box (in Body), CutA/CutB (cut inputs), Hidden
    assert r["doc_unchanged"], (r["before"], r["after"])
    for name, err in r["bbox_err_m"].items():
        assert err < 1e-6, (name, err)  # boxes mesh exactly, so mm->m + placement must match to float precision

    # the generated URDF loads in URDF Studio with every mesh found
    from urdf_model import RobotModel
    from validate import validate
    m = RobotModel.from_urdf_file(str(tmp_path / "TestBot.urdf"))
    assert all(l.geom.resolved_path for n, l in m.links.items() if n != "base_link")
    assert validate(m)[0] == []
