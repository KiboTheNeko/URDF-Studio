"""Cross-checks against the reference tools, run in podman containers.

Skipped unless the images exist:
  podman build -t urdf-studio-rostools -f tests/containers/rostools.Containerfile tests/containers
  podman build -t urdf-studio-webots   -f tests/containers/webots.Containerfile   tests/containers
"""
import json
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from conftest import ROOT, ARM
from urdf_model import RobotModel
from export_xacro import export_xacro
from export_webots import export_webots


def have_image(name):
    if not shutil.which("podman"):
        return False
    return subprocess.run(["podman", "image", "exists", name]).returncode == 0


def podman(image, mount, cmd, env=(), timeout=300):
    args = ["podman", "run", "--rm", "--init", "-v", f"{mount}:/w:Z"]
    for e in env:
        args += ["-e", e]
    return subprocess.run(args + [image, "bash", "-c", cmd], capture_output=True, text=True, timeout=timeout)


@pytest.mark.skipif(not have_image("urdf-studio-rostools"), reason="rostools image not built")
def test_check_urdf_and_ros_xacro(tmp_path):
    m = RobotModel.from_urdf_file(ARM)
    m.save(str(tmp_path / "arm.urdf"))
    export_xacro(RobotModel.from_urdf_file(ARM), str(tmp_path / "arm.urdf.xacro"))
    p = podman("urdf-studio-rostools", tmp_path,
               "source /opt/ros/jazzy/setup.bash && check_urdf /w/arm.urdf && "
               "xacro /w/arm.urdf.xacro > /w/expanded.urdf && check_urdf /w/expanded.urdf && "
               "xacro /w/arm.urdf.xacro mesh_dir:=package://arm/meshes | grep -c package://arm/meshes")
    assert p.returncode == 0, p.stdout + p.stderr
    assert "Successfully Parsed XML" in p.stdout and "root Link: base_link has 1 child(ren)" in p.stdout
    assert p.stdout.strip().endswith("10")  # 5 links x (visual + collision)
    canon = lambda t: ET.canonicalize(t, strip_text=True)
    assert canon((tmp_path / "expanded.urdf").read_text()) == canon((tmp_path / "arm.urdf").read_text())


@pytest.mark.skipif(not have_image("urdf-studio-webots"), reason="webots image not built")
def test_webots_loads_and_matches_kinematics(tmp_path):
    m = RobotModel.from_urdf_file(ARM)
    m.joints["extend"].lower = 0.02  # exercises the patched urdf2webots prismatic path
    export_webots(m, str(tmp_path / "protos"))
    (tmp_path / "worlds").mkdir()
    (tmp_path / "worlds" / "t.wbt").write_text(
        '#VRML_SIM R2025a utf8\nEXTERNPROTO "../protos/Arm_demo.proto"\n'
        "WorldInfo {\n  gravity 0\n  basicTimeStep 8\n}\nViewpoint {\n  position 1 1 1\n}\n"
        'Arm_demo {\n  controller "probe"\n  supervisor TRUE\n}\n')
    ctrl = tmp_path / "controllers" / "probe"
    ctrl.mkdir(parents=True)
    shutil.copy(os.path.join(ROOT, "tests", "containers", "webots_probe.py"), ctrl / "probe.py")
    targets = {"turret_yaw": 0.7, "shoulder": 0.5, "extend": 0.05}
    p = podman("urdf-studio-webots", tmp_path,
               "Xvfb :99 -screen 0 1024x768x24 >/dev/null 2>&1 & export DISPLAY=:99; sleep 2; "
               "timeout 200 webots --batch --mode=fast --no-rendering --stdout --stderr --minimize /w/worlds/t.wbt",
               env=[f"WEBOTS_TARGETS={json.dumps(targets)}", "WEBOTS_PROBE_OUT=/w/probe.json"])
    log = p.stdout + p.stderr
    assert "ERROR" not in log, log
    d = json.loads((tmp_path / "probe.json").read_text())
    assert d["sensors"] == pytest.approx(targets, abs=1e-4)
    # base floats (gravity 0) and drifts from reaction torques, so compare in the base frame
    P = d["poses"]
    R0, p0 = np.array(P["__root__"]["R"]).reshape(3, 3), np.array(P["__root__"]["p"])
    fk = m.forward_kinematics(d["sensors"])
    for link in ("turret", "upper_arm", "slider", "tool"):
        assert np.allclose(R0.T @ (np.array(P[link]["p"]) - p0), fk[link][:3, 3], atol=1e-5), link
        assert np.allclose(R0.T @ np.array(P[link]["R"]).reshape(3, 3), fk[link][:3, :3], atol=1e-5), link
