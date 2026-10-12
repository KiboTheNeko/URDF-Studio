import math
import re
import numpy as np
import pytest
import pyvista as pv
from conftest import ARM, BROKEN
from urdf_model import RobotModel, Link, Joint, Inertial
from geometry_utils import rpy_to_R
from export_webots import export_webots


def block(text, header):
    """Body of the first `header {` block (brace-matched)."""
    i = text.index(header)
    j = text.index("{", i) + 1
    depth = 1
    k = j
    while depth:
        depth += {"{": 1, "}": -1}.get(text[k], 0)
        k += 1
    return text[j:k - 1]


def vec(text, field):
    return [float(v) for v in re.search(rf"\b{field} ([-\d.e]+) ([-\d.e]+) ([-\d.e]+)", text).groups()]


@pytest.fixture
def arm_proto(tmp_path):
    path, warnings = export_webots(RobotModel.from_urdf_file(ARM), str(tmp_path))
    return open(path).read(), warnings, tmp_path


def test_structure_and_motors(arm_proto):
    text, warnings, _ = arm_proto
    assert warnings == []
    assert text.startswith("#VRML_SIM R2025a utf8")
    assert text.count("HingeJoint {") == 2 and text.count("SliderJoint {") == 1
    assert sorted(re.findall(r'PositionSensor {\s*name "(\w+)"', text)) == ["extend_sensor", "shoulder_sensor", "turret_yaw_sensor"]
    turret = block(text, "RotationalMotor")  # first motor = turret_yaw
    assert 'name "turret_yaw"' in turret
    assert "maxTorque 5.0" in turret and "maxVelocity 2.0" in turret and "Position" not in turret  # continuous: no limits
    shoulder = block(text, 'RotationalMotor {\n                  name "shoulder"')
    for s in ("minPosition -1.57", "maxPosition 1.57", "maxTorque 10.0", "maxVelocity 1.5"):
        assert s in shoulder
    extend = block(text, "LinearMotor")
    assert "maxForce 20.0" in extend and "maxPosition 0.1" in extend


def test_axis_in_parent_frame(arm_proto):
    text = arm_proto[0]
    # shoulder: origin rpy (0.2,0,0), axis y in child frame -> Webots wants it in the parent frame
    params = text.split("HingeJointParameters")[2]
    expected = rpy_to_R(0.2, 0, 0) @ [0, 1, 0]
    assert np.allclose(vec(params, "axis"), expected, atol=1e-6)
    assert np.allclose(vec(params, "anchor"), [0, 0, 0.1], atol=1e-6)


def test_meshes_baked_to_metres(arm_proto, tmp_path):
    text, _, out = arm_proto
    assert 'url "meshes/Arm_demo/arm_upper_arm.stl"' in text and "scale" not in text
    b = pv.read(str(out / "meshes" / "Arm_demo" / "arm_upper_arm.stl")).bounds
    assert np.allclose(b, (-0.02, 0.02, -0.02, 0.02, -0.15, 0.15), atol=1e-9)


def test_input_model_not_mutated(tmp_path):
    m = RobotModel.from_urdf_file(ARM)
    before = m.to_urdf_string()
    export_webots(m, str(tmp_path))
    assert m.to_urdf_string() == before


def test_stdout_clean(tmp_path, capfd):
    export_webots(RobotModel.from_urdf_file(ARM), str(tmp_path))
    assert capfd.readouterr().out == ""


def two_link(joint):
    m = RobotModel("t")
    m.links["a"] = Link("a")
    m.links["b"] = Link("b")
    m.joints[joint.name] = joint
    return m


def test_prismatic_positive_lower_endpoint(tmp_path):
    # urdf2webots bug: endpoint offset was added to X only. Expect origin + axis * mid-range.
    j = Joint("p", "prismatic", "a", "b", origin_xyz=(0, 0, 0.3), axis=(0, 0, 1), lower=0.02, upper=0.06)
    text = open(export_webots(two_link(j), str(tmp_path))[0]).read()
    assert "position 0.04" in text
    assert np.allclose(vec(block(text, "endPoint Solid"), "translation"), [0, 0, 0.34], atol=1e-6)


def test_inertia_rotated_into_link_frame(tmp_path):
    m = two_link(Joint("f", "fixed", "a", "b"))
    m.links["a"].inertial = Inertial(mass=1, ixx=1, iyy=2, izz=2.5, origin_rpy=(0, 0, math.pi / 2))
    text = open(export_webots(m, str(tmp_path))[0]).read()
    I = re.search(r"inertiaMatrix \[\s*([-\d.e+ ]+)\n\s*([-\d.e+ ]+)\n", text.split("name IS name")[1])
    assert np.allclose([float(v) for v in I.group(1).split()], [2, 1, 2.5], atol=1e-6)


@pytest.mark.parametrize("make, expect", [
    (lambda: RobotModel.from_urdf_file(BROKEN), "exactly one root"),
    (lambda: two_link(Joint('a"b', "fixed", "a", "b")), "quote"),
    (lambda: two_link(Joint("fl", "floating", "a", "b")), "no floating joint"),
])
def test_rejects(make, expect, tmp_path):
    with pytest.raises(ValueError, match=expect):
        export_webots(make(), str(tmp_path))


def test_webots_project_folder_uses_protos(tmp_path):
    (tmp_path / "protos").mkdir()
    (tmp_path / "worlds").mkdir()
    path, _ = export_webots(RobotModel.from_urdf_file(ARM), str(tmp_path))
    assert path == str(tmp_path / "protos" / "Arm_demo.proto")
    assert (tmp_path / "protos" / "meshes" / "Arm_demo" / "arm_tool.stl").is_file()


def test_two_robots_share_protos_without_clobbering(tmp_path):
    a = RobotModel.from_urdf_file(ARM)
    b = RobotModel.from_urdf_file(ARM)
    b.name = "other_arm"
    b.links["tool"].geom.scale = (0.002, 0.002, 0.002)  # same file name, different content
    export_webots(a, str(tmp_path))
    export_webots(b, str(tmp_path))
    ta = pv.read(str(tmp_path / "meshes" / "Arm_demo" / "arm_tool.stl")).bounds
    tb = pv.read(str(tmp_path / "meshes" / "Other_arm" / "arm_tool.stl")).bounds
    assert np.isclose(ta[1] * 2, tb[1])
