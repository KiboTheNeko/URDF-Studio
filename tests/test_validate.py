import xml.etree.ElementTree as ET
import pytest
from conftest import ARM, BROKEN
from urdf_model import RobotModel, Joint
from validate import validate


def test_arm_demo_valid():
    assert validate(RobotModel.from_urdf_file(ARM)) == ([], [])


def test_broken_sample_rejected():
    errors, _ = validate(RobotModel.from_urdf_file(BROKEN))
    assert any("exactly one root" in e for e in errors)
    assert any("parent joints" in e for e in errors)


@pytest.mark.parametrize("mutate, expect", [
    (lambda m: setattr(m.joints["shoulder"], "lower", 2.0), "lower limit"),
    (lambda m: setattr(m.joints["shoulder"], "axis", (0, 0, 0)), "axis is zero"),
    (lambda m: setattr(m.links["tool"].inertial, "mass", 0.0), "mass must be > 0"),
    (lambda m: setattr(m.links["tool"].inertial, "izz", 1.0), "triangle inequality"),
    (lambda m: setattr(m.links["tool"].inertial, "ixx", -1.0), "positive-definite"),
    (lambda m: m.joints.__setitem__("loop", Joint("loop", "fixed", "tool", "base_link")), "exactly one root"),
])
def test_bad_models(mutate, expect):
    m = RobotModel.from_urdf_file(ARM)
    mutate(m)
    errors, _ = validate(m)
    assert any(expect in e for e in errors), errors


def test_cycle_detected():
    m = RobotModel.from_urdf_file(ARM)
    # tool -> turret makes turret have two parents AND a loop; drop the original parent to isolate the cycle
    del m.joints["turret_yaw"]
    m.joints["loop"] = Joint("loop", "fixed", "tool", "turret")
    errors, _ = validate(m)
    assert any("cycle" in e for e in errors), errors


def test_writer_escapes_names():
    m = RobotModel.from_urdf_file(ARM)
    m.rename_link("tool", 'to<o>l&"x"')
    root = ET.fromstring(m.to_urdf_string())  # must stay parseable
    assert root.find("joint[@name='tool_mount']/child").attrib["link"] == 'to<o>l&"x"'
    assert RobotModel.from_urdf_string(m.to_urdf_string()).to_urdf_string() == m.to_urdf_string()


def test_continuous_effort_velocity_round_trip():
    m = RobotModel.from_urdf_file(ARM)
    j = m.joints["turret_yaw"]
    assert (j.joint_type, j.effort, j.velocity) == ("continuous", 5.0, 2.0)
    j2 = RobotModel.from_urdf_string(m.to_urdf_string()).joints["turret_yaw"]
    assert (j2.effort, j2.velocity) == (5.0, 2.0)
