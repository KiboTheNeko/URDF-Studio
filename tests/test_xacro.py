import xml.etree.ElementTree as ET
import pytest
import xacro
from conftest import ARM, BROKEN
from urdf_model import RobotModel
from export_xacro import urdf_to_xacro, export_xacro


def expand(xacro_text, tmp_path):
    src = tmp_path / "in.xacro"
    src.write_text(xacro_text, encoding="utf-8")
    return xacro.process_file(str(src)).toxml()


def canon(xml_text):
    return ET.canonicalize(xml_text, strip_text=True)


def nasty(m):
    m.rename_link("tool", "tool_${evil}_$(find x)_$$_$$${y}_$")
    m.rename_link("slider", "$$")
    m.rename_joint("shoulder", "sh&ou<l>der_é中")
    m.name = 'arm "quoted"'
    return m


@pytest.mark.parametrize("make", [
    lambda: RobotModel.from_urdf_file(ARM),
    lambda: RobotModel.from_urdf_file(BROKEN),  # xacro must round-trip even an invalid tree
    lambda: nasty(RobotModel.from_urdf_file(ARM)),
])
def test_expanded_xacro_matches_urdf(make, tmp_path):
    m = make()
    urdf = m.to_urdf_string()
    assert canon(expand(urdf_to_xacro(urdf), tmp_path)) == canon(urdf)


def test_mesh_dir_property(tmp_path):
    x = urdf_to_xacro(RobotModel.from_urdf_file(ARM).to_urdf_string())
    assert 'filename="$(arg mesh_dir)/arm_tool.stl"' in x
    src = tmp_path / "a.xacro"
    src.write_text(x)
    out = xacro.process_file(str(src), mappings={"mesh_dir": "package://arm/meshes"}).toxml()
    assert 'filename="package://arm/meshes/arm_tool.stl"' in out


def test_export_writes_file_and_meshes(tmp_path):
    out = tmp_path / "arm.urdf.xacro"
    export_xacro(RobotModel.from_urdf_file(ARM), str(out))
    assert (tmp_path / "meshes" / "arm_tool.stl").is_file()
    assert canon(xacro.process_file(str(out)).toxml()) == canon(RobotModel.from_urdf_file(ARM).to_urdf_string())
