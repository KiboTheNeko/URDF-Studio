"""A deliberately forgiving URDF data model.

Real-world exporter output (looking at you, Fusion360 URDF plugins) routinely
violates the URDF spec: duplicate joint names across independent sub-trees,
joints whose parent/child link was never actually emitted as a <link>, and
disconnected sub-assemblies that were never wired together at all. This model
loads that anyway -- flagging every repair it makes -- so it can be fixed up
inside the editor instead of failing to load.
"""
from __future__ import annotations
import os
import shutil
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape
from dataclasses import dataclass, field
import numpy as np

from geometry_utils import origin_to_matrix, matrix_to_origin, normalize

__version__ = "2.0.0"


def _floats(s: str, n: int, default=0.0):
    if not s:
        return [default] * n
    parts = [p for p in s.replace(',', ' ').split() if p]
    out = []
    for i in range(n):
        try:
            out.append(float(parts[i]))
        except (IndexError, ValueError):
            out.append(default)
    return out


@dataclass
class Geom:
    mesh_filename: str = ""          # as written in the URDF, e.g. "meshes/Foot_1.stl"
    scale: tuple = (0.001, 0.001, 0.001)
    resolved_path: str | None = None  # filled in once the user points us at an actual file on disk


@dataclass
class Inertial:
    mass: float = 0.05
    origin_xyz: tuple = (0.0, 0.0, 0.0)
    origin_rpy: tuple = (0.0, 0.0, 0.0)
    ixx: float = 1e-5
    iyy: float = 1e-5
    izz: float = 1e-5
    ixy: float = 0.0
    ixz: float = 0.0
    iyz: float = 0.0
    is_placeholder: bool = False


@dataclass
class Link:
    name: str
    visual_xyz: tuple = (0.0, 0.0, 0.0)
    visual_rpy: tuple = (0.0, 0.0, 0.0)
    geom: Geom = field(default_factory=Geom)
    inertial: Inertial = field(default_factory=Inertial)
    is_placeholder: bool = False   # True if it was referenced by a joint but never defined


@dataclass
class Joint:
    name: str
    joint_type: str  # fixed | revolute | continuous | prismatic | floating | planar
    parent: str
    child: str
    origin_xyz: tuple = (0.0, 0.0, 0.0)
    origin_rpy: tuple = (0.0, 0.0, 0.0)
    axis: tuple = (0.0, 0.0, 1.0)
    lower: float = 0.0
    upper: float = 0.0
    effort: float = 10.0
    velocity: float = 1.0
    test_angle: float = 0.0   # editor-only, live preview angle; not written to URDF (except as 'value' for a prismatic/revolute joint if you want a default pose - we keep it editor-only)


class RobotModel:
    def __init__(self, name: str = "robot"):
        self.name = name
        self.links: dict[str, Link] = {}
        self.joints: dict[str, Joint] = {}   # keyed by *disambiguated* internal name
        self.warnings: list[str] = []

    # ------------------------------------------------------------------ #
    # loading
    # ------------------------------------------------------------------ #
    @classmethod
    def from_urdf_file(cls, path: str) -> "RobotModel":
        tree = ET.parse(path)
        model = cls.from_urdf_element(tree.getroot())
        # Auto-resolve mesh paths relative to the URDF file's directory.
        # This means a URDF saved by this app (which copies STLs into meshes/)
        # will reload with all meshes already found — no manual matching needed.
        urdf_dir = os.path.dirname(os.path.abspath(path))
        for link in model.links.values():
            if link.geom.mesh_filename and not link.geom.resolved_path:
                candidate = os.path.normpath(os.path.join(urdf_dir, link.geom.mesh_filename))
                if os.path.isfile(candidate):
                    link.geom.resolved_path = candidate
        return model

    @classmethod
    def from_urdf_string(cls, text: str) -> "RobotModel":
        root = ET.fromstring(text)
        return cls.from_urdf_element(root)

    @classmethod
    def from_urdf_element(cls, root) -> "RobotModel":
        model = cls(name=root.attrib.get("name", "robot"))

        for link_el in root.findall("link"):
            lname = link_el.attrib["name"]
            link = Link(name=lname)
            vis = link_el.find("visual")
            if vis is not None:
                o = vis.find("origin")
                if o is not None:
                    link.visual_xyz = tuple(_floats(o.attrib.get("xyz", ""), 3))
                    link.visual_rpy = tuple(_floats(o.attrib.get("rpy", ""), 3))
                geo = vis.find("geometry")
                if geo is not None:
                    mesh = geo.find("mesh")
                    if mesh is not None:
                        link.geom.mesh_filename = mesh.attrib.get("filename", "")
                        link.geom.scale = tuple(_floats(mesh.attrib.get("scale", "0.001 0.001 0.001"), 3, default=0.001))
            inertial_el = link_el.find("inertial")
            if inertial_el is not None:
                mass_el = inertial_el.find("mass")
                inertia_el = inertial_el.find("inertia")
                o = inertial_el.find("origin")
                inertial = Inertial()
                if mass_el is not None:
                    inertial.mass = float(mass_el.attrib.get("value", 0.05))
                if o is not None:
                    inertial.origin_xyz = tuple(_floats(o.attrib.get("xyz", ""), 3))
                    inertial.origin_rpy = tuple(_floats(o.attrib.get("rpy", ""), 3))
                if inertia_el is not None:
                    inertial.ixx = float(inertia_el.attrib.get("ixx", 1e-5))
                    inertial.iyy = float(inertia_el.attrib.get("iyy", 1e-5))
                    inertial.izz = float(inertia_el.attrib.get("izz", 1e-5))
                    inertial.ixy = float(inertia_el.attrib.get("ixy", 0.0))
                    inertial.ixz = float(inertia_el.attrib.get("ixz", 0.0))
                    inertial.iyz = float(inertia_el.attrib.get("iyz", 0.0))
                link.inertial = inertial
            else:
                link.inertial = Inertial(is_placeholder=True)
            model.links[lname] = link

        # joints: tolerate duplicate names by disambiguating on load
        seen_names: dict[str, int] = {}
        for joint_el in root.findall("joint"):
            raw_name = joint_el.attrib["name"]
            jtype = joint_el.attrib.get("type", "fixed")
            parent = joint_el.find("parent").attrib["link"]
            child = joint_el.find("child").attrib["link"]

            name = raw_name
            if raw_name in seen_names:
                seen_names[raw_name] += 1
                name = f"{raw_name}__dup{seen_names[raw_name]}"
                model.warnings.append(
                    f"Joint name '{raw_name}' was reused by multiple joints (invalid URDF). "
                    f"Renamed this one to '{name}' -- rename it to something meaningful."
                )
            else:
                seen_names[raw_name] = 0

            joint = Joint(name=name, joint_type=jtype, parent=parent, child=child)
            o = joint_el.find("origin")
            if o is not None:
                joint.origin_xyz = tuple(_floats(o.attrib.get("xyz", ""), 3))
                joint.origin_rpy = tuple(_floats(o.attrib.get("rpy", ""), 3))
            ax = joint_el.find("axis")
            if ax is not None:
                joint.axis = tuple(normalize(_floats(ax.attrib.get("xyz", "0 0 1"), 3)).tolist())
            limit = joint_el.find("limit")
            if limit is not None:
                joint.lower = float(limit.attrib.get("lower", 0.0))
                joint.upper = float(limit.attrib.get("upper", 0.0))
                joint.effort = float(limit.attrib.get("effort", 10.0))
                joint.velocity = float(limit.attrib.get("velocity", 1.0))

            for endpoint in (parent, child):
                if endpoint not in model.links:
                    model.links[endpoint] = Link(name=endpoint, is_placeholder=True)
                    model.warnings.append(
                        f"Link '{endpoint}' was referenced by joint '{raw_name}' but never "
                        f"defined in the file. Created it as an empty placeholder link -- "
                        f"assign it a mesh in the editor."
                    )
            model.joints[name] = joint

        # detect disconnected components (links never a joint's child == roots)
        child_links = {j.child for j in model.joints.values()}
        roots = [l for l in model.links if l not in child_links]
        if len(roots) > 1:
            model.warnings.append(
                f"Found {len(roots)} disconnected root links: {', '.join(sorted(roots))}. "
                f"These are not connected to each other by any joint. If they should be "
                f"one robot, add joints between them in the editor."
            )
        return model

    # ------------------------------------------------------------------ #
    # structure queries
    # ------------------------------------------------------------------ #
    def roots(self) -> list[str]:
        child_links = {j.child for j in self.joints.values()}
        return [l for l in self.links if l not in child_links]

    def children_of(self, link_name: str) -> list[Joint]:
        return [j for j in self.joints.values() if j.parent == link_name]

    def joint_for_child(self, link_name: str) -> Joint | None:
        for j in self.joints.values():
            if j.child == link_name:
                return j
        return None

    # ------------------------------------------------------------------ #
    # forward kinematics
    # ------------------------------------------------------------------ #
    def forward_kinematics(self, angle_overrides: dict[str, float] | None = None) -> dict[str, np.ndarray]:
        """Returns {link_name: 4x4 world matrix of the LINK frame}."""
        angle_overrides = angle_overrides or {}
        world: dict[str, np.ndarray] = {}

        def visit(link_name: str, parent_world: np.ndarray):
            world[link_name] = parent_world
            for j in self.children_of(link_name):
                origin_T = origin_to_matrix(j.origin_xyz, j.origin_rpy)
                if j.joint_type in ("revolute", "continuous"):
                    angle = angle_overrides.get(j.name, j.test_angle)
                    from geometry_utils import axis_angle_matrix
                    R = axis_angle_matrix(j.axis, angle)
                    joint_T = np.eye(4)
                    joint_T[:3, :3] = R
                    child_world = parent_world @ origin_T @ joint_T
                elif j.joint_type == "prismatic":
                    d = angle_overrides.get(j.name, j.test_angle)
                    a = np.array(j.axis, dtype=float)
                    T = np.eye(4)
                    T[:3, 3] = a * d
                    child_world = parent_world @ origin_T @ T
                else:
                    child_world = parent_world @ origin_T
                visit(j.child, child_world)

        for r in self.roots():
            visit(r, np.eye(4))
        # any link somehow not visited (shouldn't happen) gets identity
        for lname in self.links:
            if lname not in world:
                world[lname] = np.eye(4)
        return world

    def mesh_world_matrix(self, link_name: str, link_world: np.ndarray) -> np.ndarray:
        link = self.links[link_name]
        return link_world @ origin_to_matrix(link.visual_xyz, link.visual_rpy)

    # ------------------------------------------------------------------ #
    # mutation helpers used by the editor
    # ------------------------------------------------------------------ #
    def add_link(self, name: str) -> Link:
        if name in self.links:
            raise ValueError(f"Link '{name}' already exists")
        link = Link(name=name, is_placeholder=True)
        self.links[name] = link
        return link

    def add_joint(self, name: str, joint_type: str, parent: str, child: str) -> Joint:
        if name in self.joints:
            raise ValueError(f"Joint '{name}' already exists")
        if parent not in self.links or child not in self.links:
            raise ValueError("parent/child link must exist")
        # prevent creating a cycle / child already having a parent
        existing = self.joint_for_child(child)
        if existing is not None:
            raise ValueError(f"Link '{child}' already has a parent joint ('{existing.name}')")
        joint = Joint(name=name, joint_type=joint_type, parent=parent, child=child)
        self.joints[name] = joint
        return joint

    def remove_joint(self, name: str):
        self.joints.pop(name, None)

    def remove_link(self, name: str):
        # also drop any joint touching it
        for jname in [n for n, j in self.joints.items() if j.parent == name or j.child == name]:
            del self.joints[jname]
        self.links.pop(name, None)

    def rename_joint(self, old: str, new: str):
        if new in self.joints:
            raise ValueError(f"Joint '{new}' already exists")
        j = self.joints.pop(old)
        j.name = new
        self.joints[new] = j

    def rename_link(self, old: str, new: str):
        """Rename a link and update every joint that references it."""
        if old not in self.links:
            raise ValueError(f"Link '{old}' not found")
        if new in self.links:
            raise ValueError(f"Link '{new}' already exists")
        link = self.links.pop(old)
        link.name = new
        self.links[new] = link
        # Patch all joints that reference the old name
        for j in self.joints.values():
            if j.parent == old:
                j.parent = new
            if j.child == old:
                j.child = new

    # ------------------------------------------------------------------ #
    # serialization
    # ------------------------------------------------------------------ #
    def to_urdf_string(self) -> str:
        def f(x):
            return repr(float(x))

        def vec(v):
            return " ".join(f(c) for c in v)

        def a(s):
            return escape(s, {'"': "&quot;"})

        lines = ["<?xml version='1.0' encoding='utf-8'?>", f'<robot name="{a(self.name)}">']
        for link in self.links.values():
            lines.append(f'    <link name="{a(link.name)}">')
            it = link.inertial
            lines.append('        <inertial>')
            lines.append(f'            <origin xyz="{vec(it.origin_xyz)}" rpy="{vec(it.origin_rpy)}" />')
            lines.append(f'            <mass value="{f(it.mass)}" />')
            lines.append(f'            <inertia ixx="{f(it.ixx)}" iyy="{f(it.iyy)}" izz="{f(it.izz)}" '
                         f'ixy="{f(it.ixy)}" iyz="{f(it.iyz)}" ixz="{f(it.ixz)}" />')
            lines.append('        </inertial>')
            if link.geom.mesh_filename:
                for tag in ("visual", "collision"):
                    lines.append(f'        <{tag} name="{a(link.name)}_{tag}">')
                    lines.append(f'            <origin xyz="{vec(link.visual_xyz)}" rpy="{vec(link.visual_rpy)}" />')
                    lines.append('            <geometry>')
                    lines.append(f'                <mesh filename="{a(link.geom.mesh_filename)}" scale="{vec(link.geom.scale)}" />')
                    lines.append('            </geometry>')
                    lines.append(f'        </{tag}>')
            lines.append('    </link>')
        for joint in self.joints.values():
            lines.append(f'    <joint name="{a(joint.name)}" type="{joint.joint_type}">')
            lines.append(f'        <origin xyz="{vec(joint.origin_xyz)}" rpy="{vec(joint.origin_rpy)}" />')
            lines.append(f'        <parent link="{a(joint.parent)}" />')
            lines.append(f'        <child link="{a(joint.child)}" />')
            if joint.joint_type in ("revolute", "continuous", "prismatic"):
                lines.append(f'        <axis xyz="{vec(joint.axis)}" />')
            if joint.joint_type in ("revolute", "prismatic"):
                lines.append(f'        <limit lower="{f(joint.lower)}" upper="{f(joint.upper)}" '
                             f'effort="{f(joint.effort)}" velocity="{f(joint.velocity)}" />')
            elif joint.joint_type == "continuous":
                # no lower/upper for continuous, but effort/velocity still apply (and would be lost otherwise)
                lines.append(f'        <limit effort="{f(joint.effort)}" velocity="{f(joint.velocity)}" />')
            lines.append('    </joint>')
        lines.append('</robot>')
        return "\n".join(lines)

    def save(self, path: str, copy_meshes: bool = True, transform=None):
        """Write the URDF to *path*.

        If *copy_meshes* is True (the default) and a link has a resolved STL
        path on disk, that STL is copied into a ``meshes/`` subdirectory next
        to the URDF, and the link's mesh_filename is updated to the relative
        ``meshes/<basename>.stl`` path so the saved URDF is self-contained.
        *transform* (urdf_text -> text) lets other formats reuse this, e.g. xacro.
        """
        if copy_meshes:
            out_dir = os.path.dirname(os.path.abspath(path))
            meshes_dir = os.path.join(out_dir, "meshes")
            os.makedirs(meshes_dir, exist_ok=True)
            for link in self.links.values():
                if link.geom.resolved_path and os.path.isfile(link.geom.resolved_path):
                    basename = os.path.basename(link.geom.resolved_path)
                    dest = os.path.join(meshes_dir, basename)
                    if os.path.abspath(link.geom.resolved_path) != os.path.abspath(dest):
                        shutil.copy2(link.geom.resolved_path, dest)
                    # Always update the relative reference so the saved XML is correct
                    link.geom.mesh_filename = f"meshes/{basename}"
                    link.geom.resolved_path = dest
        text = self.to_urdf_string()
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(transform(text) if transform else text)
