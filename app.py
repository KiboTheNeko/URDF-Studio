#!/usr/bin/env python3
"""URDF Studio - a small Fusion360-style viewer/editor for URDF files.

Load a URDF (even a broken one - duplicate joint names, missing links, and
disconnected sub-trees are tolerated and flagged), assign STL meshes to
links, drag or numerically edit each joint's origin and rotation/translation
axis, preview joint motion live, add or delete joints/links to wire things
together, and export a clean, valid URDF.
"""
import sys
import os
import traceback
import logging
import logging.handlers
import numpy as np
from PyQt5 import QtWidgets, QtCore, QtGui
import pyvista as pv
from pyvistaqt import QtInteractor

from urdf_model import RobotModel, Link, Joint
from geometry_utils import origin_to_matrix, axis_angle_matrix, normalize, R_to_rpy
from validate import validate
from export_xacro import export_xacro
from export_webots import export_webots

# ---------------------------------------------------------------------------
# Logging: rotating file (1 MB max, 3 backups kept = auto-cleanup)
# ---------------------------------------------------------------------------
if getattr(sys, 'frozen', False):
    # Running as a PyInstaller/AppImage bundle — the bundle dir is read-only
    # (squashfs mount). Write logs to the user's local data directory instead.
    _LOG_DIR = os.path.join(os.path.expanduser("~"), ".local", "share", "urdf_studio")
    os.makedirs(_LOG_DIR, exist_ok=True)
    _LOG_PATH = os.path.join(_LOG_DIR, "urdf_studio.log")
else:
    _LOG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "urdf_studio.log")
_handler = logging.handlers.RotatingFileHandler(
    _LOG_PATH, maxBytes=1_000_000, backupCount=3, encoding="utf-8"
)
_handler.setFormatter(logging.Formatter(
    "%(asctime)s %(levelname)-8s %(funcName)s:%(lineno)d  %(message)s",
    datefmt="%H:%M:%S",
))
log = logging.getLogger("urdf_studio")
log.setLevel(logging.DEBUG)
log.addHandler(_handler)
# Also mirror WARNING+ to stderr so critical errors show in the terminal
_stderr = logging.StreamHandler(sys.stderr)
_stderr.setLevel(logging.WARNING)
_stderr.setFormatter(logging.Formatter("%(levelname)s %(funcName)s: %(message)s"))
log.addHandler(_stderr)
log.info("URDF Studio starting — log: %s", _LOG_PATH)

# ---------------------------------------------------------------------------
# Monkey-patch for a pyvista AffineWidget3D bug that surfaces on Python 3.14:
# In _move_callback, the deselect branch reads `self._axes_colors[index]` but
# `index` is only assigned inside an if/elif, so if _selected_actor is stale
# (neither in _arrows nor in _circles), Python 3.14 raises UnboundLocalError.
# Fix: guard the colour restore with a try/except so the actor is still
# deselected even when the index lookup fails.
# ---------------------------------------------------------------------------
def _patched_move_callback(self, interactor, _event):
    """Replacement for AffineWidget3D._move_callback — identical to the
    original except the deselect block is wrapped in try/except to handle
    the `index` UnboundLocalError on Python 3.14+."""
    import pyvista.plotting.affine_widget as _aw
    # Call the original method wrapped in a safety net for the deselect block.
    try:
        _aw.AffineWidget3D._move_callback_orig(self, interactor, _event)
    except (UnboundLocalError, IndexError):
        # Gracefully deselect without restoring the exact colour.
        self._selected_actor = None


try:
    import pyvista.plotting.affine_widget as _aw
    if not hasattr(_aw.AffineWidget3D, '_move_callback_orig'):
        _aw.AffineWidget3D._move_callback_orig = _aw.AffineWidget3D._move_callback
        _aw.AffineWidget3D._move_callback = _patched_move_callback
except Exception:
    pass  # Patch is best-effort; the warning is cosmetic if it fails.

JOINT_TYPES = ["fixed", "revolute", "continuous", "prismatic"]
AXIS_COLOR = (1.0, 0.25, 0.25)
PLACEHOLDER_COLOR = (0.55, 0.55, 0.6)


def dspin(minv=-1.0, maxv=1.0, step=0.001, decimals=6, value=0.0):
    w = QtWidgets.QDoubleSpinBox()
    w.setRange(minv, maxv)
    w.setSingleStep(step)
    w.setDecimals(decimals)
    w.setValue(value)
    w.setKeyboardTracking(False)
    return w


class Scene3D:
    """Owns all pyvista actors and knows how to refresh them from a RobotModel."""

    def __init__(self, plotter: QtInteractor):
        self.plotter = plotter
        self.link_actors: dict[str, object] = {}
        self.actor_to_link: dict[object, str] = {}  # reverse lookup: actor -> link_name
        self.link_has_mesh: dict[str, bool] = {}
        self.axis_arrow_actor = None
        self.axis_origin_actor = None
        self.gizmo = None
        self.gizmo_actor = None
        self.gizmo_target = None  # ("joint", name) or ("link", name)
        self.actor_under_gizmo: str | None = None  # link name whose actor the widget owns
        self.plotter.set_background("#2b2b2b")
        self.plotter.add_axes()
        self._add_floor_grid()
        # ---- Lighting for depth / surface-detail visibility ----
        # Two custom lights replace the default single headlight:
        #   - warm key light from upper-right gives directional shading
        #   - cool fill from lower-left softens harsh shadow areas
        # NOTE: do NOT call enable_ssao() here.  SSAO internally uses
        # vtkHardwareSelector to gather depth info; on high-poly STL scenes
        # this triggers the selector's 16 M-cell limit which permanently
        # corrupts the hardware selector state and breaks all subsequent
        # mesh picking.
        try:
            self.plotter.add_light(pv.Light(
                position=(2, -2, 4), focal_point=(0, 0, 0),
                color="#fff4e0", intensity=0.85,
            ))
            self.plotter.add_light(pv.Light(
                position=(-3, 3, -1), focal_point=(0, 0, 0),
                color="#c0d0ff", intensity=0.35,
            ))
        except Exception:
            pass

    def _add_floor_grid(self):
        # A fixed-size reference grid. SetUseBounds(False) keeps it from ever
        # skewing reset_camera()/auto-framing regardless of the robot's scale.
        grid = pv.Plane(i_size=1.0, j_size=1.0, i_resolution=10, j_resolution=10)
        actor = self.plotter.add_mesh(grid, style="wireframe", color="#4a4a4a",
                                       opacity=0.5, pickable=False, name="floor_grid")
        try:
            actor.SetUseBounds(False)
        except Exception:
            pass

    def clear(self):
        self.plotter.clear()
        self.plotter.set_background("#2b2b2b")
        self.plotter.add_axes()
        self._add_floor_grid()
        self.link_actors.clear()
        self.actor_to_link.clear()
        self.link_has_mesh.clear()
        self.axis_arrow_actor = None
        self.axis_origin_actor = None
        self.actor_under_gizmo = None
        self._remove_gizmo()


    def _remove_gizmo(self):
        if self.gizmo is not None:
            try:
                self.gizmo.remove()
            except Exception:
                try:
                    self.gizmo.EnabledOff()
                except Exception:
                    pass
            self.gizmo = None
        if self.gizmo_actor is not None:
            try:
                self.plotter.remove_actor(self.gizmo_actor)
            except Exception:
                pass
            self.gizmo_actor = None
        self.gizmo_target = None
        self.actor_under_gizmo = None

    def rebuild_actors(self, model: RobotModel):
        """(Re)create one actor per link. Call this when meshes are (re)assigned
        or links are added/removed - NOT on every small edit (see refresh_transforms)."""
        for name in list(self.link_actors.keys()):
            if name not in model.links:
                old_actor = self.link_actors.pop(name)
                self.actor_to_link.pop(old_actor, None)
                self.plotter.remove_actor(old_actor)
                self.link_has_mesh.pop(name, None)

        for name, link in model.links.items():
            want_mesh = bool(link.geom.resolved_path)
            have_actor = name in self.link_actors
            have_mesh = self.link_has_mesh.get(name, False)
            if have_actor and have_mesh == want_mesh:
                continue  # nothing changed for this link
            if have_actor:
                old_actor = self.link_actors.pop(name)
                self.actor_to_link.pop(old_actor, None)
                self.plotter.remove_actor(old_actor)
                self.link_has_mesh.pop(name, None)

            if want_mesh:
                try:
                    mesh = pv.read(link.geom.resolved_path)
                except Exception as e:
                    QtWidgets.QMessageBox.warning(None, "Mesh load failed", f"{name}: {e}")
                    mesh = pv.Cube().scale((0.02, 0.02, 0.02), inplace=False)
                    want_mesh = False
                # Slightly warm light grey — readable against the dark background.
                # show_edges draws face boundaries so surface detail is visible
                # without textures.  specular gives sharp highlights that reveal
                # surface curvature.  NO pbr=True — PBR uses a different VTK
                # rendering pipeline that breaks vtkOpenGLHardwareSelector picking.
                actor = self.plotter.add_mesh(
                    mesh,
                    color="#dcdce8",
                    smooth_shading=True,
                    show_edges=True,
                    edge_color="#55556a",
                    line_width=0.6,
                    specular=0.6,
                    specular_power=25,
                    ambient=0.15,
                    diffuse=0.8,
                    pickable=True,
                    name=f"link_{name}",
                )
            else:
                mesh = pv.Cube().scale((0.015, 0.015, 0.015), inplace=False)  # 1.5cm placeholder box, in meters (scene is meter-scale)
                actor = self.plotter.add_mesh(mesh, color=PLACEHOLDER_COLOR, opacity=0.45,
                                              pickable=True, name=f"link_{name}")
            self.link_actors[name] = actor
            self.actor_to_link[actor] = name
            self.link_has_mesh[name] = want_mesh

    def refresh_transforms(self, model: RobotModel, selected_joint: str | None):
        fk = model.forward_kinematics()
        for name, link in model.links.items():
            actor = self.link_actors.get(name)
            if actor is None:
                continue
            # Skip the actor the gizmo widget is currently controlling —
            # writing user_matrix here would fight the widget mid-drag.
            if name == self.actor_under_gizmo:
                continue
            world = model.mesh_world_matrix(name, fk[name]) if self.link_has_mesh[name] else fk[name]
            S = np.eye(4)
            if self.link_has_mesh[name]:
                sx, sy, sz = link.geom.scale
                S[0, 0], S[1, 1], S[2, 2] = sx, sy, sz
            actor.user_matrix = world @ S

        # axis/origin overlay for the selected joint
        if self.axis_arrow_actor is not None:
            self.plotter.remove_actor(self.axis_arrow_actor)
            self.axis_arrow_actor = None
        if self.axis_origin_actor is not None:
            self.plotter.remove_actor(self.axis_origin_actor)
            self.axis_origin_actor = None

        if selected_joint and selected_joint in model.joints:
            j = model.joints[selected_joint]
            if j.parent in fk:
                origin_world = fk[j.parent] @ origin_to_matrix(j.origin_xyz, j.origin_rpy)
                p = origin_world[:3, 3]
                sphere = pv.Sphere(radius=0.006, center=(0, 0, 0))  # 6mm, scene is meter-scale
                self.axis_origin_actor = self.plotter.add_mesh(sphere, color="yellow", name="axis_origin")
                self.axis_origin_actor.position = tuple(p)
                try:
                    self.axis_origin_actor.SetUseBounds(False)
                except Exception:
                    pass
                if j.joint_type in ("revolute", "continuous", "prismatic"):
                    world_axis = normalize(origin_world[:3, :3] @ np.array(j.axis))
                    length = 0.06  # 6cm, scene is meter-scale
                    arrow = pv.Arrow(start=(0, 0, 0), direction=tuple(world_axis), scale=length)
                    self.axis_arrow_actor = self.plotter.add_mesh(arrow, color=AXIS_COLOR, name="axis_arrow")
                    try:
                        self.axis_arrow_actor.SetUseBounds(False)
                    except Exception:
                        pass
                    self.axis_arrow_actor.position = tuple(p)
        self.plotter.render()

    # ---------------- drag gizmo ---------------------- #
    def attach_gizmo(self, model, kind, name, on_change_callback,
                     release_callback=None):
        """Attach a sphere-handle drag gizmo at the joint/link-offset origin.

        The sphere starts with user_matrix = eye, so the widget's matrix IS the
        cumulative delta from drag start.  Callers should apply that delta to the
        original joint world matrix (captured once at drag start) rather than
        compounding relative to the current model state.

        Parameters
        ----------
        on_change_callback(user_matrix, pivot):
            Called on every interact (mouse-move-while-pressed) event.
        release_callback(user_matrix, pivot):
            If provided, called on mouse-button-release instead of
            on_change_callback.  Use this for final commit + cleanup.
        """
        self._remove_gizmo()
        fk = model.forward_kinematics()
        if kind == "joint":
            j = model.joints[name]
            if j.parent not in fk:
                return
            world = fk[j.parent] @ origin_to_matrix(j.origin_xyz, j.origin_rpy)
        else:
            if name not in fk:
                return
            link = model.links[name]
            world = fk[name] @ origin_to_matrix(link.visual_xyz, link.visual_rpy)
        p = tuple(world[:3, 3])

        # Size the sphere to 5 % of the robot's world-space bounding extent,
        # clamped to [3 cm, 8 cm].  The widget scale=1.0 makes the translate /
        # rotate handles roughly 3.5 × the sphere radius — comfortably clickable.
        try:
            bounds_list = [a.GetBounds() for a in self.link_actors.values() if a]
            extents = [
                max(abs(b[1]-b[0]), abs(b[3]-b[2]), abs(b[5]-b[4]))
                for b in bounds_list if b
            ]
            robot_extent = max(extents) if extents else 0.5
            r = max(0.03, min(0.08, 0.05 * robot_extent))
        except Exception:
            r = 0.04

        marker = pv.Sphere(radius=r, center=(0, 0, 0))
        actor = self.plotter.add_mesh(
            marker, color="#ffdd33", opacity=0.35,
            pickable=False, name="gizmo_marker",
        )
        try:
            actor.SetUseBounds(False)
        except Exception:
            pass
        actor.position = p
        self.gizmo_actor = actor
        self.actor_under_gizmo = None  # sphere is not in link_actors; refresh is fine

        _actual_release_cb = release_callback if release_callback is not None else on_change_callback

        def _on_interact(user_matrix):
            try:
                on_change_callback(np.array(user_matrix), p)
            except Exception:
                traceback.print_exc()

        def _on_release(user_matrix):
            try:
                _actual_release_cb(np.array(user_matrix), p)
            except Exception:
                traceback.print_exc()

        try:
            widget = self.plotter.add_affine_transform_widget(
                actor,
                origin=p,
                scale=1.0,          # handles ~3.5 × sphere radius — clearly visible
                interact_callback=_on_interact,
                release_callback=_on_release,
            )
            # The widget uses _actor_length to scale mouse-translation sensitivity.
            # Because our actor is a tiny sphere, translation feels extremely sluggish.
            # We override it here to match the scale of the robot itself.
            widget._actor_length = robot_extent
        except Exception:
            traceback.print_exc()
            widget = None
        self.gizmo = widget
        self.gizmo_target = (kind, name)


class LinkPanel(QtWidgets.QWidget):
    changed = QtCore.pyqtSignal()
    structure_changed = QtCore.pyqtSignal()   # emitted after a link rename
    request_assign_mesh = QtCore.pyqtSignal(str)
    request_gizmo = QtCore.pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.link: Link | None = None
        self.model = None          # set by MainWindow so _on_rename can call rename_link
        self._building = False
        layout = QtWidgets.QVBoxLayout(self)

        # Editable link name at the top (same UX as JointPanel)
        name_row = QtWidgets.QFormLayout()
        self.name_edit = QtWidgets.QLineEdit()
        self.name_edit.setPlaceholderText("link name")
        self.name_edit.editingFinished.connect(self._on_rename)
        name_row.addRow("<b>Link name:</b>", self.name_edit)
        layout.addLayout(name_row)

        self.mesh_label = QtWidgets.QLabel("(no mesh)")
        self.mesh_label.setWordWrap(True)
        assign_btn = QtWidgets.QPushButton("Assign / replace mesh (.stl)...")
        assign_btn.clicked.connect(lambda: self.request_assign_mesh.emit(self.link.name if self.link else ""))
        layout.addWidget(self.mesh_label)
        layout.addWidget(assign_btn)

        form = QtWidgets.QFormLayout()
        self.spins = {}
        for key, label, is_angle in [
            ("vx", "mesh x (m)", False), ("vy", "mesh y (m)", False), ("vz", "mesh z (m)", False),
            ("vroll", "mesh roll", True), ("vpitch", "mesh pitch", True), ("vyaw", "mesh yaw", True),
        ]:
            lim = 3.2 if is_angle else 1.0
            s = dspin(-lim, lim, 0.0005 if not is_angle else 0.001)
            s.valueChanged.connect(self._on_edit)
            form.addRow(label, s)
            self.spins[key] = s
        layout.addLayout(form)

        gizmo_btn = QtWidgets.QPushButton("Drag this mesh's offset in 3D (experimental)")
        gizmo_btn.clicked.connect(lambda: self.request_gizmo.emit(self.link.name if self.link else ""))
        layout.addWidget(gizmo_btn)

        layout.addWidget(QtWidgets.QLabel("<b>Mass / inertia</b>"))
        iform = QtWidgets.QFormLayout()
        self.mass_spin = dspin(0.0001, 500.0, 0.001, value=0.05)
        self.mass_spin.valueChanged.connect(self._on_edit)
        iform.addRow("mass (kg)", self.mass_spin)
        self.inertia_spins = {}
        for k in ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"]:
            s = dspin(-10.0, 10.0, 1e-6, decimals=9)
            s.valueChanged.connect(self._on_edit)
            iform.addRow(k, s)
            self.inertia_spins[k] = s
        layout.addLayout(iform)
        self.placeholder_note = QtWidgets.QLabel("")
        self.placeholder_note.setStyleSheet("color:#e0a92e;")
        self.placeholder_note.setWordWrap(True)
        layout.addWidget(self.placeholder_note)
        layout.addStretch(1)

    def set_link(self, link: Link | None):
        self.link = link
        self._building = True
        if link is None:
            self.name_edit.setText("")
            self.name_edit.setEnabled(False)
        else:
            self.name_edit.setText(link.name)
            self.name_edit.setEnabled(True)
            self.mesh_label.setText(link.geom.resolved_path or link.geom.mesh_filename or "(no mesh assigned)")
            vals = dict(zip(["vx", "vy", "vz"], link.visual_xyz))
            vals.update(dict(zip(["vroll", "vpitch", "vyaw"], link.visual_rpy)))
            for k, v in vals.items():
                self.spins[k].setValue(v)
            self.mass_spin.setValue(link.inertial.mass)
            for k in self.inertia_spins:
                self.inertia_spins[k].setValue(getattr(link.inertial, k))
            self.placeholder_note.setText(
                "This link had no mesh/mass data in the source file (auto-created placeholder). "
                "Assign a mesh and set real mass/inertia before using this in simulation."
                if link.is_placeholder or link.inertial.is_placeholder else ""
            )
        self._building = False

    def _on_edit(self, *_):
        if self._building or self.link is None:
            return
        self.link.visual_xyz = (self.spins["vx"].value(), self.spins["vy"].value(), self.spins["vz"].value())
        self.link.visual_rpy = (self.spins["vroll"].value(), self.spins["vpitch"].value(), self.spins["vyaw"].value())
        self.link.inertial.mass = self.mass_spin.value()
        for k, s in self.inertia_spins.items():
            setattr(self.link.inertial, k, s.value())
        self.changed.emit()

    def _on_rename(self):
        if self._building or self.link is None or self.model is None:
            return
        new_name = self.name_edit.text().strip()
        if not new_name or new_name == self.link.name:
            return
        try:
            old_name = self.link.name
            self.model.rename_link(old_name, new_name)
            self.structure_changed.emit()
        except ValueError as e:
            QtWidgets.QMessageBox.warning(self, "Rename failed", str(e))
            self.name_edit.setText(self.link.name)


class JointPanel(QtWidgets.QWidget):
    changed = QtCore.pyqtSignal()
    structure_changed = QtCore.pyqtSignal()
    request_gizmo = QtCore.pyqtSignal(str)
    angle_preview_changed = QtCore.pyqtSignal()

    def __init__(self, get_link_names):
        super().__init__()
        self.get_link_names = get_link_names
        self.joint: Joint | None = None
        self.model: RobotModel | None = None
        self._building = False
        layout = QtWidgets.QVBoxLayout(self)

        self.title = QtWidgets.QLabel("<b>Joint</b>")
        layout.addWidget(self.title)

        form = QtWidgets.QFormLayout()
        self.name_edit = QtWidgets.QLineEdit()
        self.name_edit.editingFinished.connect(self._on_rename)
        form.addRow("name", self.name_edit)

        self.type_combo = QtWidgets.QComboBox()
        self.type_combo.addItems(JOINT_TYPES)
        self.type_combo.currentTextChanged.connect(self._on_type_changed)
        form.addRow("type", self.type_combo)

        self.parent_combo = QtWidgets.QComboBox()
        self.parent_combo.currentTextChanged.connect(self._on_reparent)
        form.addRow("parent link", self.parent_combo)

        self.child_combo = QtWidgets.QComboBox()
        self.child_combo.currentTextChanged.connect(self._on_rechild)
        form.addRow("child link", self.child_combo)
        layout.addLayout(form)

        layout.addWidget(QtWidgets.QLabel("<b>Origin</b> (transform from parent link to this joint's frame)"))
        oform = QtWidgets.QFormLayout()
        self.origin_spins = {}
        for key, label, is_angle in [
            ("x", "x (m)", False), ("y", "y (m)", False), ("z", "z (m)", False),
            ("roll", "roll", True), ("pitch", "pitch", True), ("yaw", "yaw", True),
        ]:
            lim = 3.2 if is_angle else 1.0
            s = dspin(-lim, lim, 0.0005 if not is_angle else 0.001)
            s.valueChanged.connect(self._on_edit)
            oform.addRow(label, s)
            self.origin_spins[key] = s
        layout.addLayout(oform)

        gizmo_btn = QtWidgets.QPushButton("Drag this joint's origin in 3D (experimental)")
        gizmo_btn.clicked.connect(lambda: self.request_gizmo.emit(self.joint.name if self.joint else ""))
        layout.addWidget(gizmo_btn)

        self.axis_group = QtWidgets.QGroupBox("Axis (unit vector, in the joint's origin frame)")
        aform = QtWidgets.QFormLayout(self.axis_group)
        self.axis_spins = {}
        for k in ["ax", "ay", "az"]:
            s = dspin(-1.0, 1.0, 0.0001, decimals=6)
            s.valueChanged.connect(self._on_edit)
            aform.addRow(k, s)
            self.axis_spins[k] = s
        snap_row = QtWidgets.QHBoxLayout()
        for label, vec in [("X", (1, 0, 0)), ("Y", (0, 1, 0)), ("Z", (0, 0, 1)),
                            ("-X", (-1, 0, 0)), ("-Y", (0, -1, 0)), ("-Z", (0, 0, -1))]:
            b = QtWidgets.QPushButton(label)
            b.setMaximumWidth(36)
            b.clicked.connect(lambda _, v=vec: self._snap_axis(v))
            snap_row.addWidget(b)
        aform.addRow("snap to:", self._wrap(snap_row))
        layout.addWidget(self.axis_group)

        self.limit_group = QtWidgets.QGroupBox("Limits")
        lform = QtWidgets.QFormLayout(self.limit_group)
        self.limit_spins = {}
        for k, lo, hi, dv in [("lower", -6.3, 6.3, 0.0), ("upper", -6.3, 6.3, 0.0),
                               ("effort", 0.0, 1000.0, 10.0), ("velocity", 0.0, 100.0, 1.0)]:
            s = dspin(lo, hi, 0.01, value=dv)
            s.valueChanged.connect(self._on_edit)
            lform.addRow(k, s)
            self.limit_spins[k] = s
        layout.addWidget(self.limit_group)

        layout.addWidget(QtWidgets.QLabel("<b>Preview motion</b> (does not get saved into the URDF)"))
        prow = QtWidgets.QHBoxLayout()
        self.angle_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.angle_slider.setRange(-314, 314)
        self.angle_slider.valueChanged.connect(self._on_test_angle)
        self.angle_readout = QtWidgets.QLabel("0.00")
        prow.addWidget(self.angle_slider)
        prow.addWidget(self.angle_readout)
        layout.addLayout(prow)

        layout.addStretch(1)

    def _wrap(self, layout):
        w = QtWidgets.QWidget()
        w.setLayout(layout)
        return w

    def set_model(self, model: RobotModel):
        self.model = model

    def set_joint(self, joint: Joint | None):
        self.joint = joint
        self._building = True
        names = self.get_link_names()
        for combo in (self.parent_combo, self.child_combo):
            combo.clear()
            combo.addItems(names)
        if joint is None:
            self.title.setText("<b>No joint selected</b>")
        else:
            self.title.setText(f"<b>Joint:</b> {joint.name}")
            self.name_edit.setText(joint.name)
            self.type_combo.setCurrentText(joint.joint_type)
            self.parent_combo.setCurrentText(joint.parent)
            self.child_combo.setCurrentText(joint.child)
            for k, v in zip(["x", "y", "z"], joint.origin_xyz):
                self.origin_spins[k].setValue(v)
            for k, v in zip(["roll", "pitch", "yaw"], joint.origin_rpy):
                self.origin_spins[k].setValue(v)
            for k, v in zip(["ax", "ay", "az"], joint.axis):
                self.axis_spins[k].setValue(v)
            self.limit_spins["lower"].setValue(joint.lower)
            self.limit_spins["upper"].setValue(joint.upper)
            self.limit_spins["effort"].setValue(joint.effort)
            self.limit_spins["velocity"].setValue(joint.velocity)
            movable = joint.joint_type in ("revolute", "continuous", "prismatic")
            self.axis_group.setVisible(movable)
            self.limit_group.setVisible(joint.joint_type in ("revolute", "prismatic"))
            self.angle_slider.setEnabled(movable)
            self.angle_slider.setValue(int(joint.test_angle * 100))
        self._building = False

    def _snap_axis(self, vec):
        if self.joint is None:
            return
        self.axis_spins["ax"].setValue(vec[0])
        self.axis_spins["ay"].setValue(vec[1])
        self.axis_spins["az"].setValue(vec[2])

    def _on_rename(self):
        if self._building or self.joint is None or self.model is None:
            return
        new_name = self.name_edit.text().strip()
        if not new_name or new_name == self.joint.name:
            return
        try:
            self.model.rename_joint(self.joint.name, new_name)
            self.structure_changed.emit()
        except ValueError as e:
            QtWidgets.QMessageBox.warning(self, "Rename failed", str(e))
            self.name_edit.setText(self.joint.name)

    def _on_type_changed(self, text):
        if self._building or self.joint is None:
            return
        self.joint.joint_type = text
        movable = text in ("revolute", "continuous", "prismatic")
        self.axis_group.setVisible(movable)
        self.limit_group.setVisible(text in ("revolute", "prismatic"))
        self.angle_slider.setEnabled(movable)
        self.changed.emit()

    def _on_reparent(self, text):
        if self._building or self.joint is None or not text:
            return
        self.joint.parent = text
        self.structure_changed.emit()

    def _on_rechild(self, text):
        if self._building or self.joint is None or not text:
            return
        other = self.model.joint_for_child(text)
        if other is not None and other is not self.joint:
            QtWidgets.QMessageBox.warning(
                self, "Can't reparent",
                f"'{text}' already has a parent joint ('{other.name}'). "
                f"A link can only have one parent joint."
            )
            self._building = True
            self.child_combo.setCurrentText(self.joint.child)
            self._building = False
            return
        self.joint.child = text
        self.structure_changed.emit()

    def _on_edit(self, *_):
        if self._building or self.joint is None:
            return
        j = self.joint
        j.origin_xyz = tuple(self.origin_spins[k].value() for k in ["x", "y", "z"])
        j.origin_rpy = tuple(self.origin_spins[k].value() for k in ["roll", "pitch", "yaw"])
        axis = np.array([self.axis_spins[k].value() for k in ["ax", "ay", "az"]])
        j.axis = tuple(normalize(axis).tolist())
        j.lower = self.limit_spins["lower"].value()
        j.upper = self.limit_spins["upper"].value()
        j.effort = self.limit_spins["effort"].value()
        j.velocity = self.limit_spins["velocity"].value()
        self.changed.emit()

    def _on_test_angle(self, v):
        if self.joint is None:
            return
        self.joint.test_angle = v / 100.0
        self.angle_readout.setText(f"{self.joint.test_angle:.2f}")
        self.angle_preview_changed.emit()


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("URDF Studio")
        self.resize(1500, 950)
        self.model = RobotModel()
        self.mesh_search_dirs: list[str] = []

        splitter = QtWidgets.QSplitter()
        self.setCentralWidget(splitter)

        # ---- left: tree + structure buttons ----
        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        self.tree = QtWidgets.QTreeWidget()
        self.tree.setHeaderLabels(["Links / Joints"])
        self.tree.itemSelectionChanged.connect(self._on_tree_selection)
        lv.addWidget(self.tree)

        btn_row1 = QtWidgets.QHBoxLayout()
        add_joint_btn = QtWidgets.QPushButton("Add joint...")
        add_joint_btn.clicked.connect(self._add_joint_dialog)
        add_link_btn = QtWidgets.QPushButton("Add empty link...")
        add_link_btn.clicked.connect(self._add_link_dialog)
        btn_row1.addWidget(add_joint_btn)
        btn_row1.addWidget(add_link_btn)
        lv.addLayout(btn_row1)
        del_btn = QtWidgets.QPushButton("Delete selected")
        del_btn.clicked.connect(self._delete_selected)
        lv.addWidget(del_btn)

        self.warnings_box = QtWidgets.QTextEdit()
        self.warnings_box.setReadOnly(True)
        self.warnings_box.setMaximumHeight(160)
        self.warnings_box.setStyleSheet("color:#e0a92e; background:#1e1e1e;")
        lv.addWidget(QtWidgets.QLabel("Load / structure warnings:"))
        lv.addWidget(self.warnings_box)
        splitter.addWidget(left)

        # ---- center: 3D view ----
        self.plotter = QtInteractor()
        splitter.addWidget(self.plotter)
        self.scene = Scene3D(self.plotter)
        self._drag_in_progress = False  # True while a mesh-drag gizmo is active
        self._pick_observer_id = None   # VTK observer id (if installed)

        # ---- right: property panels ----
        right = QtWidgets.QWidget()
        rv = QtWidgets.QVBoxLayout(right)
        self.stack = QtWidgets.QStackedWidget()
        self.empty_panel = QtWidgets.QLabel(
            "Select a link or joint on the left,\nor click a mesh in the 3D view."
        )
        self.empty_panel.setAlignment(QtCore.Qt.AlignCenter)
        self.link_panel = LinkPanel()
        self.joint_panel = JointPanel(self._link_names)
        self.stack.addWidget(self.empty_panel)
        self.stack.addWidget(self.link_panel)
        self.stack.addWidget(self.joint_panel)
        rv.addWidget(self.stack)

        self.link_panel.changed.connect(self._on_model_edited)
        self.link_panel.request_assign_mesh.connect(self._assign_mesh)
        self.link_panel.request_gizmo.connect(lambda name: self._attach_gizmo("link", name))
        self.link_panel.structure_changed.connect(self._on_structure_changed)
        self.joint_panel.changed.connect(self._on_model_edited)
        self.joint_panel.structure_changed.connect(self._on_structure_changed)
        self.joint_panel.request_gizmo.connect(lambda name: self._attach_gizmo("joint", name))
        self.joint_panel.angle_preview_changed.connect(self._on_angle_preview)

        splitter.addWidget(right)
        splitter.setSizes([320, 900, 420])

        self._build_menu()
        # Enable left-click mesh picking for click-to-select.  Must be called
        # after self.plotter and self.scene are constructed.
        self._enable_mesh_picking()
        self.statusBar().showMessage(
            "Ready. Open a URDF to begin. Click a mesh in the 3D view to select it."
        )

    # ------------------------------------------------------------------ #
    def _build_menu(self):
        m = self.menuBar().addMenu("&File")
        open_act = m.addAction("Open URDF...")
        open_act.triggered.connect(self._open_urdf)
        load_meshes_act = m.addAction("Auto-match meshes from folder...")
        load_meshes_act.triggered.connect(self._auto_match_meshes)
        save_act = m.addAction("Save URDF as...")
        save_act.triggered.connect(self._save_urdf)
        m.addAction("Export Xacro...").triggered.connect(self._export_xacro)
        m.addAction("Export Webots PROTO...").triggered.connect(self._export_webots)
        m.addAction("Validate").triggered.connect(self._validate)
        m.addSeparator()
        quit_act = m.addAction("Quit")
        quit_act.triggered.connect(self.close)

    # ------------------------------------------------------------------ #
    def _link_names(self):
        return sorted(self.model.links.keys())

    def _open_urdf(self, checked=False, path=None):
        if not path:
            path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Open URDF", "", "URDF files (*.urdf *.xml)")
        if not path:
            return
        try:
            self.model = RobotModel.from_urdf_file(path)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Failed to parse URDF", str(e))
            return
        self.joint_panel.set_model(self.model)
        self.link_panel.model = self.model
        self.warnings_box.setPlainText("\n".join(f"* {w}" for w in self.model.warnings) or "(none)")
        self._rebuild_tree()
        self.scene.clear()
        self.scene.rebuild_actors(self.model)
        self.scene.refresh_transforms(self.model, None)
        self.plotter.reset_camera()
        self.statusBar().showMessage(
            f"Loaded {len(self.model.links)} links, {len(self.model.joints)} joints, "
            f"{len(self.model.warnings)} issue(s) flagged."
        )

    def _auto_match_meshes(self):
        folder = QtWidgets.QFileDialog.getExistingDirectory(self, "Folder containing .stl files")
        if not folder:
            return
        stl_files = {}
        for fn in os.listdir(folder):
            if fn.lower().endswith(".stl"):
                stl_files[os.path.splitext(fn)[0].lower()] = os.path.join(folder, fn)
        matched, missing = [], []
        for name, link in self.model.links.items():
            key = name.lower()
            if key in stl_files:
                link.geom.resolved_path = stl_files[key]
                if not link.geom.mesh_filename:
                    link.geom.mesh_filename = f"meshes/{os.path.basename(stl_files[key])}"
                matched.append(name)
            elif not link.geom.resolved_path:
                missing.append(name)
        self.scene.rebuild_actors(self.model)
        self.scene.refresh_transforms(self.model, self._current_joint_name())
        self.plotter.reset_camera()
        self._rebuild_tree()
        msg = f"Matched {len(matched)} link(s) by exact filename."
        if missing:
            msg += f" Still no mesh: {', '.join(missing)}."
        self.statusBar().showMessage(msg)
        QtWidgets.QMessageBox.information(self, "Auto-match result", msg)

    def _assign_mesh(self, link_name: str):
        if not link_name:
            return
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, f"Choose mesh for {link_name}", "", "STL files (*.stl)")
        if not path:
            return
        link = self.model.links[link_name]
        link.geom.resolved_path = path
        link.geom.mesh_filename = f"meshes/{os.path.basename(path)}"
        self.scene.rebuild_actors(self.model)
        self.scene.refresh_transforms(self.model, self._current_joint_name())
        self.plotter.reset_camera()
        self.link_panel.set_link(link)
        self._rebuild_tree()

    def _save_urdf(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save URDF as", "robot.urdf", "URDF files (*.urdf)")
        if not path:
            return
        try:
            self.model.save(path, copy_meshes=True)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Save failed", str(e))
            return
        import os
        meshes_dir = os.path.join(os.path.dirname(os.path.abspath(path)), "meshes")
        self.statusBar().showMessage(
            f"Saved {path}  —  STL meshes copied to {meshes_dir}"
        )

    def _validate(self, checked=False, quiet_if_ok=False) -> bool:
        """Show validation results; returns False if there are errors."""
        errors, warnings = validate(self.model)
        if errors:
            QtWidgets.QMessageBox.critical(self, "Robot is not valid", "\n".join(f"* {e}" for e in errors + warnings))
        elif not quiet_if_ok:
            QtWidgets.QMessageBox.information(self, "Validation", "\n".join(f"* {w}" for w in warnings) or "No problems found.")
        return not errors

    def _export_xacro(self):
        if not self._validate(quiet_if_ok=True):
            return
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export Xacro", f"{self.model.name}.urdf.xacro", "Xacro files (*.xacro)")
        if not path:
            return
        try:
            export_xacro(self.model, path)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Export failed", str(e))
            return
        self.statusBar().showMessage(f"Exported {path}  —  STL meshes copied to meshes/")

    def _export_webots(self):
        folder = QtWidgets.QFileDialog.getExistingDirectory(self, "Webots project folder (or any folder) for the PROTO and meshes")
        if not folder:
            return
        try:
            proto, warnings = export_webots(self.model, folder)
        except Exception as e:  # validation errors arrive here as ValueError
            QtWidgets.QMessageBox.critical(self, "Export failed", str(e))
            return
        folder = os.path.dirname(proto)
        msg = (f"Wrote {os.path.basename(proto)} and meshes/{os.path.basename(proto)[:-6]}/ to\n{folder}\n\n"
               "The PROTO finds its meshes by relative path: if you move or copy it, "
               "take the meshes/ folder along (or export straight into your Webots project folder).")
        if warnings:
            msg += "\n\nWarnings:\n" + "\n".join(f"* {w}" for w in warnings)
        QtWidgets.QMessageBox.information(self, "Webots export", msg)
        self.statusBar().showMessage(f"Exported {proto}")

    # ------------------------------------------------------------------ #
    def _rebuild_tree(self):
        self.tree.clear()
        link_root = QtWidgets.QTreeWidgetItem(["Links"])
        for name in sorted(self.model.links.keys()):
            link = self.model.links[name]
            label = name + ("  [no mesh]" if not link.geom.resolved_path else "")
            it = QtWidgets.QTreeWidgetItem([label])
            it.setData(0, QtCore.Qt.UserRole, ("link", name))
            if link.is_placeholder:
                it.setForeground(0, QtGui.QBrush(QtGui.QColor("#e0a92e")))
            link_root.addChild(it)
        joint_root = QtWidgets.QTreeWidgetItem(["Joints"])
        for name in sorted(self.model.joints.keys()):
            j = self.model.joints[name]
            it = QtWidgets.QTreeWidgetItem([f"{name}  ({j.joint_type}): {j.parent} -> {j.child}"])
            it.setData(0, QtCore.Qt.UserRole, ("joint", name))
            joint_root.addChild(it)
        self.tree.addTopLevelItem(link_root)
        self.tree.addTopLevelItem(joint_root)
        self.tree.expandAll()

    def _current_joint_name(self):
        items = self.tree.selectedItems()
        if not items:
            return None
        kind, name = items[0].data(0, QtCore.Qt.UserRole) or (None, None)
        return name if kind == "joint" else None

    # ------------------------------------------------------------------ #
    # Click-to-select: picking and selection helpers
    # ------------------------------------------------------------------ #
    def _enable_mesh_picking(self):
        """Enable left-click mesh picking.

        Uses pyvista's hardware picker. Always disables any existing picker
        first (idempotent) and removes any previously installed VTK observer
        so the two don't fight.

        NOTE: SSAO must NOT be active — it corrupts vtkHardwareSelector state
        on high-poly scenes, which this picker relies on internally.
        """
        # Tear down any custom VTK observer we may have installed previously.
        if self._pick_observer_id is not None:
            try:
                self.plotter.iren.interactor.RemoveObserver(self._pick_observer_id)
            except Exception:
                pass
            self._pick_observer_id = None
        try:
            self.plotter.disable_picking()
        except Exception:
            pass
        try:
            self.plotter.enable_mesh_picking(
                callback=self._on_mesh_picked,
                left_clicking=True,
                use_actor=True,
                show=False,
                show_message=False,
                picker='hardware',
            )
            log.debug("hardware mesh picking enabled")
        except Exception:
            log.exception("enable_mesh_picking failed")
            traceback.print_exc()

    def _on_mesh_picked(self, actor):
        """Called by pyvista when the user left-clicks in the 3D view."""
        log.debug("_on_mesh_picked: actor=%s  drag_in_progress=%s", actor, self._drag_in_progress)
        if self._drag_in_progress:
            log.debug("pick ignored — drag in progress")
            return
        if actor is None:
            log.debug("pick: actor is None")
            return
        link_name = self.scene.actor_to_link.get(actor)
        log.debug("actor_to_link lookup: link_name=%s", link_name)
        if link_name is None:
            return
        log.info("picked link '%s'", link_name)
        self.select_link(link_name)

    def select_link(self, name: str):
        """Select a link by name: update tree, show LinkPanel, and attach a
        mesh-drag gizmo (via the parent joint) if one exists."""
        log.info("select_link: %s", name)
        if name not in self.model.links:
            log.warning("select_link: '%s' not in model.links", name)
            return
        # Update tree selection to match (without re-triggering _on_tree_selection).
        self.tree.blockSignals(True)
        self.tree.clearSelection()
        self._select_tree_item("link", name)
        self.tree.blockSignals(False)

        self.link_panel.set_link(self.model.links[name])
        self.stack.setCurrentWidget(self.link_panel)
        self.scene.refresh_transforms(self.model, None)

        # Auto-attach a joint-origin gizmo so the user can drag the mesh.
        parent_joint = self.model.joint_for_child(name)
        if parent_joint is not None:
            log.info("attaching gizmo for parent joint '%s'", parent_joint.name)
            self._start_mesh_drag(name, parent_joint)
        else:
            # Root link — no parent joint to edit via drag.
            self.scene._remove_gizmo()
            self.statusBar().showMessage(
                f"'{name}' selected. This is a root link — it has no parent joint, "
                "so it cannot be repositioned by dragging."
            )

    def select_joint(self, name: str):
        """Select a joint by name: update tree and show JointPanel."""
        if name not in self.model.joints:
            return
        self.tree.blockSignals(True)
        self.tree.clearSelection()
        self._select_tree_item("joint", name)
        self.tree.blockSignals(False)

        self.joint_panel.set_joint(self.model.joints[name])
        self.stack.setCurrentWidget(self.joint_panel)
        self.scene.refresh_transforms(self.model, name)

    def _select_tree_item(self, kind: str, name: str):
        """Find and select the tree item for the given (kind, name) pair."""
        root = self.tree.invisibleRootItem()
        for i in range(root.childCount()):
            section = root.child(i)
            for j in range(section.childCount()):
                item = section.child(j)
                data = item.data(0, QtCore.Qt.UserRole)
                if data and data[0] == kind and data[1] == name:
                    item.setSelected(True)
                    self.tree.scrollToItem(item)
                    return

    def _start_mesh_drag(self, link_name: str, parent_joint):
        """Attach a joint-origin sphere-handle gizmo for *link_name*.

        The sphere appears at the joint origin; the user drags it to reposition
        the joint.  Everything downstream moves live during the drag.

        Design: capture the *original* joint world state once at press-start,
        then apply the widget's **cumulative total delta** on every interact tick.
        This keeps _pressing_down=True throughout (no gizmo reset) for smooth,
        continuous Fusion-style dragging.
        """
        joint_name = parent_joint.name
        j = self.model.joints.get(joint_name)
        if j is None:
            return

        # Snapshot the joint world state ONCE.  The parent's FK does not change
        # while we drag this joint, so we can reuse it every tick.
        fk_start = self.model.forward_kinematics()
        parent_world_start = fk_start.get(j.parent, np.eye(4)).copy()
        orig_world = (
            parent_world_start @ origin_to_matrix(j.origin_xyz, j.origin_rpy)
        ).copy()

        try:
            self.plotter.disable_picking()
        except Exception:
            pass

        def _apply(user_matrix):
            """user_matrix is the widget's cumulative delta from drag start
            (sphere marker begins with user_matrix=eye, so matrix IS the delta).
            Apply it to the snapshotted orig_world to get the new position."""
            j2 = self.model.joints.get(joint_name)
            if j2 is None:
                return
            new_world = np.array(user_matrix) @ orig_world
            new_local = np.linalg.inv(parent_world_start) @ new_world
            j2.origin_xyz = tuple(new_local[:3, 3].tolist())
            j2.origin_rpy = R_to_rpy(new_local[:3, :3])
            self.joint_panel.set_joint(j2)

        def on_interact(user_matrix, pivot):
            """Live tick: apply total delta, refresh all actors (sphere stays
            fixed as the handle; mesh follows the updated FK)."""
            _apply(user_matrix)
            self.scene.refresh_transforms(self.model, joint_name)
            # NO gizmo reset here — that would destroy _pressing_down=True
            # and break continuous dragging.

        def on_release(user_matrix, pivot):
            """Mouse-up: commit, clean up gizmo, restore picking."""
            _apply(user_matrix)
            self.scene._remove_gizmo()
            self._drag_in_progress = False
            self.scene.refresh_transforms(self.model, joint_name)
            self._enable_mesh_picking()
            j2 = self.model.joints.get(joint_name)
            if j2:
                self.statusBar().showMessage(
                    f"Committed: joint '{joint_name}' → "
                    f"xyz=({j2.origin_xyz[0]:.4f}, {j2.origin_xyz[1]:.4f}, "
                    f"{j2.origin_xyz[2]:.4f}) m.  "
                    "Edit spin boxes for precision."
                )

        self._drag_in_progress = True
        self.scene.attach_gizmo(
            self.model, "joint", joint_name,
            on_change_callback=on_interact,
            release_callback=on_release,
        )
        self.joint_panel.set_joint(parent_joint)
        self.stack.setCurrentWidget(self.joint_panel)
        self.scene.refresh_transforms(self.model, joint_name)
        self.statusBar().showMessage(
            f"'{link_name}' selected — drag the yellow sphere (or its axis arrows/rings) "
            f"to reposition joint '{joint_name}'. Release to commit."
        )

    def _on_tree_selection(self):
        items = self.tree.selectedItems()
        if not items or items[0].data(0, QtCore.Qt.UserRole) is None:
            self.stack.setCurrentWidget(self.empty_panel)
            self.scene.refresh_transforms(self.model, None)
            return
        kind, name = items[0].data(0, QtCore.Qt.UserRole)
        if kind == "link":
            self.link_panel.set_link(self.model.links[name])
            self.stack.setCurrentWidget(self.link_panel)
            self.scene.refresh_transforms(self.model, None)
        else:
            self.joint_panel.set_joint(self.model.joints[name])
            self.stack.setCurrentWidget(self.joint_panel)
            self.scene.refresh_transforms(self.model, name)

    def _on_model_edited(self):
        self.scene.refresh_transforms(self.model, self._current_joint_name())

    def _on_angle_preview(self):
        self.scene.refresh_transforms(self.model, self._current_joint_name())

    def _on_structure_changed(self):
        self._rebuild_tree()
        self.scene.refresh_transforms(self.model, self._current_joint_name())

    # ------------------------------------------------------------------ #
    def _add_link_dialog(self):
        name, ok = QtWidgets.QInputDialog.getText(self, "Add empty link", "New link name:")
        if not ok or not name.strip():
            return
        name = name.strip()
        if name in self.model.links:
            QtWidgets.QMessageBox.warning(self, "Name in use", f"Link '{name}' already exists.")
            return
        self.model.add_link(name)
        self.scene.rebuild_actors(self.model)
        self._rebuild_tree()
        self.scene.refresh_transforms(self.model, None)
        self.statusBar().showMessage(f"Added empty link '{name}'. Assign it a mesh, then add a joint to attach it.")

    def _add_joint_dialog(self):
        if len(self.model.links) < 2:
            QtWidgets.QMessageBox.information(self, "Need two links", "Add at least two links first.")
            return
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("Add joint")
        form = QtWidgets.QFormLayout(dlg)
        name_edit = QtWidgets.QLineEdit(f"joint_{len(self.model.joints)+1}")
        type_combo = QtWidgets.QComboBox()
        type_combo.addItems(JOINT_TYPES)
        parent_combo = QtWidgets.QComboBox()
        parent_combo.addItems(self._link_names())
        child_combo = QtWidgets.QComboBox()
        child_combo.addItems(self._link_names())
        form.addRow("name", name_edit)
        form.addRow("type", type_combo)
        form.addRow("parent link", parent_combo)
        form.addRow("child link", child_combo)
        buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        buttons.accepted.connect(dlg.accept)
        buttons.rejected.connect(dlg.reject)
        form.addRow(buttons)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return
        try:
            self.model.add_joint(name_edit.text().strip(), type_combo.currentText(),
                                  parent_combo.currentText(), child_combo.currentText())
        except ValueError as e:
            QtWidgets.QMessageBox.warning(self, "Could not add joint", str(e))
            return
        self._rebuild_tree()
        self.scene.refresh_transforms(self.model, None)
        self.statusBar().showMessage("Joint added.")

    def _delete_selected(self):
        items = self.tree.selectedItems()
        if not items or items[0].data(0, QtCore.Qt.UserRole) is None:
            return
        kind, name = items[0].data(0, QtCore.Qt.UserRole)
        if kind == "joint":
            self.model.remove_joint(name)
        else:
            resp = QtWidgets.QMessageBox.question(
                self, "Delete link", f"Delete link '{name}' and any joint touching it?"
            )
            if resp != QtWidgets.QMessageBox.Yes:
                return
            self.model.remove_link(name)
            self.scene.rebuild_actors(self.model)
        self._rebuild_tree()
        self.stack.setCurrentWidget(self.empty_panel)
        self.scene.refresh_transforms(self.model, None)

    # ------------------------------------------------------------------ #
    def _attach_gizmo(self, kind, name):
        """Button-triggered gizmo (sphere handle at joint/link-offset origin).
        Uses total-delta math: captures the original world state once, then
        applies the widget's cumulative delta each tick — no baseline reset."""
        if not name:
            return

        try:
            self.plotter.disable_picking()
        except Exception:
            pass

        # Snapshot original state once at the moment the button is clicked.
        fk_start = self.model.forward_kinematics()
        if kind == "joint":
            j0 = self.model.joints[name]
            parent_world_start = fk_start.get(j0.parent, np.eye(4)).copy()
            orig_world = (
                parent_world_start @ origin_to_matrix(j0.origin_xyz, j0.origin_rpy)
            ).copy()
        else:
            link0 = self.model.links[name]
            link_world_start = fk_start.get(name, np.eye(4)).copy()
            orig_world = (
                link_world_start @ origin_to_matrix(link0.visual_xyz, link0.visual_rpy)
            ).copy()

        def on_change(user_matrix, pivot):
            """Apply cumulative total delta to original state — no reset loop."""
            delta = np.array(user_matrix)
            if kind == "joint":
                j = self.model.joints[name]
                new_world = delta @ orig_world
                new_local = np.linalg.inv(parent_world_start) @ new_world
                j.origin_xyz = tuple(new_local[:3, 3].tolist())
                j.origin_rpy = R_to_rpy(new_local[:3, :3])
                self.joint_panel.set_joint(j)
            else:
                link = self.model.links[name]
                new_world = delta @ orig_world
                new_local = np.linalg.inv(link_world_start) @ new_world
                link.visual_xyz = tuple(new_local[:3, 3].tolist())
                link.visual_rpy = R_to_rpy(new_local[:3, :3])
                self.link_panel.set_link(link)
            self.scene.refresh_transforms(self.model, self._current_joint_name())

        def on_release(user_matrix, pivot):
            on_change(user_matrix, pivot)  # commit final position
            self._enable_mesh_picking()

        self.scene.attach_gizmo(self.model, kind, name, on_change,
                                 release_callback=on_release)
        self.statusBar().showMessage(
            f"Gizmo attached for {'joint' if kind == 'joint' else 'mesh offset'} '{name}'. "
            "Drag the yellow sphere or its axis handles; release to commit."
        )


def main():
    if sys.argv[1:2] == ["--mcp"]:  # headless agent interface, see mcp_server.py
        if len(sys.argv) != 3:
            sys.exit("usage: urdf_studio --mcp path/to/robot.urdf")
        import mcp_server
        mcp_server.serve(sys.argv[2])
        return
    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow()
    win.show()
    if len(sys.argv) > 1 and sys.argv[1].endswith((".urdf", ".xml")):
        win._open_urdf(path=sys.argv[1])
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
