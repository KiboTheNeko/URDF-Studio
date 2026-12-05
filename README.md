# URDF Studio

A small Fusion360-style viewer/editor for URDF files, built because Fusion's
ACDC2Robot-style URDF exporters routinely produce broken output: duplicate
joint names, links referenced by a joint but never actually exported, and
whole sub-assemblies left disconnected from the rest of the robot. URDF
Studio loads that anyway, tells you exactly what it had to patch, and gives
you a real 3D editor to fix it properly and export a clean file.

[![URDF Studio demo](https://img.youtube.com/vi/_9rV5eBuj7I/maxresdefault.jpg)](https://youtu.be/_9rV5eBuj7I)

Tested directly against your `URDF_Convert_Body_with_leg.urdf` — on load it
correctly flagged and fixed: 4 sets of duplicate joint names (`Revolute-4`,
`Rigid-6`, `Revolute-7`, `Revolute-8`, each reused across 4 legs), 10 links
referenced by joints but never defined (`servo_STL_Foot`, `servo_STL_Hip`,
`servo_STL2_Arm`, etc.), and 9 disconnected root links (the body frame and
each leg's parts aren't actually joined to each other by any joint in the
source file).

## Install

**AppImage** (Linux x86_64): download `URDF_Studio-x86_64.AppImage`, check it against
`URDF_Studio-x86_64.AppImage.sha256`, then `chmod +x` it and run it.

**From source** (Python 3.10+):

```bash
python -m venv venv && venv/bin/pip install -r requirements.txt
venv/bin/python app.py [robot.urdf]
```

### FreeCAD add-on

Requires FreeCAD 1.0 or newer.

1. **Download** `URDFStudio-FreeCAD-addon.zip` from the
   [latest release](https://github.com/KiboTheNeko/URDF-Studio/releases/latest).
2. **Find your FreeCAD `Mod` folder.** In FreeCAD, open the Python console
   (View → Panels → Python console) and run:
   ```python
   import os; print(os.path.join(App.getUserAppDataDir(), "Mod"))
   ```
   On Linux with FreeCAD 1.1 this is usually `~/.local/share/FreeCAD/v1-1/Mod`. Create the folder
   if it doesn't exist.
3. **Unzip the add-on into that folder.** You should end up with `Mod/URDFStudio/InitGui.py`:
   ```bash
   unzip URDFStudio-FreeCAD-addon.zip -d ~/.local/share/FreeCAD/v1-1/Mod/
   ```
4. **Restart FreeCAD.** A *Send to URDF Studio* button appears in the File toolbar of every
   workbench, and in the File menu after *Export…*.
5. **Tell it where URDF Studio is.** The first time you click the button, it asks you to pick the
   AppImage and remembers your choice. Or put it on your `PATH` as `urdf-studio` beforehand:
   ```bash
   chmod +x URDF_Studio-x86_64.AppImage
   ln -s "$PWD/URDF_Studio-x86_64.AppImage" ~/.local/bin/urdf-studio
   ```
   To change it later: Tools → Edit parameters → `BaseApp/Preferences/Mod/URDFStudio` → `Command`.
   When running URDF Studio from source, set `Command` to `/path/to/venv/bin/python /path/to/app.py`.

To use it, open a document and click *Send to URDF Studio*. The visible bodies open in URDF Studio,
where you set joint types, axes and inertia.

To uninstall, delete the `Mod/URDFStudio` folder. If the button doesn't appear, check
View → Panels → Report view for errors. If you work from a source checkout instead of the zip,
copy `freecad_addon/URDFStudio` into the `Mod` folder.

## Run

```bash
urdf_studio                          # (or: python app.py) opens empty, use File > Open URDF
urdf_studio path/to/your.urdf        # opens straight into a file
urdf_studio --mcp path/to/robot.urdf # headless MCP server for AI agents (see below)
```

## New in v2

**Validate** (File menu) checks that the robot is a proper URDF tree. Errors block export:
- not exactly one root link;
- a link with two parents, or a joint cycle;
- a missing link;
- a zero axis, or `lower > upper`;
- mass ≤ 0, or a physically impossible inertia.

Placeholder inertia and missing meshes are reported as warnings.

**Export Xacro** writes `robot.urdf.xacro` and copies the meshes to `meshes/`. Running `xacro`
on it gives exactly the plain URDF export. Mesh paths go through a `mesh_dir` arg, so
`xacro robot.urdf.xacro mesh_dir:=package://my_robot/meshes` repoints them.

**Export Webots PROTO** writes `<Robot>.proto` and `meshes/<Robot>/` into a folder, via Cyberbotics'
[urdf2webots](https://github.com/cyberbotics/urdf2webots), for Webots R2025a. Pick your Webots project
folder and the files go straight into its `protos/`. The PROTO finds its meshes by relative path, so
if you copy the `.proto` somewhere else, copy the `meshes/` folder with it, or the robot is invisible.
- Joints map as: revolute/continuous → `HingeJoint` + `RotationalMotor`; prismatic → `SliderJoint`
  + `LinearMotor`; fixed → nested `Solid`.
- Each motor gets a `PositionSensor` named `<joint>_sensor`.
- Motor limits: effort → maxTorque/maxForce, velocity → maxVelocity, lower/upper → min/maxPosition.
- Meshes are rewritten in metres, because Webots can't scale collision shapes.
- Floating/planar joints aren't supported by Webots and are rejected.
- URDF has no standard sensor tags, so no cameras/IMUs are generated.

**FreeCAD add-on** (FreeCAD ≥ 1.0) adds *Send to URDF Studio* to the File toolbar and File menu in
every workbench.
- What it sends: every visible solid body (PartDesign Body, or a top-level Part feature not used
  by another feature), meshed to STL.
- Each body becomes a link fixed to `base_link` at its global placement, converted mm → m
  (nested `App::Part` placements are included).
- Your document is never modified.
- Then it opens URDF Studio on the result, where you change joint types/axes and set inertia.

See [Install → FreeCAD add-on](#freecad-add-on) for setup.

**AI agent interface (MCP)**: `urdf_studio --mcp robot.urdf` serves the
[Model Context Protocol](https://modelcontextprotocol.io) over stdio. It is local only and
opens no network sockets.

Tools:
- `get_robot`, `get_link`, `get_joint`
- `set_link`, `set_joint`, `add_link`, `add_joint`, `remove_link`, `remove_joint`,
  `rename_link`, `rename_joint`, `set_robot_name`
- `validate`, `undo`, `redo`, `save`, `export` (urdf | xacro | webots)

How edits are handled:
- Every edit is checked: argument types, finite numbers, name pattern `[A-Za-z0-9_.-]{1,64}`.
- An edit that would add a validation error is rejected and leaves the model unchanged.
- Edits stay in memory until `save`, and can be undone/redone (100 steps).
- All file paths must be inside the robot file's folder.
- If the file doesn't exist yet, the agent starts from an empty robot.
- The GUI doesn't update live; re-open the file in the GUI to see an agent's saved changes.

Claude Code example (`.mcp.json` in your project):

```json
{"mcpServers": {"urdf-studio": {"command": "/path/to/URDF_Studio-x86_64.AppImage",
                                 "args": ["--mcp", "/path/to/robot.urdf"]}}}
```

From source, use `"command": "/path/to/venv/bin/python", "args": ["/path/to/app.py", "--mcp", "/path/to/robot.urdf"]`.

## Tests

```bash
venv/bin/pip install -r requirements-dev.txt
QT_QPA_PLATFORM=offscreen venv/bin/python -m pytest tests
```

Some tests are skipped unless their tools are available:
- `tests/test_freecad.py` needs `freecadcmd`.
- `tests/test_containers.py` runs `check_urdf` + ROS xacro, and loads the PROTO in real Webots and
  compares link poses with URDF Studio's kinematics. Build the images first:
  `podman build -t urdf-studio-rostools -f tests/containers/rostools.Containerfile tests/containers`
  and the same with `webots.Containerfile` → `urdf-studio-webots`.
- `tests/test_freecad_gui.py` presses the add-on button in an offscreen FreeCAD with your user
  profile, so it is opt-in: `URDF_STUDIO_FREECAD_GUI_TEST=1`.

`sample_robot/arm_demo.urdf` is a small valid arm (revolute, continuous, prismatic and fixed
joints) used by the exporter tests. `sample_robot/URDF_Convert_Body_with_leg.urdf` is the
broken real-world input v1 was built for.

## What it does

**Loading** — tolerant URDF parser. Duplicate joint names get auto-renamed
(`Revolute-4` -> `Revolute-4__dup1`, etc. — rename them to something
meaningful in the editor). Links referenced by a joint but never defined
become empty placeholder links (shown in orange in the tree) so you can
assign them a mesh. Disconnected sub-trees are reported so you know which
parts still need a joint connecting them to the rest of the robot.

**Meshes** — assign an `.stl` to any link one at a time ("Assign / replace
mesh..."), or point "Auto-match meshes from folder" at a folder of exported
STLs and it'll wire up every link whose name matches a filename exactly.
Links with no mesh render as small grey placeholder boxes so the structure
stays visible.

Note: this reads `.stl` only. STEP/`.step` files can't be parsed into a
displayable mesh without a full CAD kernel — export STL from Fusion for
anything you want to see and edit here.

**Editing** — select any link or joint in the tree on the left:
- **Links**: the mesh's offset within the link frame (x/y/z + roll/pitch/yaw),
  plus mass and the full inertia tensor. Placeholder links are flagged so you
  don't forget to fill in real values before using the URDF in simulation.
- **Joints**: name (rename in place), type (fixed/revolute/continuous/
  prismatic), parent/child link (reparenting is blocked if the target link
  already has a parent, since a link can only have one), origin (x/y/z +
  roll/pitch/yaw), and — for movable joints — the rotation/translation axis
  as a unit vector, with one-click snap buttons to ±X/±Y/±Z, plus
  lower/upper/effort/velocity limits.

For **axis accuracy** specifically: type the numeric axis vector directly
(or use the snap buttons) rather than relying on the 3D drag gizmo below —
a mouse can't reliably hit a bit-exact `1.0 0.0 0.0`, but the number box can.

**3D drag gizmo (experimental)** — "Drag this joint's origin / mesh offset
in 3D" attaches a click-and-drag translate+rotate handle (pyvista/VTK's
affine widget) at that frame's current position, for quickly nudging things
into place the way you would in Fusion. Every drag is decomposed back into
the same x/y/z/roll/pitch/yaw numbers shown in the spin boxes, which update
live — so you can always see exactly what the drag did, verify it, or just
type over it by hand if the drag wasn't precise enough. This is newer/less
battle-tested than the numeric fields, which is why the numeric path is the
one to trust for anything that has to be exact.

**Preview motion** — each revolute/continuous/prismatic joint has a test
angle slider that rotates/translates everything downstream of it live, so
you can sanity-check a leg's range of motion before exporting. This angle is
editor-only and is never written into the exported URDF.

**Structure editing** — "Add joint..." connects any two existing links
(this is how you'd wire the frame to the legs, since the source file never
did). "Add empty link..." creates a brand-new link with no mesh yet, which
you can then assign a mesh to and attach with a new joint — for building out
new brackets/parts that don't exist in the source file at all. "Delete
selected" removes a joint, or a link and every joint touching it.

**Export** — "Save URDF as..." writes a clean, spec-valid URDF: every joint
name unique, every referenced link actually defined, mesh filenames written
as `meshes/<file>.stl` (put your STLs in a `meshes/` folder next to the
exported URDF, matching standard URDF package layout).

## Known limitations

- STEP files aren't renderable in-browser/in this tool at all — STL only.
- The drag gizmo is a thin wrapper around pyvista's `add_affine_transform_widget`;
  it's new and hasn't been exercised through every possible drag pattern, so
  treat it as a fast way to get *close*, then verify/refine with the number
  boxes.
- No collision/self-intersection checking, no physics simulation — this is
  purely a structure/geometry editor.
