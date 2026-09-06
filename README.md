# URDF Studio

A small Fusion360-style viewer/editor for URDF files, built because Fusion's
ACDC2Robot-style URDF exporters routinely produce broken output: duplicate
joint names, links referenced by a joint but never actually exported, and
whole sub-assemblies left disconnected from the rest of the robot. URDF
Studio loads that anyway, tells you exactly what it had to patch, and gives
you a real 3D editor to fix it properly and export a clean file.

Tested directly against your `URDF_Convert_Body_with_leg.urdf` — on load it
correctly flagged and fixed: 4 sets of duplicate joint names (`Revolute-4`,
`Rigid-6`, `Revolute-7`, `Revolute-8`, each reused across 4 legs), 10 links
referenced by joints but never defined (`servo_STL_Foot`, `servo_STL_Hip`,
`servo_STL2_Arm`, etc.), and 9 disconnected root links (the body frame and
each leg's parts aren't actually joined to each other by any joint in the
source file).

## Install

Requires Python 3.10+.

```bash
pip install -r requirements.txt
```

(On Linux, PyQt5/VTK need a working display; if you're on a headless server
you'd need Xvfb, but on a normal desktop this just works.)

## Run

```bash
python app.py                          # opens empty, use File > Open URDF
python app.py path/to/your.urdf        # opens straight into a file
```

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
