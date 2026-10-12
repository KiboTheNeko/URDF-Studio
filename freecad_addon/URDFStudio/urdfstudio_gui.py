"""The "Send to URDF Studio" command (a real module: InitGui.py's exec() scope hides imports from methods)."""
import os
import shlex
import shutil
import subprocess
import tempfile

import FreeCAD as App
import FreeCADGui as Gui

import urdfstudio_export

PARAMS = "User parameter:BaseApp/Preferences/Mod/URDFStudio"
# FreeCAD's own Qt/Python environment must not leak into URDF Studio (a separate PyQt5 app/AppImage)
_STRIP_ENV = ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "LD_PRELOAD", "QML2_IMPORT_PATH")


def _studio_command():
    """Command from preferences, else urdf-studio on PATH, else ask the user once and remember it."""
    from PySide import QtGui
    p = App.ParamGet(PARAMS)
    cmd = p.GetString("Command", "")
    if cmd:
        return shlex.split(cmd)
    for exe in ("urdf-studio", "urdf_studio", "URDF_Studio-x86_64.AppImage"):
        if shutil.which(exe):
            return [shutil.which(exe)]
    path, _ = QtGui.QFileDialog.getOpenFileName(Gui.getMainWindow(), "Locate URDF Studio (AppImage or executable)")
    if not path:
        return None
    p.SetString("Command", shlex.quote(path))
    return [path]


class SendToURDFStudio:
    def GetResources(self):
        return {"Pixmap": os.path.join(os.path.dirname(__file__), "Resources", "urdf_studio.svg"),
                "MenuText": "Send to URDF Studio",
                "ToolTip": "Export the visible bodies of the active document as meshes and open them in URDF Studio"}

    def IsActive(self):
        return App.ActiveDocument is not None

    def Activated(self):
        from PySide import QtGui
        try:
            out = tempfile.mkdtemp(prefix="urdf_studio_")
            urdf, names = urdfstudio_export.export_document(App.ActiveDocument, out)
            cmd = _studio_command()
            if not cmd:
                return
            env = {k: v for k, v in os.environ.items() if not k.startswith("QT_") and k not in _STRIP_ENV}
            subprocess.Popen(cmd + [urdf], env=env, start_new_session=True)
            App.Console.PrintMessage(f"URDF Studio: sent {len(names)} bodies via {urdf}\n")
        except Exception as e:
            QtGui.QMessageBox.critical(Gui.getMainWindow(), "Send to URDF Studio", str(e))
