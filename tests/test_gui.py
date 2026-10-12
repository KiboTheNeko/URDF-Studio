"""Offscreen smoke test of the v2 menu actions (dialogs stubbed)."""
import os
import pytest
from conftest import ARM, BROKEN

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
QtWidgets = pytest.importorskip("PyQt5.QtWidgets")


@pytest.fixture(scope="module")
def win():
    import app
    qapp = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    w = app.MainWindow()
    yield w
    w.close()


@pytest.fixture
def boxes(monkeypatch):
    shown = []
    for kind in ("critical", "information", "warning"):
        monkeypatch.setattr(QtWidgets.QMessageBox, kind, lambda *a, k=kind: shown.append((k, a[2])))
    return shown


def test_menu_has_v2_actions(win):
    names = [a.text() for a in win.menuBar().actions()[0].menu().actions()]
    assert {"Export Xacro...", "Export Webots PROTO...", "Validate"} <= set(names)


def test_exports_from_gui(win, boxes, monkeypatch, tmp_path):
    win._open_urdf(path=ARM)
    monkeypatch.setattr(QtWidgets.QFileDialog, "getSaveFileName", lambda *a, **k: (str(tmp_path / "a.urdf.xacro"), ""))
    monkeypatch.setattr(QtWidgets.QFileDialog, "getExistingDirectory", lambda *a, **k: str(tmp_path / "wb"))
    win._export_xacro()
    win._export_webots()
    assert [k for k, _ in boxes] == ["information"] and "take the meshes/ folder along" in boxes[0][1]
    assert (tmp_path / "a.urdf.xacro").is_file() and (tmp_path / "wb" / "Arm_demo.proto").is_file()


def test_invalid_robot_blocked(win, boxes, monkeypatch, tmp_path):
    win._open_urdf(path=BROKEN)
    monkeypatch.setattr(QtWidgets.QFileDialog, "getSaveFileName", lambda *a, **k: pytest.fail("dialog should not open"))
    win._export_xacro()
    assert boxes and boxes[0][0] == "critical" and "exactly one root" in boxes[0][1]
