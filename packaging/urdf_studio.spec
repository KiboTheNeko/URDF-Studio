# -*- mode: python ; coding: utf-8 -*-
#
# PyInstaller spec for URDF Studio
# Handles: PyQt5, VTK 9.x (vtkmodules), pyvista, pyvistaqt, numpy, urdf2webots
# Build via packaging/build_appimage.sh (clean container), not directly.
#
from PyInstaller.utils.hooks import collect_all, collect_submodules, collect_data_files
import os, sys

# ── collect everything from large packages ──────────────────────────────────
vtk_datas,    vtk_binaries,    vtk_hiddens    = collect_all('vtkmodules')
pv_datas,     pv_binaries,     pv_hiddens     = collect_all('pyvista')
pvqt_datas,   pvqt_binaries,   pvqt_hiddens   = collect_all('pyvistaqt')
qtpy_datas,   qtpy_binaries,   qtpy_hiddens   = collect_all('qtpy')
mpl_datas,    mpl_binaries,    mpl_hiddens    = collect_all('matplotlib')
scooby_datas, scooby_binaries, scooby_hiddens = collect_all('scooby')

# Combine
all_datas    = (vtk_datas    + pv_datas    + pvqt_datas  +
                qtpy_datas   + mpl_datas   + scooby_datas)
all_binaries = (vtk_binaries + pv_binaries + pvqt_binaries +
                qtpy_binaries + mpl_binaries + scooby_binaries)
all_hiddens  = (vtk_hiddens  + pv_hiddens  + pvqt_hiddens  +
                qtpy_hiddens + mpl_hiddens  + scooby_hiddens +
                collect_submodules('vtkmodules') +
                collect_submodules('pyvista') +
                collect_submodules('PyQt5') +
                [
                    'PyQt5', 'PyQt5.QtCore', 'PyQt5.QtGui', 'PyQt5.QtWidgets',
                    'PyQt5.QtOpenGL', 'PyQt5.QtNetwork', 'PyQt5.sip',
                    'pyvistaqt',
                    'vtk',
                    'numpy', 'numpy.core', 'numpy.lib',
                    'matplotlib', 'matplotlib.backends.backend_qt5agg',
                    'packaging', 'cycler', 'PIL',
                ])

ROOT = os.path.dirname(SPECPATH)  # spec lives in packaging/

a = Analysis(
    [os.path.join(ROOT, 'app.py')],
    pathex=[ROOT],
    binaries=all_binaries,
    datas=all_datas + [
        (os.path.join(ROOT, 'sample_robot'), 'sample_robot'),
    ],
    hiddenimports=all_hiddens,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[
        # Exclude test/doc modules we don't need at runtime
        'pytest', 'sphinx', 'docutils', '_pytest',
        'IPython', 'ipykernel', 'notebook',
        'tkinter', '_tkinter',
    ],
    noarchive=False,
    optimize=0,
)

pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name='urdf_studio',
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,          # UPX breaks many VTK .so files
    console=False,      # No terminal window (Qt app)
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)

coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    upx_exclude=[],
    name='urdf_studio',
)
