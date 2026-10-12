#!/bin/bash
# Build the AppImage inside the clean container. Run from the repo root on the host:
#   podman build -t urdf-studio-build -f packaging/Containerfile packaging
#   podman run --rm -v "$PWD:/src:Z" -w /src urdf-studio-build packaging/build_appimage.sh
# Needs ./appimagetool (AppImage) in the repo root. Output: dist/release/
set -euo pipefail
OUT=dist/release
rm -rf build/pyinstaller build/AppDir "$OUT"
mkdir -p "$OUT"

# tests first: never package something that fails (container/FreeCAD tests skip themselves here)
QT_QPA_PLATFORM=offscreen python -m pytest -q -p no:cacheprovider tests -W ignore::DeprecationWarning

pyinstaller --noconfirm --clean --distpath build/pyinstaller/dist --workpath build/pyinstaller/work packaging/urdf_studio.spec

APPDIR=build/AppDir
mkdir -p "$APPDIR/usr/bin"
cp -a build/pyinstaller/dist/urdf_studio "$APPDIR/usr/bin/urdf_studio_bundle"
# drop host-provided libraries (see packaging/excludelist)
grep -vE '^\s*(#|$)' packaging/excludelist | awk '{print $1}' | while read -r lib; do
  rm -fv "$APPDIR/usr/bin/urdf_studio_bundle/_internal/$lib"
done
install -m 755 packaging/AppRun "$APPDIR/AppRun"
cp packaging/urdf_studio.desktop packaging/urdf_studio.png "$APPDIR/"
ln -sf urdf_studio.png "$APPDIR/.DirIcon"

ARCH=x86_64 APPIMAGE_EXTRACT_AND_RUN=1 ./appimagetool --no-appstream "$APPDIR" "$OUT/URDF_Studio-x86_64.AppImage"
(cd "$OUT" && sha256sum URDF_Studio-x86_64.AppImage > URDF_Studio-x86_64.AppImage.sha256)
rm -rf freecad_addon/URDFStudio/__pycache__
(cd freecad_addon && python -c "import shutil; shutil.make_archive('../$OUT/URDFStudio-FreeCAD-addon', 'zip', '.', 'URDFStudio')")
ls -la "$OUT"
