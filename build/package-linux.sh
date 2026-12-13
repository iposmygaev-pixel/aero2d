#!/usr/bin/env bash
# Пакеты Aero2D для Linux: .deb (Debian/Ubuntu) и архив .tar.gz с установщиком для пользователя.
# Запуск: ./build/package-linux.sh   (нужен dpkg-deb для .deb; без него создаётся только архив)
# Результат: artifacts/installer/aero2d_<версия>_amd64.deb, artifacts/installer/Aero2D-<версия>-linux-x64.tar.gz
set -euo pipefail
cd "$(dirname "$0")/.."
RID=linux-x64
VERSION=$(sed -n 's:.*<Version>\(.*\)</Version>.*:\1:p' Directory.Build.props | head -1)
dotnet publish src/Aero2D.App -p:PublishProfile=$RID
PUB="artifacts/publish/$RID"
# пакетный режим (консольная программа) — в тот же каталог
dotnet publish src/Aero2D.Batch -c Release -r $RID --self-contained -p:PublishReadyToRun=true -o "$PUB"
OUT="artifacts/installer"
mkdir -p "$OUT"
L=build/installer/linux

# --- архив .tar.gz ---
STAGE=$(mktemp -d); T="$STAGE/Aero2D-$VERSION-$RID"
mkdir -p "$T/app"
cp -R "$PUB/." "$T/app/"
cp $L/install.sh $L/aero2d.desktop $L/aero2d-mime.xml "$T/"
cp src/Aero2D.App/Assets/aero2d.png "$T/aero2d.png"
tar -C "$STAGE" -czf "$OUT/Aero2D-$VERSION-$RID.tar.gz" "Aero2D-$VERSION-$RID"
rm -rf "$STAGE"
echo "Готово: $OUT/Aero2D-$VERSION-$RID.tar.gz"

# --- пакет .deb ---
if ! command -v dpkg-deb >/dev/null; then echo "dpkg-deb не найден — .deb не создан"; exit 0; fi
D=$(mktemp -d)
mkdir -p "$D/DEBIAN" "$D/opt/aero2d" "$D/usr/bin" "$D/usr/share/applications" "$D/usr/share/mime/packages" \
         "$D/usr/share/icons/hicolor/256x256/apps"
cp -R "$PUB/." "$D/opt/aero2d/"
chmod 755 "$D/opt/aero2d/Aero2D"
ln -s /opt/aero2d/Aero2D "$D/usr/bin/aero2d"
chmod 755 "$D/opt/aero2d/aero2d-batch"
ln -s /opt/aero2d/aero2d-batch "$D/usr/bin/aero2d-batch"
cp $L/aero2d.desktop "$D/usr/share/applications/"
cp $L/aero2d-mime.xml "$D/usr/share/mime/packages/"
cp src/Aero2D.App/Assets/aero2d.png "$D/usr/share/icons/hicolor/256x256/apps/aero2d.png"
SIZE=$(du -sk "$D" | cut -f1)
cat > "$D/DEBIAN/control" <<CTL
Package: aero2d
Version: $VERSION
Section: science
Priority: optional
Architecture: amd64
Installed-Size: $SIZE
Depends: libc6, libicu78 | libicu77 | libicu76 | libicu75 | libicu74 | libicu73 | libicu72 | libicu71 | libicu70 | libicu67 | libicu66, libfontconfig1, libx11-6, libice6, libsm6
Maintainer: Aero2D <noreply@aero2d.invalid>
Description: Aero2D — 2D aerodynamics (CFD)
 Mesh generation (structured C-grid, triangular, hybrid), import of Gmsh/Plot3D meshes,
 finite-volume solver (Euler, Navier-Stokes, RANS SA and k-omega SST, unsteady),
 mesh adaptation, panel method, post-processing.
CTL
cat > "$D/DEBIAN/postinst" <<'SH'
#!/bin/sh
set -e
update-mime-database /usr/share/mime >/dev/null 2>&1 || true
update-desktop-database /usr/share/applications >/dev/null 2>&1 || true
SH
cp "$D/DEBIAN/postinst" "$D/DEBIAN/postrm"
chmod 755 "$D/DEBIAN/postinst" "$D/DEBIAN/postrm"
dpkg-deb --root-owner-group --build "$D" "$OUT/aero2d_${VERSION}_amd64.deb"
rm -rf "$D"
echo "Готово: $OUT/aero2d_${VERSION}_amd64.deb"
