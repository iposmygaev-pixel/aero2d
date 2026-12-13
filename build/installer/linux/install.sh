#!/usr/bin/env bash
# Установка Aero2D из архива для текущего пользователя (без root): ~/.local/opt/aero2d, ярлык в меню, связь с *.a2d.
# Удаление: ./install.sh --uninstall
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PREFIX="${PREFIX:-$HOME/.local}"
DEST="$PREFIX/opt/aero2d"
if [[ "${1:-}" == "--uninstall" ]]; then
  rm -rf "$DEST" "$PREFIX/bin/aero2d" "$PREFIX/bin/aero2d-batch" "$PREFIX/share/applications/aero2d.desktop" \
         "$PREFIX/share/mime/packages/aero2d-mime.xml" "$PREFIX/share/icons/hicolor/256x256/apps/aero2d.png"
  update-mime-database "$PREFIX/share/mime" >/dev/null 2>&1 || true
  echo "Aero2D удалён."
  exit 0
fi
mkdir -p "$DEST" "$PREFIX/bin" "$PREFIX/share/applications" "$PREFIX/share/mime/packages" "$PREFIX/share/icons/hicolor/256x256/apps"
cp -R "$HERE/app/." "$DEST/"
chmod +x "$DEST/Aero2D"
ln -sf "$DEST/Aero2D" "$PREFIX/bin/aero2d"
if [[ -f "$DEST/aero2d-batch" ]]; then chmod +x "$DEST/aero2d-batch"; ln -sf "$DEST/aero2d-batch" "$PREFIX/bin/aero2d-batch"; fi
sed "s|^Exec=.*|Exec=$DEST/Aero2D %f|" "$HERE/aero2d.desktop" > "$PREFIX/share/applications/aero2d.desktop"
cp "$HERE/aero2d-mime.xml" "$PREFIX/share/mime/packages/"
cp "$HERE/aero2d.png" "$PREFIX/share/icons/hicolor/256x256/apps/aero2d.png"
update-mime-database "$PREFIX/share/mime" >/dev/null 2>&1 || true
update-desktop-database "$PREFIX/share/applications" >/dev/null 2>&1 || true
echo "Aero2D установлен в $DEST. Запуск: aero2d (если ~/.local/bin в PATH) или из меню приложений."
