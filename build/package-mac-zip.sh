#!/usr/bin/env bash
# Архив Aero2D для macOS (.zip): Aero2D.app, установщик install.sh и документация. Собирается на любой ОС —
# в CI на Linux, без раннеров macOS (их очередь на GitHub бывает часами).
# Запуск: ./build/package-mac-zip.sh [osx-arm64|osx-x64]
# Результат: artifacts/installer/Aero2D-<версия>-<rid>.zip
#
# Подпись. На Apple Silicon ядро не запускает код без подписи (хотя бы ad-hoc). Библиотеки среды .NET, Avalonia
# и Skia приходят подписанными; исполняемые Aero2D и aero2d-batch подписывает SDK при сборке: на macOS — codesign,
# на Linux и Windows — SDK .NET 10 и новее (встроенная подпись ad-hoc). Скрипт проверяет подписи
# (build/macho-check.py); REQUIRE_SIGNED=1 — ошибка, если подписаны не все файлы. В любом случае install.sh
# подписывает пакет заново на компьютере пользователя.
set -euo pipefail
cd "$(dirname "$0")/.."
RID="${1:-osx-arm64}"
VERSION=$(sed -n 's:.*<Version>\(.*\)</Version>.*:\1:p' Directory.Build.props | head -1)
echo "SDK .NET: $(dotnet --version)"
./build/publish-mac.sh "$RID"
APP="artifacts/publish/$RID/Aero2D.app"
mkdir -p "$APP/Contents/Resources"
cp src/Aero2D.App/Assets/Aero2D.icns "$APP/Contents/Resources/Aero2D.icns"
python3 build/mac-plist.py "$APP/Contents/Info.plist"
if [ "$(uname)" = Darwin ] && command -v codesign >/dev/null; then
  codesign --force --deep --sign - "$APP"
fi
# сводка подписей; с REQUIRE_SIGNED=1 файл без подписи — ошибка
CHECK=(python3 build/macho-check.py)
[ "${REQUIRE_SIGNED:-0}" = 1 ] && CHECK+=(--require-signed)
if ! "${CHECK[@]}" "$APP" > "artifacts/publish/$RID/signatures.txt"; then
  grep -E "БЕЗ ПОДПИСИ|ПОВРЕЖДЕНА" "artifacts/publish/$RID/signatures.txt" || true
  echo "Подпись Mach-O: проверка не пройдена (нужен SDK .NET 10 или сборка на macOS)"; exit 1
fi
grep -E "БЕЗ ПОДПИСИ|Файлов Mach-O" "artifacts/publish/$RID/signatures.txt" || true

STAGE=$(mktemp -d)
NAME="Aero2D-$VERSION-$RID"
mkdir -p "$STAGE/$NAME/Документация"
cp -R "$APP" "$STAGE/$NAME/"
cp build/installer/mac/install.sh "$STAGE/$NAME/install.sh"
chmod 755 "$STAGE/$NAME/install.sh"
cp build/installer/mac/ПРОЧТИТЕ.txt "$STAGE/$NAME/"
cp -R docs/manual.md docs/manual "$STAGE/$NAME/Документация/"
mkdir -p artifacts/installer
OUT="$(pwd)/artifacts/installer/$NAME.zip"
rm -f "$OUT"
# zipfile сохраняет права доступа (исполняемые файлы внутри .app); утилита zip нужна не везде
python3 - "$STAGE" "$NAME" "$OUT" <<'PY'
import os, sys, zipfile
root, name, out = sys.argv[1:4]
with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
    for d, dirs, files in os.walk(os.path.join(root, name)):
        dirs.sort()
        for fn in sorted(files):
            full = os.path.join(d, fn)
            z.write(full, os.path.relpath(full, root))
PY
rm -rf "$STAGE"
echo "Готово: artifacts/installer/$NAME.zip"
echo "Установка: распаковать архив и в Терминале выполнить bash <папка>/install.sh (см. ПРОЧТИТЕ.txt)."
