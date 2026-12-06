#!/usr/bin/env bash
# Образ диска Aero2D для macOS: Aero2D.app + ярлык «Программы», перетаскиванием.
# Запуск: ./build/package-mac.sh [osx-arm64|osx-x64]
# Результат: artifacts/installer/Aero2D-<версия>-<rid>.dmg
set -euo pipefail
cd "$(dirname "$0")/.."
RID="${1:-osx-arm64}"
VERSION=$(sed -n 's:.*<Version>\(.*\)</Version>.*:\1:p' Directory.Build.props | head -1)
./build/publish-mac.sh "$RID"
APP="artifacts/publish/$RID/Aero2D.app"
# Значок и связь с файлами *.a2d
mkdir -p "$APP/Contents/Resources"
cp src/Aero2D.App/Assets/Aero2D.icns "$APP/Contents/Resources/Aero2D.icns"
PLIST="$APP/Contents/Info.plist"
PB=/usr/libexec/PlistBuddy
$PB -c "Delete :CFBundleIconFile" "$PLIST" 2>/dev/null || true
$PB -c "Delete :CFBundleDocumentTypes" "$PLIST" 2>/dev/null || true
$PB -c "Add :CFBundleIconFile string Aero2D.icns" "$PLIST"
$PB -c "Add :CFBundleDocumentTypes array" \
    -c "Add :CFBundleDocumentTypes:0 dict" \
    -c "Add :CFBundleDocumentTypes:0:CFBundleTypeName string 'Проект Aero2D'" \
    -c "Add :CFBundleDocumentTypes:0:CFBundleTypeRole string Editor" \
    -c "Add :CFBundleDocumentTypes:0:CFBundleTypeIconFile string Aero2D.icns" \
    -c "Add :CFBundleDocumentTypes:0:CFBundleTypeExtensions array" \
    -c "Add :CFBundleDocumentTypes:0:CFBundleTypeExtensions:0 string a2d" "$PLIST"
# Ad-hoc подпись (без сертификата разработчика) — иначе на Apple Silicon приложение может не запуститься
codesign --force --deep --sign - "$APP" || echo "codesign недоступен — пропущено"
STAGE=$(mktemp -d)
cp -R "$APP" "$STAGE/"
ln -s /Applications "$STAGE/Программы"
mkdir -p "$STAGE/Документация"
cp -R docs/manual.md docs/manual "$STAGE/Документация/"
mkdir -p artifacts/installer
DMG="artifacts/installer/Aero2D-$VERSION-$RID.dmg"
rm -f "$DMG"
hdiutil create -volname "Aero2D $VERSION" -srcfolder "$STAGE" -ov -format UDZO "$DMG"
rm -rf "$STAGE"
echo "Готово: $DMG"
echo "Установка: открыть образ и перетащить Aero2D в «Программы». Первый запуск: правый клик → Открыть."
