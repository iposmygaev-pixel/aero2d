#!/usr/bin/env bash
# Сборка Aero2D.app для macOS (Apple Silicon и Intel). Запуск: ./build/publish-mac.sh [osx-arm64|osx-x64]
set -euo pipefail
cd "$(dirname "$0")/.."
RID="${1:-osx-arm64}"
dotnet restore src/Aero2D.App -r "$RID" -p:PublishReadyToRun=true
dotnet msbuild src/Aero2D.App -t:BundleApp -p:Configuration=Release -p:RuntimeIdentifier="$RID" \
  -p:SelfContained=true -p:PublishReadyToRun=true -p:PublishDir="$(pwd)/artifacts/publish/$RID/"
# пакетный режим: aero2d-batch внутри пакета (Aero2D.app/Contents/MacOS/aero2d-batch)
dotnet publish src/Aero2D.Batch -c Release -r "$RID" --self-contained -p:PublishReadyToRun=true \
  -o "$(pwd)/artifacts/publish/$RID/Aero2D.app/Contents/MacOS"
echo "Готово: artifacts/publish/$RID/Aero2D.app"
echo "Первый запуск неподписанного приложения: правый клик → Открыть (или xattr -cr Aero2D.app)."
