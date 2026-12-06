#!/usr/bin/env bash
# Все тесты в Release (решатель в Debug заметно медленнее): расчётное ядро и интерфейс (без дисплея)
set -euo pipefail
cd "$(dirname "$0")/.."
dotnet test tests/Aero2D.Tests -c Release "$@"
dotnet test tests/Aero2D.App.Tests -c Release "$@"
