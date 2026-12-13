#!/usr/bin/env bash
# Покрытие строк тестами (coverlet): интерфейс + ядро без долгих расчётов (метка Heavy), сводка — build/coverage.py.
# Аргументы передаются в coverage.py, например: ./build/coverage.sh --min 90 --worst 30
set -euo pipefail
cd "$(dirname "$0")/.."
rm -rf Coverage
dotnet test tests/Aero2D.App.Tests -c Release --collect:"XPlat Code Coverage" --results-directory Coverage
dotnet test tests/Aero2D.Tests -c Release --filter "Category!=Heavy" --collect:"XPlat Code Coverage" --results-directory Coverage
python3 build/coverage.py "Coverage/**/coverage.cobertura.xml" "$@"
