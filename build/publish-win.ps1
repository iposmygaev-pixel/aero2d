# Публикация Aero2D для Windows. Запуск: .\build\publish-win.ps1 [-Rid win-x64|win-arm64]
param([string]$Rid = "win-x64")
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")
dotnet publish src/Aero2D.App -p:PublishProfile=$Rid
# пакетный режим (консольная программа aero2d-batch.exe) — в тот же каталог
dotnet publish src/Aero2D.Batch -c Release -r $Rid --self-contained -p:PublishReadyToRun=true -o "artifacts/publish/$Rid"
if ($LASTEXITCODE -ne 0) { throw "publish Aero2D.Batch failed" }
Write-Host "Готово: artifacts\publish\$Rid\Aero2D.exe"
