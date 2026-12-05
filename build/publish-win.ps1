# Публикация Aero2D для Windows. Запуск: .\build\publish-win.ps1 [-Rid win-x64|win-arm64]
param([string]$Rid = "win-x64")
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")
dotnet publish src/Aero2D.App -p:PublishProfile=$Rid
Write-Host "Готово: artifacts\publish\$Rid\Aero2D.exe"
