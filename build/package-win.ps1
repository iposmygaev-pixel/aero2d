# Установщик Aero2D для Windows: публикация + Inno Setup 6 (https://jrsoftware.org/isinfo.php).
# Запуск: .\build\package-win.ps1 [-Rid win-x64|win-arm64]
# Результат: artifacts\installer\Aero2D-<версия>-<rid>-setup.exe и переносимый архив artifacts\installer\Aero2D-<версия>-<rid>.zip
param([string]$Rid = "win-x64")
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")
[xml]$props = Get-Content Directory.Build.props
$version = $props.Project.PropertyGroup[0].Version
& ./build/publish-win.ps1 -Rid $Rid
New-Item -ItemType Directory -Force artifacts/installer | Out-Null
Compress-Archive -Force -Path "artifacts/publish/$Rid/*" -DestinationPath "artifacts/installer/Aero2D-$version-$Rid.zip"
$iscc = @("${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe", "$env:ProgramFiles\Inno Setup 6\ISCC.exe", "$env:LOCALAPPDATA\Programs\Inno Setup 6\ISCC.exe") |
    Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $iscc) { $cmd = Get-Command iscc -ErrorAction SilentlyContinue; if ($cmd) { $iscc = $cmd.Source } }
if (-not $iscc) {
    Write-Warning "Inno Setup 6 не найден — создан только архив. Установите: winget install JRSoftware.InnoSetup"
    exit 0
}
& $iscc "/DAppVersion=$version" "/DRid=$Rid" build/installer/windows/aero2d.iss
if ($LASTEXITCODE -ne 0) { throw "ISCC завершился с ошибкой $LASTEXITCODE" }
Write-Host "Готово: artifacts\installer\Aero2D-$version-$Rid-setup.exe"
