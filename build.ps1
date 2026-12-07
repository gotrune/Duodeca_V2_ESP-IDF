# Compile le firmware avec PlatformIO depuis une copie locale.
#
# ESP-IDF / CMake ne compilent pas sur le lecteur réseau (chemin UNC \\...\ mal converti) et une
# compilation en place régénère les sdkconfig.esp32dev_* suivis. Le dossier est donc copié dans
# $BuildRoot (robocopy /MIR, sans .pio / .git / build) puis compilé là.
#
# Usage :
#   .\build.ps1                     # variante TFT
#   .\build.ps1 -Variant lcd2x16
#   .\build.ps1 -Variant all        # les deux variantes
#   .\build.ps1 -Reconfigure        # après ajout d'un fichier source dans un CMakeLists

param (
    [ValidateSet("tft", "lcd2x16", "all")]
    [string]$Variant = "tft",
    [string]$BuildRoot = "C:\Temp\duodeca_v2_build",
    [switch]$Reconfigure
)

$ErrorActionPreference = "Stop"
$pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\pio.exe"
if (-not (Test-Path $pio)) {
    throw "PlatformIO introuvable ($pio). Installer l'extension PlatformIO de VS Code."
}

# Copie locale (code de sortie robocopy < 8 = succès)
robocopy "$PSScriptRoot" "$BuildRoot" /MIR /XD .pio .git build /XF *.log /NFL /NDL /NJH /NJS /NP | Out-Null
if ($LASTEXITCODE -ge 8) {
    throw "robocopy a échoué (code $LASTEXITCODE)"
}

$envs = if ($Variant -eq "all") { @("esp32dev_tft", "esp32dev_lcd2x16") } else { @("esp32dev_$Variant") }
$failed = @()
foreach ($e in $envs) {
    if ($Reconfigure) {
        Remove-Item "$BuildRoot\.pio\build\$e\CMakeCache.txt" -ErrorAction SilentlyContinue
    }
    Write-Host "=== $e ===" -ForegroundColor Cyan
    Push-Location $BuildRoot
    try {
        & $pio run -e $e
        if ($LASTEXITCODE -ne 0) { $failed += $e }
    } finally {
        Pop-Location
    }
}
if ($failed.Count -gt 0) {
    throw "Échec de compilation : $($failed -join ', ')"
}
Write-Host "Binaires : $BuildRoot\.pio\build\<env>\firmware.bin" -ForegroundColor Green
