# Compile (copie locale, voir build.ps1) puis flashe l'ampli par USB.
#
# Fermer Duodeca V2 avant : il garde le port série ouvert.
#
# Usage :
#   .\flash.ps1                          # TFT sur COM5
#   .\flash.ps1 -Variant lcd2x16 -Port COM6
#   .\flash.ps1 -Backup                  # sauvegarde complète de la flash (4 Mo) avant d'écrire
#   .\flash.ps1 -Monitor                 # moniteur série après le flash

param (
    [ValidateSet("tft", "lcd2x16")]
    [string]$Variant = "tft",
    [string]$Port = "COM5",
    [string]$BuildRoot = "C:\Temp\duodeca_v2_build",
    [string]$BackupDir = "C:\Temp\duodeca_backup",
    [switch]$Backup,
    [switch]$Monitor
)

$ErrorActionPreference = "Stop"
$penv = Join-Path $env:USERPROFILE ".platformio\penv\Scripts"
$pio = Join-Path $penv "pio.exe"

& "$PSScriptRoot\build.ps1" -Variant $Variant -BuildRoot $BuildRoot

if ($Backup) {
    $esptool = Join-Path $env:USERPROFILE ".platformio\packages\tool-esptoolpy\esptool.py"
    New-Item -ItemType Directory -Force $BackupDir | Out-Null
    $out = Join-Path $BackupDir ("ampli_{0}_{1:yyyyMMdd_HHmm}.bin" -f $Variant, (Get-Date))
    Write-Host "Sauvegarde de la flash -> $out" -ForegroundColor Cyan
    # 460800 bauds : 921600 donne « Invalid head of packet » à la lecture
    & (Join-Path $penv "python.exe") $esptool --chip esp32 -p $Port -b 460800 read_flash 0 0x400000 $out
    if ($LASTEXITCODE -ne 0) { throw "Sauvegarde impossible : flash annulé." }
}

$e = "esp32dev_$Variant"
Push-Location $BuildRoot
try {
    & $pio run -e $e -t upload --upload-port $Port
    if ($LASTEXITCODE -ne 0) { throw "Échec du flash" }
    if ($Monitor) {
        & $pio device monitor -e $e --port $Port
    }
} finally {
    Pop-Location
}
