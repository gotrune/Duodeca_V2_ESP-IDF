param (
    [ValidateSet("tft", "lcd2x16")]
    [string]$Variant = "tft",
    [string]$Port = "COM5",
    [switch]$Monitor = $false
)

$env:IDF_TOOLS_PATH = "C:\Espressif"
$env:IDF_PATH = "C:\Espressif\frameworks\esp-idf-v5.3.5"

. "C:\Espressif\frameworks\esp-idf-v5.3.5\export.ps1"

Set-Location "$PSScriptRoot"

$buildDir = "C:\Temp\dsproamp_build_$Variant"
$sdkDefaults = "sdkconfig.defaults;sdkconfig.defaults.$Variant"
$sdkFile = "sdkconfig.esp32dev_$Variant"

if ($Monitor) {
    python "$env:IDF_PATH\tools\idf.py" -B $buildDir -D "SDKCONFIG=$sdkFile" -D "SDKCONFIG_DEFAULTS=$sdkDefaults" -p $Port flash monitor
} else {
    python "$env:IDF_PATH\tools\idf.py" -B $buildDir -D "SDKCONFIG=$sdkFile" -D "SDKCONFIG_DEFAULTS=$sdkDefaults" -p $Port flash
}
