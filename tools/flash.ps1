# One-click setup + compile + upload for the wheelchair (Windows PowerShell).
# Double-click tools\flash.bat, or run:
#   powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Port COM5
#
# First run downloads arduino-cli, the ESP32 core 3.3.6 (has the voice model) and the
# libraries into tools\arduino (about 1.5 GB, 5-15 min). Later runs only compile + upload.
# Nothing is installed system-wide; your Arduino IDE setup is not touched.

param(
  [string]$Port    = "COM5",
  [string]$Sketch  = "wheelchair_main",   # or tests\gps_test, tests\voice_test, tests\mic_test
  [switch]$NoMonitor,                     # skip the Serial Monitor after upload
  [switch]$CompileOnly
)

$ErrorActionPreference = "Stop"
$Root    = Split-Path -Parent $PSScriptRoot
$Tools   = Join-Path $PSScriptRoot "arduino"
$Cli     = Join-Path $Tools "arduino-cli.exe"
$Cfg     = Join-Path $Tools "arduino-cli.yaml"
$CliVer  = "1.3.1"
$Core    = "esp32:esp32@3.3.6"            # 4.0.0 has NO voice model -> stay on 3.3.x
# Same as the Tools menu: ESP32S3 Dev Module, 16MB, OPI PSRAM, ESP SR 16M partition, USB CDC on boot
$Fqbn    = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=esp_sr_16,CDCOnBoot=cdc"

function Step($t) { Write-Host "`n=== $t ===" -ForegroundColor Cyan }
function Cli { & $Cli --config-file $Cfg @args; if ($LASTEXITCODE -ne 0) { throw "arduino-cli $($args -join ' ') failed" } }

New-Item -ItemType Directory -Force -Path $Tools | Out-Null

if (-not (Test-Path $Cli)) {
  Step "Downloading arduino-cli $CliVer"
  $zip = Join-Path $Tools "cli.zip"
  Invoke-WebRequest "https://github.com/arduino/arduino-cli/releases/download/v$CliVer/arduino-cli_${CliVer}_Windows_64bit.zip" -OutFile $zip
  Expand-Archive $zip -DestinationPath $Tools -Force
  Remove-Item $zip
}

if (-not (Test-Path $Cfg)) {
  Step "Configuring arduino-cli (all files stay in tools\arduino)"
  & $Cli config init --dest-file $Cfg --overwrite | Out-Null
  Cli config set directories.data      (Join-Path $Tools "data")
  Cli config set directories.downloads (Join-Path $Tools "downloads")
  Cli config set directories.user      (Join-Path $Tools "user")
  Cli config set board_manager.additional_urls "https://espressif.github.io/arduino-esp32/package_esp32_index.json"
  Cli config set network.connection_timeout 600s
}

$installed = & $Cli --config-file $Cfg core list 2>$null | Select-String "esp32:esp32\s+3\.3\.6"
if (-not $installed) {
  Step "Installing ESP32 core 3.3.6 + libraries (first time only, be patient)"
  Cli core update-index
  Cli core install $Core
  Cli lib install LovyanGFX TinyGPSPlus
}

$SketchDir = Join-Path $Root $Sketch
if (-not (Test-Path $SketchDir)) { throw "Sketch folder not found: $SketchDir" }
$Build = Join-Path $Tools "build\$((Split-Path $Sketch -Leaf))"

Step "Compiling $Sketch"
Cli compile --fqbn $Fqbn --build-path $Build --warnings default $SketchDir
if ($CompileOnly) { Write-Host "`nCompile OK." -ForegroundColor Green; exit 0 }

Step "Uploading to $Port  (close the Arduino IDE Serial Monitor first!)"
Write-Host "If it says 'No serial data received': hold BOOT, tap RESET, release BOOT, run again."
Cli upload --fqbn $Fqbn --input-dir $Build -p $Port $SketchDir
Write-Host "`nUpload OK." -ForegroundColor Green

if (-not $NoMonitor) {
  Step "Serial Monitor on $Port at 115200 (Ctrl+C to quit)"
  Start-Sleep -Seconds 2
  & $Cli --config-file $Cfg monitor -p $Port -c baudrate=115200
}
