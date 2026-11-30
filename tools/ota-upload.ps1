<#
.SYNOPSIS
  Wi-Fi (OTA) upload by IP address. Fallback for when Arduino IDE does not list the board under
  Tools > Port > Network ports (mDNS blocked by the network, the firewall or a hotspot).

.DESCRIPTION
  1. In Arduino IDE, with the sketch open: Sketch > Export Compiled Binary.
     This writes firmware\<sketch>\build\esp32.esp32.esp32cam\<sketch>.ino.bin
  2. In PowerShell, in the project folder (the sketch name is required):
       .\tools\ota-upload.ps1 buzzer_check
       .\tools\ota-upload.ps1 -Sketch buzzer_check -Address 192.168.1.50
       .\tools\ota-upload.ps1 -Sketch buzzer_check -WhatIf   (check only, sends nothing)
  The OTA password is read from firmware\<sketch>\secrets.h (OTA_PASS) and never printed.
  espota.exe comes from the newest esp32 Arduino core installed through the IDE's Boards Manager.

.PARAMETER Sketch
  Required, also accepted as the first argument without "-Sketch": the sketch folder under firmware\
  whose exported binary is sent. There is no default, so a forgotten name cannot silently re-send
  ota_baseline. Without it the script stops and lists the sketches that have an exported binary.

.PARAMETER Address
  Board IP address: the Serial Monitor line "Connected, IP: ...", or the router's client list.
  Default: <OTA_HOST>.local from secrets.h, which only works where mDNS names resolve.
#>
[CmdletBinding(SupportsShouldProcess = $true)]
param(
  [Parameter(Position = 0)][string]$Sketch,
  [string]$Address,
  [int]$Port = 3232,
  [string]$Bin
)
$ErrorActionPreference = 'Stop'
trap { Write-Host $_.Exception.Message -ForegroundColor Red; exit 1 }
$otaSlotBytes = 1966080  # app slot size of the Minimal SPIFFS layout (partitions.csv)

$root = Split-Path -Parent $PSScriptRoot
if (-not $Sketch) {
  # No default on purpose: name the sketch. List the ones that have an exported binary, newest first.
  $built = foreach ($dir in Get-ChildItem (Join-Path $root 'firmware') -Directory) {
    $exported = Get-ChildItem (Join-Path $dir.FullName 'build') -Recurse -Filter "$($dir.Name).ino.bin" -ErrorAction SilentlyContinue |
      Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($exported) { [pscustomobject]@{ Name = $dir.Name; Time = $exported.LastWriteTime } }
  }
  $list = ($built | Sort-Object Time -Descending | ForEach-Object { '  {0,-22} exported {1:yyyy-MM-dd HH:mm}' -f $_.Name, $_.Time }) -join "`n"
  if (-not $list) { $list = '  (none yet: in Arduino IDE, Sketch > Export Compiled Binary)' }
  throw "Name the sketch to upload, for example: .\tools\ota-upload.ps1 buzzer_check`nSketches with an exported binary:`n$list"
}
$sketchDir = Join-Path $root "firmware\$Sketch"
if (-not (Test-Path $sketchDir)) { throw "No sketch folder $sketchDir" }

# OTA password (and default host name) from the sketch's secrets.h
$secretsFile = Join-Path $sketchDir 'secrets.h'
if (-not (Test-Path $secretsFile)) { throw "Missing $secretsFile (copy secrets.example.h to secrets.h and fill it in)" }
$secretsText = Get-Content -Raw $secretsFile
function Get-Define([string]$Name) {
  $m = [regex]::Match($secretsText, '(?m)^\s*#define\s+' + $Name + '\s+"((?:[^"\\]|\\.)*)"')
  if ($m.Success) { return [regex]::Replace($m.Groups[1].Value, '\\(.)', '$1') }
  return $null
}
$otaPass = Get-Define 'OTA_PASS'
if (-not $otaPass) { throw "OTA_PASS not found in $secretsFile" }
if (-not $Address) {
  $otaHost = Get-Define 'OTA_HOST'
  if (-not $otaHost) { throw "Give -Address <board IP>; OTA_HOST not found in $secretsFile" }
  $Address = "$otaHost.local"
}

# Firmware image exported by the IDE (newest one)
if (-not $Bin) {
  $found = Get-ChildItem (Join-Path $sketchDir 'build') -Recurse -Filter "$Sketch.ino.bin" -ErrorAction SilentlyContinue |
    Sort-Object LastWriteTime -Descending | Select-Object -First 1
  if (-not $found) { throw "No exported binary in $sketchDir\build. In Arduino IDE: Sketch > Export Compiled Binary." }
  $Bin = $found.FullName
}
$image = Get-Item $Bin
if ($image.Length -gt $otaSlotBytes) { throw "Image is $($image.Length) bytes; the OTA slot holds $otaSlotBytes." }
$ageMin = ((Get-Date) - $image.LastWriteTime).TotalMinutes

# espota.exe from the newest installed esp32 core
$coresDir = Join-Path $env:LOCALAPPDATA 'Arduino15\packages\esp32\hardware\esp32'
$core = Get-ChildItem $coresDir -Directory -ErrorAction SilentlyContinue |
  Where-Object { $_.Name -as [version] } |
  Sort-Object { [version]$_.Name } -Descending | Select-Object -First 1
if (-not $core) { throw "No esp32 Arduino core under $coresDir (install it in Arduino IDE > Boards Manager)" }
$espota = Join-Path $core.FullName 'tools\espota.exe'
if (-not (Test-Path $espota)) { throw "espota.exe missing in $($core.FullName)\tools" }

Write-Host ("Image : {0}" -f $image.FullName)
Write-Host ("        {0:N0} bytes, exported {1:yyyy-MM-dd HH:mm} ({2:N0} min ago)" -f $image.Length, $image.LastWriteTime, $ageMin)
Write-Host ("Tool  : espota.exe from esp32 core {0}" -f $core.Name)
Write-Host ("Target: {0}:{1} (password from secrets.h)" -f $Address, $Port)

if (-not $PSCmdlet.ShouldProcess("${Address}:$Port", "OTA upload of $($image.Name)")) { return }

# espota writes its progress to stderr. When this script's output is captured (redirected), Windows
# PowerShell 5.1 turns each stderr line into an error record, and with $ErrorActionPreference = 'Stop'
# the trap above then ended the script, and espota with it, right after the invitation (seen
# 2026-11-30: the board logged "OTA start" then "OTA error 3"). So run espota with 'Continue'. In an
# interactive console it is called directly, which keeps its live progress bar.
$ErrorActionPreference = 'Continue'
if ([Console]::IsOutputRedirected -or [Console]::IsErrorRedirected) {
  & $espota -i $Address -p $Port "--auth=$otaPass" -f $image.FullName -r 2>&1 | ForEach-Object { Write-Host "$_" }
} else {
  & $espota -i $Address -p $Port "--auth=$otaPass" -f $image.FullName -r
}
$code = $LASTEXITCODE
$ErrorActionPreference = 'Stop'
if ($code -ne 0) {
  Write-Host "Upload FAILED (espota exit code $code). See ARDUINO-IDE-SETUP.md, Troubleshooting." -ForegroundColor Red
  exit $code
}
Write-Host "Upload OK: the board reboots into the new firmware." -ForegroundColor Green
