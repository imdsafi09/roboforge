<#
  RoboForge Studio uninstaller for Windows.
  Settings > Apps > RoboForge Studio runs this, or:
      powershell -ExecutionPolicy Bypass -File "%LOCALAPPDATA%\Programs\RoboForge\uninstall.ps1"

  Options:
    -InstallDir <dir>   the install folder (default: the folder this script is in)
    -RemoveSettings     also delete saved settings (stored API key) in %APPDATA%\RoboForge
    -Yes                do not ask questions
#>
[CmdletBinding()]
param(
    [string]$InstallDir = "",
    [switch]$RemoveSettings,
    [switch]$Yes
)
$ErrorActionPreference = "Stop"
$AppName = "RoboForge Studio"
# not a param default: Windows PowerShell 5.1 leaves $PSScriptRoot empty there when run with -File
if (-not $InstallDir) { $InstallDir = $PSScriptRoot }

$manifest = Join-Path $InstallDir "install.json"
if (-not (Test-Path (Join-Path $InstallDir "venv")) -and -not (Test-Path $manifest)) {
    Write-Host "No RoboForge installation found in $InstallDir" -ForegroundColor Red
    exit 1
}
$info = $null
if (Test-Path $manifest) { $info = Get-Content -Raw $manifest | ConvertFrom-Json }

if (-not $Yes) {
    $a = Read-Host "Remove $AppName from $InstallDir ? [y/N]"
    if ($a -notmatch "^[yY]") { Write-Host "Cancelled."; exit 0 }
}

# a running editor keeps its files locked
$running = Get-Process -ErrorAction SilentlyContinue | Where-Object { $_.Path -and $_.Path.StartsWith($InstallDir, [StringComparison]::OrdinalIgnoreCase) }
if ($running) {
    Write-Host "$AppName is running; closing it."
    $running | Stop-Process -Force
    Start-Sleep -Seconds 1
}

# shortcuts
$shortcuts = @()
if ($info) { $shortcuts = @($info.shortcuts | Where-Object { $_ }) }
else {
    $shortcuts = @((Join-Path ([Environment]::GetFolderPath("Programs")) "$AppName.lnk"),
                   (Join-Path ([Environment]::GetFolderPath("Desktop")) "$AppName.lnk"))
}
foreach ($s in $shortcuts) { if (Test-Path $s) { Remove-Item -Force $s; Write-Host "Removed $s" } }

# PATH entry
$bin = Join-Path $InstallDir "bin"
$userPath = [Environment]::GetEnvironmentVariable("Path", "User")
if ($userPath) {
    $parts = $userPath.Split(";") | Where-Object { $_ -ne "" }
    $kept = $parts | Where-Object { $_.TrimEnd("\") -ine $bin.TrimEnd("\") }
    if (@($kept).Count -ne @($parts).Count) {
        [Environment]::SetEnvironmentVariable("Path", (@($kept) -join ";"), "User")
        Write-Host "Removed $bin from PATH"
    }
}

# Settings > Apps entry
$key = "HKCU:\Software\Microsoft\Windows\CurrentVersion\Uninstall\RoboForgeStudio"
if (Test-Path $key) {
    $loc = (Get-ItemProperty $key).InstallLocation
    if (-not $loc -or $loc.TrimEnd("\") -ieq $InstallDir.TrimEnd("\")) { Remove-Item -Recurse -Force $key }
}

# files (this script lives inside the folder; PowerShell has already read it)
Set-Location $env:TEMP
Remove-Item -Recurse -Force $InstallDir -ErrorAction SilentlyContinue
if (Test-Path $InstallDir) {
    Write-Host "Some files in $InstallDir are in use; delete the folder after closing RoboForge." -ForegroundColor Yellow
} else { Write-Host "Removed $InstallDir" }

$cfg = Join-Path $env:APPDATA "RoboForge"
if (Test-Path $cfg) {
    $drop = $RemoveSettings
    if (-not $drop -and -not $Yes) { $drop = ((Read-Host "Also delete saved settings (stored API key) in $cfg ? [y/N]") -match "^[yY]") }
    if ($drop) { Remove-Item -Recurse -Force $cfg; Write-Host "Removed $cfg" }
}
Write-Host "$AppName has been uninstalled." -ForegroundColor Green
