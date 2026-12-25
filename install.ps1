<#
  RoboForge Studio installer for Windows (per user, no admin rights needed).

  Double-click install.cmd, or run in PowerShell:
      powershell -ExecutionPolicy Bypass -File install.ps1

  What it does:
    1. finds 64-bit Python 3.10-3.14 (offers to install Python 3.12 with winget if missing)
    2. creates a private environment in %LOCALAPPDATA%\Programs\RoboForge
    3. installs RoboForge Studio and its CAD / physics libraries into it
    4. adds Start Menu + desktop shortcuts, the `roboforge` command, and an
       entry in Settings > Apps so it can be uninstalled like any other app

  Options:
    -InstallDir <dir>   install somewhere else
    -Python <exe>       use this python.exe
    -NoShortcuts        skip Start Menu / desktop shortcuts
    -NoPath             do not add the `roboforge` command to PATH
    -NoRegister         do not add the Settings > Apps entry
    -ShortcutDir <dir>  put both shortcuts in this folder (testing)
    -Yes                answer yes to every question
#>
[CmdletBinding()]
param(
    [string]$InstallDir = (Join-Path $env:LOCALAPPDATA "Programs\RoboForge"),
    [string]$Python = "",
    [switch]$NoShortcuts,
    [switch]$NoPath,
    [switch]$NoRegister,
    [string]$ShortcutDir = "",
    [switch]$Yes
)

$ErrorActionPreference = "Stop"
$AppName = "RoboForge Studio"
$Source = $PSScriptRoot

function Write-Step($msg) { Write-Host ""; Write-Host "==> $msg" -ForegroundColor Cyan }
function Fail($msg) { Write-Host ""; Write-Host "ERROR: $msg" -ForegroundColor Red; exit 1 }
function Confirm-Yes($question) {
    if ($Yes) { return $true }
    $a = Read-Host "$question [Y/n]"
    return ($a -eq "" -or $a -match "^[yY]")
}

# Returns "major.minor bits" for a python command, or $null if it does not run.
function Get-PyInfo([string]$exe, [string[]]$pre) {
    try {
        $out = & $exe @pre -c "import sys,struct;print('%d.%d %d' % (sys.version_info[0], sys.version_info[1], struct.calcsize('P')*8))" 2>$null
        if ($LASTEXITCODE -eq 0 -and $out -match "^\d+\.\d+ \d+$") { return $out.Trim() }
    } catch { }
    return $null
}

function Find-Python {
    $cands = @()
    if ($Python) { $cands += ,@($Python, @()) }
    foreach ($v in @("3.12", "3.13", "3.11", "3.10", "3.14")) { $cands += ,@("py", @("-$v")) }
    $cands += ,@("python", @())
    $cands += ,@("python3", @())
    foreach ($v in @("312", "313", "311", "310", "314")) {
        $p = Join-Path $env:LOCALAPPDATA "Programs\Python\Python$v\python.exe"
        if (Test-Path $p) { $cands += ,@($p, @()) }
    }
    foreach ($c in $cands) {
        $exe = $c[0]; $pre = [string[]]$c[1]
        if (-not (Get-Command $exe -ErrorAction SilentlyContinue)) { continue }
        $info = Get-PyInfo $exe $pre
        if (-not $info) { continue }
        $ver, $bits = $info.Split(" ")
        $minor = [int]$ver.Split(".")[1]
        if ($ver.StartsWith("3.") -and $minor -ge 10 -and $minor -le 14 -and $bits -eq "64") {
            # resolve to the real interpreter path so the venv does not depend on the launcher
            $real = & $exe @pre -c "import sys;print(sys.executable)"
            return @{ Exe = $real.Trim(); Version = $ver }
        }
    }
    return $null
}

Write-Host "$AppName installer" -ForegroundColor Green
Write-Host "Install folder: $InstallDir"

# --- what to install: this source folder, or a wheel next to the script ---------------------
$Target = $null
if (Test-Path (Join-Path $Source "pyproject.toml")) {
    $Target = $Source
} else {
    $whl = Get-ChildItem -Path $Source -Filter "roboforge_studio-*.whl" -ErrorAction SilentlyContinue | Sort-Object Name | Select-Object -Last 1
    if ($whl) { $Target = $whl.FullName }
}
if (-not $Target) { Fail "Run this script from the RoboForge folder (pyproject.toml or a roboforge_studio-*.whl must be next to it)." }

# --- 1. Python ------------------------------------------------------------------------------
Write-Step "Looking for 64-bit Python 3.10 - 3.14"
$py = Find-Python
if (-not $py) {
    Write-Host "No suitable Python found."
    if ((Get-Command winget -ErrorAction SilentlyContinue) -and (Confirm-Yes "Install Python 3.12 for your user account with winget?")) {
        winget install -e --id Python.Python.3.12 --scope user --accept-package-agreements --accept-source-agreements
        $py = Find-Python
    }
    if (-not $py) { Fail "Install Python 3.12 from https://www.python.org/downloads/ (tick 'Add python.exe to PATH'), then run this installer again." }
}
Write-Host "Using Python $($py.Version): $($py.Exe)"

# --- 2. private environment -----------------------------------------------------------------
Write-Step "Creating the app environment"
New-Item -ItemType Directory -Force -Path $InstallDir | Out-Null
$Venv = Join-Path $InstallDir "venv"
$VPy = Join-Path $Venv "Scripts\python.exe"
if ((Test-Path $VPy) -and -not (Get-PyInfo $VPy @())) {
    Write-Host "Existing environment is broken; recreating it."
    Remove-Item -Recurse -Force $Venv
}
if (-not (Test-Path $VPy)) {
    & $py.Exe -m venv $Venv
    if ($LASTEXITCODE -ne 0) { Fail "Could not create a Python environment in $Venv" }
}

# --- 3. packages ----------------------------------------------------------------------------
Write-Step "Installing RoboForge Studio and its libraries (first install downloads ~400 MB, takes a few minutes)"
$pipArgs = @("--disable-pip-version-check", "--default-timeout", "300", "--retries", "10")
& $VPy -m pip install @pipArgs --upgrade pip | Out-Host
& $VPy -m pip install @pipArgs --upgrade $Target | Out-Host
if ($LASTEXITCODE -ne 0) { Fail "Package installation failed (see the messages above). Check your internet connection and run the installer again." }

Write-Step "Checking the installation"
& $VPy -c "import cadquery, mujoco, roboforge.server; print('RoboForge', roboforge.__version__, '- CAD kernel and physics engine OK')"
if ($LASTEXITCODE -ne 0) { Fail "The libraries installed but do not load. Please report the error shown above." }
$Version = (& $VPy -c "import roboforge;print(roboforge.__version__)").Trim()
$Exe = Join-Path $Venv "Scripts\roboforge.exe"

$Icon = Join-Path $InstallDir "roboforge.ico"
$pkgIcon = (& $VPy -c "import os,roboforge;print(os.path.join(os.path.dirname(roboforge.__file__),'web','icon.ico'))").Trim()
Copy-Item -Force $pkgIcon $Icon

# --- 4. command, shortcuts, uninstaller -----------------------------------------------------
$Bin = Join-Path $InstallDir "bin"
New-Item -ItemType Directory -Force -Path $Bin | Out-Null
Set-Content -Encoding ASCII -Path (Join-Path $Bin "roboforge.cmd") -Value "@`"%~dp0..\venv\Scripts\roboforge.exe`" %*"

if (-not $NoPath) {
    Write-Step "Adding the roboforge command to your PATH"
    $userPath = [Environment]::GetEnvironmentVariable("Path", "User")
    if (-not $userPath) { $userPath = "" }
    $parts = $userPath.Split(";") | Where-Object { $_ -ne "" }
    if ($parts -notcontains $Bin) {
        [Environment]::SetEnvironmentVariable("Path", (($parts + $Bin) -join ";"), "User")
        Write-Host "Added $Bin (open a new terminal to use it)"
    } else { Write-Host "Already on PATH" }
}

$Uninstaller = Join-Path $InstallDir "uninstall.ps1"
Copy-Item -Force (Join-Path $Source "uninstall.ps1") $Uninstaller

$shortcutPaths = @()
if (-not $NoShortcuts) {
    Write-Step "Creating shortcuts"
    if ($ShortcutDir) {
        New-Item -ItemType Directory -Force -Path $ShortcutDir | Out-Null
        $dirs = @($ShortcutDir)
        $names = @("$AppName.lnk")
    } else {
        $dirs = @([Environment]::GetFolderPath("Programs"), [Environment]::GetFolderPath("Desktop"))
        $names = @("$AppName.lnk", "$AppName.lnk")
    }
    $shell = New-Object -ComObject WScript.Shell
    for ($i = 0; $i -lt $dirs.Count; $i++) {
        $lnk = Join-Path $dirs[$i] $names[$i]
        $s = $shell.CreateShortcut($lnk)
        $s.TargetPath = $Exe
        $s.Arguments = "serve"
        $s.WorkingDirectory = $env:USERPROFILE
        $s.IconLocation = "$Icon,0"
        $s.Description = "AI robot CAD with simulation export"
        $s.WindowStyle = 7   # start the server window minimized; the editor opens in your browser
        $s.Save()
        $shortcutPaths += $lnk
        Write-Host "  $lnk"
    }
}

# remember what we created so the uninstaller removes exactly that
@{ version = $Version; bin = $Bin; path_added = (-not $NoPath); shortcuts = $shortcutPaths; registered = (-not $NoRegister) } |
    ConvertTo-Json | Set-Content -Encoding UTF8 -Path (Join-Path $InstallDir "install.json")

if (-not $NoRegister) {
    $key = "HKCU:\Software\Microsoft\Windows\CurrentVersion\Uninstall\RoboForgeStudio"
    New-Item -Force -Path $key | Out-Null
    $sizeKb = [int]((Get-ChildItem -Recurse -File $InstallDir -ErrorAction SilentlyContinue | Measure-Object Length -Sum).Sum / 1KB)
    $vals = @{
        DisplayName = $AppName; DisplayVersion = $Version; Publisher = "RoboForge"
        DisplayIcon = $Icon; InstallLocation = $InstallDir
        UninstallString = "powershell.exe -NoProfile -ExecutionPolicy Bypass -File `"$Uninstaller`""
    }
    foreach ($k in $vals.Keys) { Set-ItemProperty -Path $key -Name $k -Value $vals[$k] }
    Set-ItemProperty -Path $key -Name NoModify -Value 1 -Type DWord
    Set-ItemProperty -Path $key -Name NoRepair -Value 1 -Type DWord
    Set-ItemProperty -Path $key -Name EstimatedSize -Value $sizeKb -Type DWord
}

Write-Host ""
Write-Host "$AppName $Version is installed." -ForegroundColor Green
Write-Host "  Start it:      Start Menu or desktop > '$AppName'   (or run: roboforge serve)"
Write-Host "  AI features:   run  roboforge set-key   once and paste your Claude API key"
Write-Host "  Uninstall:     Settings > Apps > $AppName, or run $Uninstaller"
