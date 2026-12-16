# Icarus simulation setup (Windows 10/11, PowerShell)
# Run from the simulation folder:  powershell -ExecutionPolicy Bypass -File setup\setup_windows.ps1
# Installs: Webots (simulator), FFmpeg (video), Python 3.12, Git, and the Python packages used by the scripts.

$ErrorActionPreference = "Continue"

function Install-IfMissing($cmd, $wingetId) {
    if (Get-Command $cmd -ErrorAction SilentlyContinue) {
        Write-Host "[ok] $cmd already installed"
    } else {
        Write-Host "[install] $wingetId"
        winget install --id $wingetId -e --accept-source-agreements --accept-package-agreements
    }
}

Install-IfMissing "python" "Python.Python.3.12"
Install-IfMissing "ffmpeg" "Gyan.FFmpeg"
Install-IfMissing "git"    "Git.Git"

# Webots has no CLI on PATH by default, so check the install folder.
if ((Test-Path "C:\Program Files\Webots") -or (Test-Path "$env:LOCALAPPDATA\Programs\Webots")) {
    Write-Host "[ok] Webots already installed"
} else {
    Write-Host "[install] Cyberbotics.Webots"
    winget install --id Cyberbotics.Webots -e --accept-source-agreements --accept-package-agreements
}

Write-Host "[pip] installing Python packages"
py -3.12 -m pip install --upgrade pip
py -3.12 -m pip install -r requirements.txt

Write-Host ""
Write-Host "Done. Close and reopen PowerShell so PATH updates apply, then:"
Write-Host "  1. Build the controllers (docs\installation.md, step 3)"
Write-Host "  2. Forest demo: open worlds\icarus_demo.wbt in Webots and press Run"
Write-Host "  3. Urban demo:  powershell -ExecutionPolicy Bypass -File scripts\run_urban.ps1"
